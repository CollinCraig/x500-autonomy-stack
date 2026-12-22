"""Regressions from the outside review: guard link, replay clock, timeouts, tile downloads.

The flight log and API schema findings of the same review are covered in
test_flightlog.py and test_api_schema.py.
"""

import http.client
import http.server
import threading

import numpy as np
import pytest

from x500_companion import tiles
from x500_companion.config import CameraConfig
from x500_companion.pipeline.cli import build_parser
from x500_companion.pipeline.guard import (
    MAX_LINK_TIMEOUT_S,
    PROBE_MESSAGE_ID,
    MavguardLink,
    VehicleArmed,
    mavlink2,
)
from x500_companion.pipeline.policy import PolicyOutput
from x500_companion.pipeline.sources import ReplayFrameSource, write_recording
from x500_companion.tiles import TileCache, declared_length, prefetch, url_opener

TRACK = PolicyOutput("track", "offset", 0.5, -0.25, 0.0)
PNG = b"\x89PNG\r\n\x1a\n" + bytes(range(92))
BAD_TIMEOUTS = [float("nan"), float("inf"), float("-inf"), 0.0, -1.0, MAX_LINK_TIMEOUT_S + 1.0]


# Guard link -----------------------------------------------------------------


class ScriptedLink(MavguardLink):
    """A link on its own clock that receives messages at fixed times, without a socket."""

    def __init__(self, script, **kwargs):
        self.now = 0.0
        self.script = sorted(script, key=lambda entry: entry[0])
        super().__init__("udpout:127.0.0.1:9", monotonic=lambda: self.now, **kwargs)
        self._sock = object()

    def _flush(self):
        self._sink.take()

    def _receive(self, timeout_s):
        until = self.now + max(0.0, timeout_s)
        if not self.script or self.script[0][0] > until:
            self.now = until
            return []
        due, message = self.script.pop(0)
        self.now = max(self.now, due)
        self._note(message)
        return [message]


def heartbeat(armed):
    mode = mavlink2.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED | (mavlink2.MAV_MODE_FLAG_SAFETY_ARMED if armed else 0)
    return wire(mavlink2.MAVLink_heartbeat_message(2, 3, mode, 0, 4, 3))


def late_ack():
    return wire(mavlink2.MAVLink_command_ack_message(mavlink2.MAV_CMD_REQUEST_MESSAGE, 0, 0, 0, 1, 191))


def wire(message):
    """The message as it arrives from the autopilot (system 1, component 1)."""
    raw = message.pack(mavlink2.MAVLink(None, srcSystem=1, srcComponent=1))
    return mavlink2.MAVLink(None).parse_buffer(raw)[0]


@pytest.mark.parametrize("with_late_ack", [False, True])
def test_arming_while_a_lost_ack_settles_is_refused_on_the_last_frame(with_late_ack):
    # The ACK window ends at 0.25 s and the settle window at 0.45 s.
    script = [(0.1, heartbeat(False)), (0.3, heartbeat(True))] + ([(0.35, late_ack())] if with_late_ack else [])
    link = ScriptedLink(script, ack_timeout_s=0.25)
    with pytest.raises(VehicleArmed):
        link.submit(TRACK)
    assert link.counters.timeouts == 1 and link.counters.stray_acks == int(with_late_ack)


@pytest.mark.parametrize("armed_s, disarmed_s", [(0.05, 0.1), (0.2, 0.3), (0.3, 0.35), (0.3, 0.45)])
def test_a_vehicle_that_was_armed_for_a_moment_ends_the_run(armed_s, disarmed_s):
    # Armed and disarmed again while the ACK is awaited (to 0.25 s) or while it settles (to 0.45 s).
    link = ScriptedLink([(armed_s, heartbeat(True)), (disarmed_s, heartbeat(False))], ack_timeout_s=0.25)
    for _ in range(2):
        with pytest.raises(VehicleArmed):
            link.submit(TRACK)
    assert link.counters.setpoints_sent == 1, "nothing is sent after the armed report"


def test_a_lost_ack_with_a_disarmed_vehicle_stays_a_timeout():
    link = ScriptedLink([(0.1, heartbeat(False)), (0.3, heartbeat(False))], ack_timeout_s=0.25)
    assert link.submit(TRACK).verdict == "timeout"
    assert PROBE_MESSAGE_ID == 148


@pytest.mark.parametrize("name", ["timeout_s", "guard_wait_s"])
@pytest.mark.parametrize("value", BAD_TIMEOUTS)
def test_connect_refuses_a_timeout_that_never_ends(name, value):
    calls = []

    def monotonic():
        # A deadline that never passes must fail the test, not hang it.
        calls.append(None)
        assert len(calls) < 200, "connect() is still waiting"
        return 0.0

    link = MavguardLink("udpout:127.0.0.1:9", monotonic=monotonic)
    try:
        with pytest.raises(ValueError, match=name):
            link.connect(**{name: value})
        assert link._sock is None and link.counters.heartbeats_sent == 0
    finally:
        link.close()


@pytest.mark.parametrize("value", BAD_TIMEOUTS)
def test_the_ack_timeout_is_checked_too(value):
    with pytest.raises(ValueError, match="ack_timeout_s"):
        MavguardLink("udpout:127.0.0.1:9", ack_timeout_s=value)


@pytest.mark.parametrize("text", ["nan", "inf", "-inf", "0", "-1", "1e9", "soon"])
def test_connect_timeout_option_refuses_unusable_values(capsys, text):
    with pytest.raises(SystemExit) as caught:
        build_parser().parse_args(["--mode", "bench", "--connect-timeout=%s" % text])
    assert caught.value.code == 2 and "--connect-timeout" in capsys.readouterr().err


def test_connect_timeout_option_accepts_seconds():
    assert build_parser().parse_args(["--connect-timeout", "2.5"]).connect_timeout == 2.5
    assert build_parser().parse_args([]).connect_timeout == 10.0


# Replay clock ---------------------------------------------------------------


class HostClock:
    """A clock that starts far from zero and moves by step_ns at every reading."""

    kind = "wall"

    def __init__(self, start_ns, step_ns=0):
        self.now = start_ns
        self.step = step_ns

    def now_ns(self):
        self.now += self.step
        return self.now

    def charge(self, stage):
        return None

    def sleep_until_ns(self, deadline_ns):
        self.now = max(self.now, deadline_ns)


def recording(tmp_path, count):
    frames = np.stack([np.full((400, 640), index, dtype=np.uint8) for index in range(count)])
    return write_recording(tmp_path / "bench.npz", frames)


def play(source):
    seen = []
    while True:
        frame = source.read()
        if frame is None:
            return seen
        assert int(frame.image[0, 0]) == frame.seq - 1
        seen.append(frame.seq)


def test_replay_on_a_host_clock_plays_the_whole_recording(tmp_path):
    # perf_counter_ns() counts from an arbitrary point, here three days ago.
    clock = HostClock(3 * 86_400 * 10**9 + 12_345, step_ns=1_000)
    source = ReplayFrameSource(clock, recording(tmp_path, 45), CameraConfig(fps=10.0))
    clock.now += 7 * 10**9  # opening the detector and the guard link takes time too
    start = clock.now
    assert play(source) == list(range(1, 46)) and source.exhausted
    # 45 frames at 10 frames per second span 4.4 s of the clock.
    assert 4.4e9 <= clock.now - start < 4.5e9


def test_replay_on_a_host_clock_still_skips_frames_for_a_slow_consumer(tmp_path):
    clock = HostClock(5 * 10**12)
    source = ReplayFrameSource(clock, recording(tmp_path, 10), CameraConfig(fps=10.0))
    assert source.read().seq == 1
    clock.now += 320_000_000
    assert source.read().seq == 5
    clock.now += 2 * 10**9
    assert source.read() is None and source.exhausted


def test_replay_reads_the_clock_once_per_slot(tmp_path):
    # With a second reading the slot could move past the one that was checked,
    # and off the end of the recording.
    clock = HostClock(0, step_ns=60_000_000)
    source = ReplayFrameSource(clock, recording(tmp_path, 7), CameraConfig(fps=10.0))
    seen = play(source)
    assert seen[0] == 1 and seen == sorted(set(seen)) and seen[-1] <= 7


# Tile downloads -------------------------------------------------------------


@pytest.fixture()
def upstream():
    """A tile server on 127.0.0.1. Set .headers and .body, ask .url."""

    class Handler(http.server.BaseHTTPRequestHandler):
        def do_GET(self):
            self.send_response(200)
            self.send_header("Content-Type", "image/png")
            for name, value in self.server.headers:
                self.send_header(name, value)
            self.end_headers()
            self.wfile.write(self.server.body)

        def log_message(self, *args):
            pass

    server = http.server.HTTPServer(("127.0.0.1", 0), Handler)
    server.headers, server.body = [], PNG
    server.url = "http://127.0.0.1:%d/{z}/{x}/{y}" % server.server_address[1]
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    yield server
    server.shutdown()
    server.server_close()


@pytest.mark.parametrize(
    "headers, body, message",
    [
        ([("Content-Length", "100")], PNG[:8], "cut off: 8 of 100"),
        ([("Content-Length", "100, 100")], PNG[:8], "cut off: 8 of 100"),
        ([("Content-Length", "abc")], PNG, "invalid Content-Length"),
        ([("Content-Length", "-100")], PNG, "invalid Content-Length"),
        ([("Content-Length", "")], PNG, "invalid Content-Length"),
        ([("Content-Length", "100"), ("Content-Length", "8")], PNG, "invalid Content-Length"),
        ([("Content-Length", str(tiles.UPSTREAM_MAX_BYTES + 1))], PNG, "larger than"),
        ([("Content-Length", "100"), ("Content-Encoding", "gzip")], PNG, "encoded tile"),
    ],
)
def test_a_tile_that_does_not_match_its_headers_is_refused(upstream, headers, body, message):
    upstream.headers, upstream.body = headers, body
    with pytest.raises(OSError, match=message):
        url_opener(upstream.url, 5.0)


@pytest.mark.parametrize(
    "headers",
    [
        [("Content-Length", "100")],
        [("Content-Length", "100"), ("Content-Length", "100")],
        [("Content-Length", "100"), ("Content-Encoding", "identity")],
        [],
    ],
)
def test_a_complete_tile_is_accepted(upstream, headers):
    assert len(PNG) == 100
    upstream.headers = headers
    assert url_opener(upstream.url, 5.0) == (PNG, "image/png")


def test_a_chunked_tile_is_checked_by_its_chunks():
    headers = http.client.HTTPMessage()
    headers["Transfer-Encoding"] = "chunked"
    headers["Content-Length"] = "5"
    assert declared_length(headers) is None


def test_prefetch_does_not_cache_a_cut_off_tile(tmp_path, upstream):
    upstream.headers, upstream.body = [("Content-Length", "100")], PNG[:8]
    cache = TileCache(tmp_path)
    result = prefetch(cache, -35.364, 149.164, -35.363, 149.166, 15, 15, upstream=upstream.url)
    assert result["ok"] and result["fetched"] == 0 and result["failed"] >= 1
    assert result["generated"] == result["tiles"] and not list(tmp_path.rglob("*.png"))


# Tile cache -----------------------------------------------------------------


def test_concurrent_writers_and_readers_of_one_tile_do_not_collide(tmp_path):
    cache = TileCache(tmp_path)
    bodies = [PNG + bytes([index]) * 5000 for index in range(6)]
    cache.store(5, 3, 2, "png", bodies[0])
    barrier = threading.Barrier(len(bodies))
    errors = []

    def write(body):
        try:
            for _ in range(15):
                barrier.wait(timeout=30.0)
                cache.store(5, 3, 2, "png", body)
                assert cache.read(cache.find_raster(5, 3, 2)) in bodies
        except Exception as exc:
            errors.append(exc)
            barrier.abort()

    threads = [threading.Thread(target=write, args=(body,)) for body in bodies]
    for thread in threads:
        thread.start()
    for thread in threads:
        thread.join(timeout=60.0)
    assert errors == []
    assert (tmp_path / "5" / "3" / "2.png").read_bytes() in bodies
    assert [path.name for path in (tmp_path / "5" / "3").iterdir()] == ["2.png"]


def test_a_failed_store_leaves_no_temporary_file(tmp_path, monkeypatch):
    cache = TileCache(tmp_path)
    cache.store(5, 3, 2, "png", PNG)
    partials = []

    def broken(source, target):
        partials.append(str(source))
        # Not a tile while it is being written.
        assert cache.stats() == {"tiles": 1, "bytes": len(PNG), "zoom_levels": [5]}
        assert cache.find_raster(5, 3, 2).path == tmp_path / "5" / "3" / "2.png"
        raise OSError("disk full")

    monkeypatch.setattr(tiles.os, "replace", broken)
    for _ in range(2):
        with pytest.raises(OSError, match="disk full"):
            cache.store(5, 3, 2, "png", PNG + b"new")
    assert len(set(partials)) == 2, "every writer needs its own temporary file"
    assert [path.name for path in (tmp_path / "5" / "3").iterdir()] == ["2.png"]
    assert (tmp_path / "5" / "3" / "2.png").read_bytes() == PNG


def test_store_waits_for_a_reader_that_blocks_the_replace(tmp_path, monkeypatch):
    """Windows answers PermissionError while another thread has the tile open."""
    cache = TileCache(tmp_path)
    monkeypatch.setattr(tiles, "REPLACE_RETRY_S", 0.0)
    real_replace, calls = tiles.os.replace, []

    def busy(blocked):
        def replace(source, target):
            calls.append(source)
            if len(calls) <= blocked:
                raise PermissionError("in use")
            real_replace(source, target)

        return replace

    monkeypatch.setattr(tiles.os, "replace", busy(3))
    path = cache.store(5, 3, 2, "png", PNG)
    assert path.read_bytes() == PNG and len(calls) == 4
    # Blocked for good: the same tile is already there, another one is an error.
    monkeypatch.setattr(tiles.os, "replace", busy(10**6))
    assert cache.store(5, 3, 2, "png", PNG) == path
    with pytest.raises(PermissionError):
        cache.store(5, 3, 2, "png", PNG + b"new")
    assert path.read_bytes() == PNG and [entry.name for entry in path.parent.iterdir()] == ["2.png"]
