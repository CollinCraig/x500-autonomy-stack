"""Smoke test: launch the real console process in --demo-sim and talk to it.

Unlike the unit suite this goes through a real TCP socket, the uvicorn
server, the background control loop thread and the real-time bench vehicle.

    pytest tests/smoke -m smoke
"""

import asyncio
import json
import os
import socket
import subprocess
import sys
import time
from pathlib import Path

import httpx
import pytest
import websockets

pytestmark = pytest.mark.smoke

# The console needs its token on every route (security.py). The server reads it
# from X500_CONSOLE_TOKEN; these requests send it the way a script would.
TOKEN = "smoke-test-token-0123456789abcdef"
http = httpx.Client(
    headers={"Authorization": "Bearer " + TOKEN, "X-X500-CSRF": "1", "Content-Type": "application/json"}
)

ROOT = Path(__file__).resolve().parents[2]


def free_port() -> int:
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        return sock.getsockname()[1]


@pytest.fixture(scope="module")
def server(tmp_path_factory):
    port = free_port()
    session = tmp_path_factory.mktemp("smoke_session")
    env = dict(os.environ)
    env["PYTHONPATH"] = str(ROOT / "src") + os.pathsep + env.get("PYTHONPATH", "")
    env["X500_CONSOLE_TOKEN"] = TOKEN
    proc = subprocess.Popen(
        [sys.executable, "-m", "x500_companion", "--demo-sim", "--host", "127.0.0.1", "--port", str(port),
         "--session-dir", str(session)],
        env=env,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
    )
    base = "http://127.0.0.1:%d" % port
    deadline = time.time() + 40.0
    ready = False
    while time.time() < deadline and proc.poll() is None:
        try:
            if http.get(base + "/api/health", timeout=1.0).json().get("tick", 0) > 5:
                ready = True
                break
        except httpx.HTTPError:
            pass
        time.sleep(0.25)
    if not ready:
        proc.kill()
        pytest.fail("console did not start: %s" % proc.communicate()[0])
    yield {"base": base, "port": port, "session": session, "proc": proc}
    proc.terminate()
    try:
        proc.wait(timeout=10)
    except subprocess.TimeoutExpired:
        proc.kill()


def wait_state(base, predicate, timeout_s):
    deadline = time.time() + timeout_s
    snap = {}
    while time.time() < deadline:
        snap = http.get(base + "/api/state", timeout=2.0).json()
        if not snap.get("starting") and predicate(snap):
            return snap
        time.sleep(0.2)
    raise AssertionError("state condition not reached, last autonomy: %s" % snap.get("autonomy"))


def test_console_page_and_shell_assets(server):
    base = server["base"]
    page = http.get(base + "/")
    assert page.status_code == 200 and "X500 FIELD CONSOLE" in page.text
    for path in ("/static/app.css", "/static/app.js", "/manifest.webmanifest", "/sw.js", "/static/icons/icon-192.png"):
        assert http.get(base + path).status_code == 200, path


def test_requests_without_the_token_are_refused_over_a_real_socket(server):
    base = server["base"]
    assert httpx.get(base + "/api/state", timeout=5.0).status_code == 401
    assert httpx.post(base + "/api/command/rtl", headers={"X-X500-CSRF": "1", "Content-Type": "application/json"}).status_code == 401
    assert httpx.get(base + "/api/state", headers={"Host": "rebind.example"}, timeout=5.0).status_code == 400
    login = httpx.get(base + "/", timeout=5.0)
    assert login.status_code == 401 and 'name="token"' in login.text


def test_demo_vehicle_takes_off_and_the_loop_runs_in_real_time(server):
    base = server["base"]
    snap = wait_state(base, lambda s: s["vehicle"]["armed"] and s["vehicle"]["alt_rel_home_m"] > 4.5, 40.0)
    assert snap["vehicle"]["mode"] == "GUIDED" and snap["sim"]["commands"] is True
    first = http.get(base + "/api/state").json()
    time.sleep(2.0)
    second = http.get(base + "/api/state").json()
    rate = (second["tick"] - first["tick"]) / (second["t"] - first["t"])
    assert 15.0 <= rate <= 25.0, "control loop rate %.1f Hz" % rate
    assert second["frame_seq"] > first["frame_seq"]


def test_mjpeg_stream_over_a_real_socket(server):
    seqs = []
    with http.stream("GET", server["base"] + "/video.mjpg", params={"frames": 5}, timeout=20.0) as response:
        assert response.headers["content-type"].startswith("multipart/x-mixed-replace")
        body = b"".join(response.iter_bytes())
    for part in body.split(b"--x500frame"):
        if b"X-Frame-Seq: " in part:
            seqs.append(int(part.split(b"X-Frame-Seq: ")[1].split(b"\r\n")[0]))
            assert b"\xff\xd8" in part
    assert len(seqs) == 5 and seqs == sorted(seqs) and len(set(seqs)) >= 4


def test_websocket_stream_and_command_round_trip(server):
    async def session():
        url = "ws://127.0.0.1:%d/ws?token=%s" % (server["port"], TOKEN)
        ticks = []
        ack = None
        async with websockets.connect(url) as ws:
            await ws.send(json.dumps({"id": 1, "cmd": "orbit", "params": {}}))
            deadline = time.time() + 10.0
            while time.time() < deadline and (len(ticks) < 20 or ack is None):
                message = json.loads(await asyncio.wait_for(ws.recv(), timeout=5.0))
                if message["type"] == "state":
                    ticks.append(message["data"]["tick"])
                elif message["type"] == "ack":
                    ack = message
        return ticks, ack

    wait_state(server["base"], lambda s: s["vehicle"]["alt_rel_home_m"] > 4.5, 40.0)
    ticks, ack = asyncio.run(session())
    assert len(ticks) >= 20 and ticks == sorted(ticks)
    assert ack is not None and ack["id"] == 1 and ack["result"]["ok"] is True
    snap = wait_state(server["base"], lambda s: s["autonomy"]["state"] in ("TRANSIT", "ORBIT"), 5.0)
    assert snap["radar"]["orbit"] is not None


def test_hold_then_safe_land_over_rest(server):
    base = server["base"]
    assert http.post(base + "/api/command/hold", json={}).json()["ok"] is True
    wait_state(base, lambda s: s["autonomy"]["state"] == "HOLD", 5.0)
    result = http.post(base + "/api/command/safe_land", json={}).json()
    assert result["ok"] is True
    wait_state(base, lambda s: s["autonomy"]["controller"] == "slz_landing", 5.0)
    summary = http.get(base + "/api/summary").json()
    assert summary["safety"]["setpoints_sent"] > 0
    assert (server["session"] / "events.jsonl").exists()
