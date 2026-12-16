"""Console routes for offline map tiles and flight logs."""

import http.server
import os
import threading

import pytest

from helpers import console_client
from test_flightlog import fake_tool, flight_records, write_dataflash  # noqa: F401 - fake_tool is a fixture
from x500_companion import flightlog, tiles
from x500_companion.console.options import ConsoleOptions
from x500_companion.console.server import create_app
from x500_companion.flightlog import write_demo_session
from x500_companion.tiles import count_tiles, render_svg_tile, tile_for

HOME = (-35.363261, 149.165230)
BOX = {"south": -35.3645, "west": 149.1640, "north": -35.3620, "east": 149.1665}
PNG = b"\x89PNG\r\n\x1a\n" + b"\x00" * 40
JPG = b"\xff\xd8\xff\xe0" + b"\x00" * 40
SVG = "image/svg+xml"
NO_STORE = "no-cache, no-store, must-revalidate"
REPORT_KEYS = {"id", "kind", "name", "source", "started_utc", "metrics", "health", "home", "track", "series", "events"}
ROW_KEYS = ["id", "kind", "name", "started_utc", "size_bytes", "duration_s", "flight_time_s", "samples", "overall", "active"]
METRIC_KEYS = {
    "duration_s",
    "flight_time_s",
    "max_alt_m",
    "distance_m",
    "vib_rms_max",
    "vib_rms_mean",
    "batt_min_v",
    "batt_max_v",
    "batt_sag_v",
    "ekf_peak",
    "landing_error_m",
}
SERIES_KEYS = ["t", "lat", "lon", "alt_m", "batt_v", "ekf_var", "vib_rms"]
CHECK_IDS = ["duration", "max_alt", "distance", "vibration", "battery", "ekf", "landing"]


@pytest.fixture(autouse=True)
def isolated(tmp_path, monkeypatch):
    """No ambient settings, no tool, no network: only 127.0.0.1 may be asked for a tile."""
    for name in ("X500_TILE_UPSTREAM", "X500_LOGS_DIR", "X500_BINLOG_RS"):
        monkeypatch.delenv(name, raising=False)
    monkeypatch.setenv("X500_TILE_CACHE", str(tmp_path / "env-tile-cache"))
    monkeypatch.setattr(flightlog.shutil, "which", lambda name: None)
    real_opener = tiles.url_opener

    def local_only(url, timeout_s):
        assert url.startswith("http://127.0.0.1:"), "a test tried to reach %s" % url
        return real_opener(url, timeout_s)

    monkeypatch.setattr(tiles, "url_opener", local_only)


def make_client(stack, tmp_path, **options):
    options.setdefault("tile_cache_dir", tmp_path / "tiles")
    return console_client(create_app(stack.orch, options=ConsoleOptions(**options)))


@pytest.fixture()
def client(stack, tmp_path):
    with make_client(stack, tmp_path) as test_client:
        yield test_client


def fake_upstream(monkeypatch, data=PNG, content_type="image/png", error=None):
    """Replace the tile downloader. Returns the list of URLs it was asked for."""
    calls = []

    def opener(url, timeout_s):
        calls.append(url)
        if error is not None:
            raise error
        return data, content_type

    monkeypatch.setattr(tiles, "url_opener", opener)
    return calls


def stored_tiles(folder):
    return sorted(str(path.relative_to(folder)).replace(os.sep, "/") for path in folder.rglob("*") if path.is_file())


# Tiles ----------------------------------------------------------------------


def test_tile_is_generated_when_nothing_is_cached(client, tmp_path):
    z = 18
    x, y = tile_for(HOME[0], HOME[1], z)
    response = client.get("/api/tiles/%d/%d/%d" % (z, x, y))
    assert response.status_code == 200
    assert response.headers["content-type"].startswith(SVG)
    assert response.headers["x-tile-source"] == "generated"
    assert response.headers["cache-control"] == "public, max-age=300"
    assert response.text == render_svg_tile(z, x, y)
    assert 'width="256"' in response.text and "%d/%d/%d" % (z, x, y) in response.text
    forced = client.get("/api/tiles/%d/%d/%d.svg" % (z, x, y))
    assert forced.status_code == 200 and forced.text == response.text
    assert forced.headers["x-tile-source"] == "generated" and forced.headers["cache-control"] == "public, max-age=86400"
    # Looking at tiles does not fill the cache.
    assert not (tmp_path / "tiles").exists() and not (tmp_path / "env-tile-cache").exists()


def test_world_tile_and_grid_corners(client):
    for address in ("0/0/0", "1/1/1", "22/4194303/4194303", "5/31/0"):
        response = client.get("/api/tiles/" + address)
        assert response.status_code == 200 and response.headers["x-tile-source"] == "generated", address
        response.content.decode("ascii")


def test_cached_raster_tile_is_served(client):
    cache = client.app.state.tile_cache
    cache.store(16, 59922, 39658, "png", PNG)
    cache.store(16, 59923, 39658, "jpg", JPG)
    plain = client.get("/api/tiles/16/59922/39658")
    assert plain.status_code == 200 and plain.content == PNG
    assert plain.headers["content-type"] == "image/png" and plain.headers["x-tile-source"] == "cache"
    assert plain.headers["cache-control"] == "public, max-age=3600"
    suffixed = client.get("/api/tiles/16/59922/39658.png")
    assert suffixed.status_code == 200 and suffixed.content == PNG and suffixed.headers["x-tile-source"] == "cache"
    # .svg always is the generated tile, cached raster or not.
    drawn = client.get("/api/tiles/16/59922/39658.svg")
    assert drawn.headers["content-type"].startswith(SVG) and drawn.headers["x-tile-source"] == "generated"
    # A cached JPEG is a raster tile too. It keeps its own content type.
    photo = client.get("/api/tiles/16/59923/39658.png")
    assert photo.status_code == 200 and photo.content == JPG and photo.headers["content-type"] == "image/jpeg"


def test_png_tile_needs_a_cached_raster(client):
    response = client.get("/api/tiles/16/59922/39658.png")
    assert response.status_code == 404
    body = response.json()
    assert body["ok"] is False and body["code"] == "NOT_CACHED" and "16/59922/39658" in body["message"]
    assert response.headers["cache-control"] == NO_STORE
    # A generated tile in the cache is not a raster tile.
    client.app.state.tile_cache.store(16, 59922, 39658, "svg", b"<svg/>")
    assert client.get("/api/tiles/16/59922/39658.png").status_code == 404
    assert client.get("/api/tiles/16/59922/39658").headers["x-tile-source"] == "generated"


@pytest.mark.parametrize(
    "address, status, code",
    [
        ("3/8/1", 404, "TILE_OUT_OF_RANGE"),
        ("3/1/8", 404, "TILE_OUT_OF_RANGE"),
        ("23/0/0", 404, "TILE_OUT_OF_RANGE"),
        ("-1/0/0", 404, "TILE_OUT_OF_RANGE"),
        ("3/-1/2", 404, "TILE_OUT_OF_RANGE"),
        ("3/1/8.png", 404, "TILE_OUT_OF_RANGE"),
        ("3/1/abc", 400, "INVALID_TILE"),
        ("3/1/2.gif", 400, "INVALID_TILE"),
        ("3/1/2.svg.png", 400, "INVALID_TILE"),
        ("3/1/-2", 400, "INVALID_TILE"),
        ("3/1/123456789", 400, "INVALID_TILE"),
        ("3/1/2.", 400, "INVALID_TILE"),
        ("3/one/2", 400, "INVALID_REQUEST"),
        ("x/1/2", 400, "INVALID_REQUEST"),
    ],
)
def test_bad_tile_addresses(client, address, status, code):
    response = client.get("/api/tiles/" + address)
    assert response.status_code == status
    body = response.json()
    assert body["ok"] is False and body["code"] == code and body["message"]


def test_prefetch_offline_fills_the_cache(client, tmp_path):
    response = client.post("/api/tiles/prefetch", json=dict(BOX, z_min=15, z_max=19))
    assert response.status_code == 200 and response.headers["cache-control"] == NO_STORE
    first = response.json()
    expected = count_tiles(BOX["south"], BOX["west"], BOX["north"], BOX["east"], 15, 19)
    assert expected == 52
    assert first == {
        "ok": True,
        "tiles": 52,
        "bytes": first["bytes"],
        "generated": 52,
        "fetched": 0,
        "cached": 0,
        "failed": 0,
        "z_min": 15,
        "z_max": 19,
        "upstream_used": False,
        "upstream_aborted": False,
    }
    assert 20000 < first["bytes"] < 200000
    files = stored_tiles(tmp_path / "tiles")
    assert len(files) == 52 and all(name.endswith(".svg") for name in files)
    x, y = tile_for(HOME[0], HOME[1], 17)
    assert "17/%d/%d.svg" % (x, y) in files
    again = client.post("/api/tiles/prefetch", json=dict(BOX, z_min=15, z_max=19)).json()
    assert (again["cached"], again["generated"], again["tiles"], again["bytes"]) == (52, 0, 52, first["bytes"])
    status = client.get("/api/tiles/status")
    assert status.status_code == 200 and status.headers["cache-control"] == NO_STORE
    assert status.json() == {"tiles": 52, "bytes": first["bytes"], "zoom_levels": [15, 16, 17, 18, 19], "upstream_configured": False}


def test_prefetch_uses_the_default_zoom_range(client):
    result = client.post("/api/tiles/prefetch", json=BOX).json()
    assert result["ok"] is True and (result["z_min"], result["z_max"]) == (14, 18)
    assert result["tiles"] == count_tiles(BOX["south"], BOX["west"], BOX["north"], BOX["east"], 14, 18)


def test_status_of_an_empty_cache(client):
    assert client.get("/api/tiles/status").json() == {"tiles": 0, "bytes": 0, "zoom_levels": [], "upstream_configured": False}


def test_prefetch_refuses_too_many_tiles(client, tmp_path):
    big = {"south": -36.0, "west": 149.0, "north": -35.0, "east": 150.0, "z_min": 15, "z_max": 19}
    response = client.post("/api/tiles/prefetch", json=big)
    assert response.status_code == 400
    body = response.json()
    assert body["ok"] is False and body["code"] == "TOO_MANY_TILES" and body["message"]
    assert body["tiles"] == count_tiles(-36.0, 149.0, -35.0, 150.0, 15, 19) > 4000
    small = client.post("/api/tiles/prefetch", json=dict(BOX, z_min=15, z_max=19, max_tiles=51))
    assert small.status_code == 400 and small.json()["code"] == "TOO_MANY_TILES" and small.json()["tiles"] == 52
    assert client.post("/api/tiles/prefetch", json=dict(BOX, z_min=15, z_max=19, max_tiles=52)).status_code == 200
    assert client.get("/api/tiles/status").json()["tiles"] == 52


@pytest.mark.parametrize(
    "change, code",
    [
        ({"south": -35.0}, "INVALID_BBOX"),
        ({"west": 150.0}, "INVALID_BBOX"),
        ({"z_min": 18, "z_max": 15}, "INVALID_ZOOM"),
        # A request cannot name an upstream at all (X5-7), valid or not.
        ({"upstream": "ftp://127.0.0.1/{z}/{x}/{y}.png"}, "INVALID_REQUEST"),
        ({"upstream": "http://127.0.0.1:9/tiles.png"}, "INVALID_REQUEST"),
        ({"upstream": "http://127.0.0.1:9/{z}/{x}/{y}.png"}, "INVALID_REQUEST"),
        ({"north": 90.0}, "INVALID_REQUEST"),
        ({"east": 181.0}, "INVALID_REQUEST"),
        ({"z_max": 23}, "INVALID_REQUEST"),
        ({"max_tiles": 20001}, "INVALID_REQUEST"),
        ({"max_tiles": 0}, "INVALID_REQUEST"),
        ({"south": "south"}, "INVALID_REQUEST"),
        ({"surprise": 1}, "INVALID_REQUEST"),
    ],
)
def test_prefetch_rejects_bad_requests(client, tmp_path, change, code):
    response = client.post("/api/tiles/prefetch", json=dict(BOX, **change))
    assert response.status_code == 400
    body = response.json()
    assert body["ok"] is False and body["code"] == code and body["message"]
    assert not (tmp_path / "tiles").exists()


def test_prefetch_needs_a_body(client):
    assert client.post("/api/tiles/prefetch").status_code == 400
    assert client.post("/api/tiles/prefetch", json={"south": -35.3645}).json()["code"] == "INVALID_REQUEST"


@pytest.mark.parametrize("template", ["ftp://127.0.0.1/{z}/{x}/{y}.png", "http://127.0.0.1:9/tiles.png"])
def test_an_invalid_configured_upstream_is_refused(stack, tmp_path, monkeypatch, template):
    calls = fake_upstream(monkeypatch)
    with make_client(stack, tmp_path, tile_upstream=template) as client:
        response = client.post("/api/tiles/prefetch", json=dict(BOX, z_min=15, z_max=15))
    assert response.status_code == 400 and response.json()["code"] == "INVALID_UPSTREAM" and calls == []


def test_prefetch_from_the_configured_upstream_fills_the_cache(stack, monkeypatch, tmp_path):
    calls = fake_upstream(monkeypatch)
    body = dict(BOX, z_min=15, z_max=16)
    with make_client(stack, tmp_path, tile_upstream="http://127.0.0.1:9/map/{z}/{x}/{y}.png") as client:
        result = client.post("/api/tiles/prefetch", json=body).json()
        assert result["ok"] is True and result["upstream_used"] is True and result["upstream_aborted"] is False
        assert result["fetched"] == result["tiles"] == len(calls) and result["generated"] == result["failed"] == 0
        x, y = tile_for(HOME[0], HOME[1], 16)
        assert "http://127.0.0.1:9/map/16/%d/%d.png" % (x, y) in calls
        assert all(name.endswith(".png") for name in stored_tiles(tmp_path / "tiles"))
        tile = client.get("/api/tiles/16/%d/%d" % (x, y))
        assert tile.content == PNG and tile.headers["x-tile-source"] == "cache" and tile.headers["content-type"] == "image/png"
        # The next prefetch finds every tile in the cache and asks for nothing.
        del calls[:]
        again = client.post("/api/tiles/prefetch", json=body).json()
        assert again["cached"] == again["tiles"] and calls == []


def test_no_upstream_is_asked_without_a_template(client, monkeypatch):
    calls = fake_upstream(monkeypatch)
    result = client.post("/api/tiles/prefetch", json=dict(BOX, z_min=15, z_max=17)).json()
    assert result["upstream_used"] is False and result["generated"] == result["tiles"] and calls == []
    assert client.get("/api/tiles/17/119845/79316").status_code == 200 and calls == []


def test_prefetch_uses_the_upstream_the_operator_configured(stack, tmp_path, monkeypatch):
    calls = fake_upstream(monkeypatch, data=JPG, content_type="image/jpeg")
    with make_client(stack, tmp_path, tile_upstream="http://127.0.0.1:9/configured/{z}/{x}/{y}") as client:
        assert client.get("/api/tiles/status").json()["upstream_configured"] is True
        assert calls == []
        result = client.post("/api/tiles/prefetch", json=dict(BOX, z_min=15, z_max=15)).json()
        assert result["upstream_used"] is True and result["fetched"] == result["tiles"] == len(calls)
        assert all(url.startswith("http://127.0.0.1:9/configured/15/") for url in calls)
        # A template in the request is refused: only the configured one is used.
        del calls[:]
        body = dict(BOX, z_min=16, z_max=16, upstream="http://127.0.0.1:9/request/{z}/{x}/{y}")
        response = client.post("/api/tiles/prefetch", json=body)
        assert response.status_code == 400 and response.json()["code"] == "INVALID_REQUEST" and calls == []


def test_upstream_from_the_environment(stack, tmp_path, monkeypatch):
    calls = fake_upstream(monkeypatch)
    monkeypatch.setenv("X500_TILE_UPSTREAM", "http://127.0.0.1:9/env/{z}/{x}/{y}.png")
    with make_client(stack, tmp_path) as client:
        assert client.get("/api/tiles/status").json()["upstream_configured"] is True
        result = client.post("/api/tiles/prefetch", json=dict(BOX, z_min=15, z_max=15)).json()
        assert result["fetched"] == result["tiles"] and all(url.startswith("http://127.0.0.1:9/env/15/") for url in calls)


def test_prefetch_falls_back_to_generated_tiles_when_the_upstream_fails(stack, monkeypatch, tmp_path):
    calls = fake_upstream(monkeypatch, error=OSError("refused"))
    body = dict(BOX, z_min=15, z_max=19)
    with make_client(stack, tmp_path, tile_upstream="http://127.0.0.1:9/{z}/{x}/{y}.png") as client:
        response = client.post("/api/tiles/prefetch", json=body)
    assert response.status_code == 200
    result = response.json()
    assert result["ok"] is True and result["upstream_used"] is True and result["upstream_aborted"] is True
    assert result["failed"] == len(calls) == tiles.UPSTREAM_MAX_CONSECUTIVE_FAILURES
    assert result["fetched"] == 0 and result["generated"] == result["tiles"] == 52
    assert all(name.endswith(".svg") for name in stored_tiles(tmp_path / "tiles"))


def test_prefetch_downloads_from_a_local_tile_server(stack, tmp_path):
    seen = []

    class Handler(http.server.BaseHTTPRequestHandler):
        def do_GET(self):
            seen.append((self.path, self.headers.get("User-Agent")))
            self.send_response(200)
            self.send_header("Content-Type", "image/png")
            self.send_header("Content-Length", str(len(PNG)))
            self.end_headers()
            self.wfile.write(PNG)

        def log_message(self, *args):
            pass

    server = http.server.HTTPServer(("127.0.0.1", 0), Handler)
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    template = "http://127.0.0.1:%d/t/{z}/{x}/{y}.png" % server.server_address[1]
    try:
        with make_client(stack, tmp_path, tile_upstream=template) as client:
            result = client.post("/api/tiles/prefetch", json=dict(BOX, z_min=15, z_max=16)).json()
            x, y = tile_for(HOME[0], HOME[1], 15)
            cached = client.get("/api/tiles/15/%d/%d.png" % (x, y)).content
    finally:
        server.shutdown()
        server.server_close()
        thread.join(5.0)
    assert result["fetched"] == result["tiles"] == len(seen) and result["failed"] == 0
    assert all(path.startswith("/t/1") and path.endswith(".png") for path, _ in seen)
    assert {agent for _, agent in seen} == {tiles.USER_AGENT}
    assert cached == PNG


def test_tile_cache_folder_comes_from_the_environment(stack, tmp_path):
    with console_client(create_app(stack.orch, options=ConsoleOptions())) as client:
        client.post("/api/tiles/prefetch", json=dict(BOX, z_min=15, z_max=15))
    assert len(stored_tiles(tmp_path / "env-tile-cache")) == count_tiles(BOX["south"], BOX["west"], BOX["north"], BOX["east"], 15, 15)


# Flight logs ----------------------------------------------------------------


def assert_report_contract(report):
    assert REPORT_KEYS <= set(report)
    assert report["kind"] in ("session", "dataflash") and report["source"] in ("session", "binlog-rs", "builtin")
    assert METRIC_KEYS <= set(report["metrics"])
    health = report["health"]
    assert health["overall"] in ("PASS", "WARN", "FAIL")
    assert [check["id"] for check in health["checks"]] == CHECK_IDS
    for check in health["checks"]:
        assert set(check) == {"id", "label", "value", "unit", "status", "detail"}
        assert check["status"] in ("PASS", "WARN", "FAIL", "N/A")
    assert list(report["series"]) == SERIES_KEYS
    assert len({len(values) for values in report["series"].values()}) == 1
    assert len(report["series"]["t"]) <= 600 and len(report["track"]) <= 600 and len(report["events"]) <= 200
    assert all(len(point) == 4 for point in report["track"])
    assert all(set(event) == {"t", "kind", "message"} for event in report["events"])
    assert report["home"] is None or set(report["home"]) == {"lat", "lon"}


def test_log_list_shows_the_running_session(client):
    response = client.get("/api/logs")
    assert response.status_code == 200 and response.headers["cache-control"] == NO_STORE
    body = response.json()
    assert set(body) == {"logs", "count", "binlog"}
    assert body["count"] == 1 and body["binlog"] == {"available": False, "path_configured": False}
    row = body["logs"][0]
    assert list(row) == ROW_KEYS
    assert (row["id"], row["kind"], row["name"], row["active"]) == ("s-session", "session", "session", True)
    assert row["started_utc"].endswith("Z") and row["overall"] in ("PASS", "WARN", "FAIL")


def test_recorded_flight_is_reported(stack, tmp_path):
    orch = stack.orch
    stack.run(3.0)
    assert orch.command("takeoff")["ok"]
    stack.run(14.0)
    assert orch.command("land_now")["ok"]
    stack.run(40.0, until=lambda: not orch.state.armed)
    stack.run(3.0)
    with make_client(stack, tmp_path) as client:
        row = client.get("/api/logs").json()["logs"][0]
        assert row["active"] is True and row["flight_time_s"] > 10.0 and row["samples"] > 20
        response = client.get("/api/logs/s-session")
        assert response.status_code == 200 and response.headers["cache-control"] == NO_STORE
        report = response.json()
    assert_report_contract(report)
    assert (report["id"], report["kind"], report["source"], report["name"]) == ("s-session", "session", "session", "session")
    metrics = report["metrics"]
    assert metrics["flight_time_s"] == row["flight_time_s"] and metrics["duration_s"] == row["duration_s"]
    assert metrics["max_alt_m"] == pytest.approx(6.0, abs=0.5)
    assert metrics["landing_error_m"] < 1.0 and metrics["batt_min_v"] > 14.0
    assert len(report["track"]) == row["samples"] and max(point[3] for point in report["track"]) > 5.0
    assert report["home"]["lat"] == pytest.approx(orch.state.home_lat, abs=5e-6)
    assert report["profile"] == orch.battery_profile.name
    kinds = [event["kind"] for event in report["events"]]
    assert "ARMED" in kinds and "DISARMED" in kinds
    assert report["health"]["overall"] == row["overall"]


def test_demo_log_can_be_written_and_read(client, tmp_path):
    response = client.post("/api/logs/demo")
    assert response.status_code == 200 and response.json() == {"ok": True, "id": "s-demo-flight-seed1"}
    assert client.post("/api/logs/demo", json={}).json() == {"ok": True, "id": "s-demo-flight-seed1"}
    assert client.post("/api/logs/demo", json={"duration_s": 60, "seed": 5}).json() == {"ok": True, "id": "s-demo-flight-seed5"}
    # The default sessions folder is the one that holds the running session.
    assert sorted(path.name for path in tmp_path.iterdir() if path.is_dir()) == ["demo-flight-seed1", "demo-flight-seed5", "session"]
    listing = client.get("/api/logs").json()
    assert listing["count"] == 3
    rows = {row["id"]: row for row in listing["logs"]}
    assert set(rows) == {"s-session", "s-demo-flight-seed1", "s-demo-flight-seed5"}
    assert rows["s-demo-flight-seed1"]["active"] is False and rows["s-demo-flight-seed1"]["overall"] == "PASS"
    assert rows["s-demo-flight-seed1"]["duration_s"] == pytest.approx(180.0, abs=2.0)
    assert rows["s-demo-flight-seed5"]["duration_s"] == pytest.approx(60.0, abs=2.0)
    stamps = [row["started_utc"] for row in listing["logs"]]
    assert stamps == sorted(stamps, reverse=True)
    report = client.get("/api/logs/s-demo-flight-seed1").json()
    assert_report_contract(report)
    assert report["health"]["overall"] == "PASS" and report["source"] == "session"
    assert report["home"] == {"lat": HOME[0], "lon": HOME[1]}
    assert 200 < len(report["track"]) <= 600 and report["track"][0][0] == report["series"]["t"][0]
    assert report["metrics"]["max_alt_m"] == pytest.approx(12.0, abs=0.1)
    assert [check["status"] for check in report["health"]["checks"]] == ["PASS"] * 7


@pytest.mark.parametrize("body", [{"duration_s": 5}, {"duration_s": 5000}, {"seed": -1}, {"seed": "x"}, {"name": "x"}, [1]])
def test_demo_log_rejects_bad_requests(client, tmp_path, body):
    response = client.post("/api/logs/demo", json=body)
    assert response.status_code == 400 and response.json()["code"] == "INVALID_REQUEST"
    assert [path.name for path in tmp_path.iterdir() if path.is_dir()] == ["session"]


@pytest.mark.parametrize(
    "log_id",
    ["nope", "demo", "s-missing", "s-..", "..%2F..%2Fetc%2Fpasswd", "s-..%2Foutside", "b0-..%2Foutside%2Fsecret.bin", "b0-secret.bin", "b7-flight.bin", "s-%2E%2E", "%2E%2E"],
)
def test_unknown_and_escaping_log_ids(stack, tmp_path, log_id):
    outside = tmp_path / "outside"
    write_demo_session(tmp_path, name="outside")
    write_dataflash(outside / "secret.bin", flight_records())
    sessions = tmp_path / "sessions"
    write_demo_session(sessions)
    with make_client(stack, tmp_path, sessions_root=sessions, logs_dirs=(tmp_path / "df",)) as client:
        assert client.get("/api/logs/s-demo-flight-seed1").status_code == 200
        response = client.get("/api/logs/" + log_id)
    assert response.status_code == 404
    if response.headers["content-type"].startswith("application/json"):
        body = response.json()
        # An id that is not one path segment never reaches the route.
        assert body.get("code", "NOT_FOUND") == "NOT_FOUND"
        if "code" in body:
            assert body["ok"] is False and body["message"]


def test_unknown_log_error_body(client):
    response = client.get("/api/logs/nope")
    assert response.status_code == 404 and response.headers["cache-control"] == NO_STORE
    body = response.json()
    assert set(body) == {"ok", "code", "message"} and body["ok"] is False and body["code"] == "NOT_FOUND"


def dataflash_folder(tmp_path):
    folder = tmp_path / "df"
    folder.mkdir()
    write_dataflash(folder / "00000012.BIN", flight_records())
    (folder / "garbage.bin").write_bytes(bytes(range(256)) * 8)
    (folder / "readme.txt").write_text("not a log")
    return folder


def test_dataflash_logs_are_listed_and_reported(stack, tmp_path, monkeypatch):
    folder = dataflash_folder(tmp_path)
    with make_client(stack, tmp_path, logs_dirs=(folder,)) as client:
        rows = {row["id"]: row for row in client.get("/api/logs").json()["logs"]}
        assert set(rows) == {"s-session", "b0-00000012.BIN", "b0-garbage.bin"}
        raw = rows["b0-00000012.BIN"]
        assert (raw["kind"], raw["name"], raw["active"]) == ("dataflash", "00000012.BIN", False)
        assert raw["size_bytes"] == (folder / "00000012.BIN").stat().st_size
        # Nothing is parsed for the list. The figures appear once the report was read.
        assert raw["overall"] is None and raw["duration_s"] is None and raw["flight_time_s"] is None
        response = client.get("/api/logs/b0-00000012.BIN")
        assert response.status_code == 200
        report = response.json()
        assert_report_contract(report)
        assert (report["id"], report["kind"], report["source"]) == ("b0-00000012.BIN", "dataflash", "builtin")
        metrics = report["metrics"]
        assert metrics["duration_s"] == pytest.approx(39.9, abs=0.1) and metrics["max_alt_m"] == pytest.approx(8.0, abs=0.01)
        assert metrics["landing_error_m"] == pytest.approx(0.4, abs=0.05) and metrics["ekf_peak"] == pytest.approx(0.62)
        assert report["health"]["overall"] == "WARN" and report["home"] == {"lat": HOME[0], "lon": HOME[1]}
        assert len(report["track"]) == 400 and report["tool"] is None
        listed = [row for row in client.get("/api/logs").json()["logs"] if row["id"] == "b0-00000012.BIN"][0]
        assert listed["overall"] == "WARN" and listed["duration_s"] == metrics["duration_s"] and listed["samples"] == 400
        # A file that is not a DataFlash log.
        bad = client.get("/api/logs/b0-garbage.bin")
        assert bad.status_code == 422
        assert bad.json()["ok"] is False and bad.json()["code"] == "UNREADABLE" and bad.json()["message"]
        assert client.get("/api/logs/b0-readme.txt").status_code == 404
        # A log past the size limit of the built-in reader.
        monkeypatch.setattr(flightlog, "BUILTIN_MAX_BYTES", 1000)
        (folder / "00000013.BIN").write_bytes((folder / "00000012.BIN").read_bytes())
        large = client.get("/api/logs/b0-00000013.BIN")
        assert large.status_code == 413 and large.json()["code"] == "TOO_LARGE"


def test_dataflash_folders_from_the_environment_and_the_sessions_folder(stack, tmp_path, monkeypatch):
    env_folder = tmp_path / "env-logs"
    env_folder.mkdir()
    write_dataflash(env_folder / "env.bin", flight_records())
    default_folder = tmp_path / "logs"
    default_folder.mkdir()
    write_dataflash(default_folder / "default.bin", flight_records())
    monkeypatch.setenv("X500_LOGS_DIR", str(env_folder))
    with make_client(stack, tmp_path) as client:
        ids = {row["id"] for row in client.get("/api/logs").json()["logs"]}
        assert ids == {"s-session", "b0-env.bin", "b1-default.bin"}
        assert client.get("/api/logs/b1-default.bin").json()["name"] == "default.bin"


@pytest.mark.skipif(os.name == "nt", reason="the fake tool is a script with a shebang line")
def test_configured_binlog_tool_is_used(stack, tmp_path, fake_tool):  # noqa: F811 - the fixture
    tool, tool_folder = fake_tool
    folder = dataflash_folder(tmp_path)
    with make_client(stack, tmp_path, logs_dirs=(folder,), binlog_path=tool) as client:
        assert client.get("/api/logs").json()["binlog"] == {"available": True, "path_configured": True}
        report = client.get("/api/logs/b0-00000012.BIN").json()
        assert_report_contract(report)
        assert report["source"] == "binlog-rs" and report["tool"]["name"] == "binlog-rs" and report["tool"]["version"] == "9.9.9"
        assert report["metrics"]["batt_min_v"] == 15.5 and report["metrics"]["ekf_peak"] == 0.31
        # When the tool stops working the built-in reader takes over.
        (tool_folder / "mode").write_text("fail")
        (folder / "00000014.BIN").write_bytes((folder / "00000012.BIN").read_bytes())
        fallback = client.get("/api/logs/b0-00000014.BIN").json()
        assert fallback["source"] == "builtin" and "built-in reader" in fallback["notes"][0]
    with make_client(stack, tmp_path, logs_dirs=(folder,), binlog_path=str(tmp_path / "no-such-tool")) as client:
        assert client.get("/api/logs").json()["binlog"] == {"available": False, "path_configured": True}
        assert client.get("/api/logs/b0-00000012.BIN").json()["source"] == "builtin"


def test_reports_follow_the_selected_battery_profile(stack, client):
    client.post("/api/logs/demo", json={"duration_s": 40})
    def battery_check():
        report = client.get("/api/logs/s-demo-flight-seed1").json()
        return report["profile"], [check for check in report["health"]["checks"] if check["id"] == "battery"][0]

    profile, lipo = battery_check()
    assert profile == "battery_zeee_lipo" and lipo["status"] == "PASS"
    assert stack.orch.command("set_battery_profile", profile="battery_auline_liion")["ok"]
    profile, liion = battery_check()
    # The same log, graded against the low voltage of the other pack.
    assert profile == "battery_auline_liion" and liion["status"] == "PASS"
    assert liion["value"] == lipo["value"] and liion["detail"] != lipo["detail"]


def test_routes_are_in_the_api_description(client):
    schema = client.get("/api/openapi.json").json()
    paths = schema["paths"]
    assert "get" in paths["/api/tiles/{z}/{x}/{y}"] and "get" in paths["/api/tiles/status"]
    assert "post" in paths["/api/tiles/prefetch"] and "post" in paths["/api/logs/demo"]
    assert "get" in paths["/api/logs"] and "get" in paths["/api/logs/{log_id}"]
    components = schema["components"]["schemas"]
    assert set(components["TilePrefetchRequest"]["required"]) == {"south", "west", "north", "east"}
    assert {"z_min", "z_max", "max_tiles"} <= set(components["TilePrefetchRequest"]["properties"])
    # The upstream comes from the operator configuration only (Mythos X5-7).
    assert "upstream" not in components["TilePrefetchRequest"]["properties"]
    assert set(components["DemoLogRequest"]["properties"]) == {"duration_s", "seed"}
    assert paths["/api/tiles/{z}/{x}/{y}"]["get"]["tags"] == ["tiles"] and paths["/api/logs"]["get"]["tags"] == ["logs"]
