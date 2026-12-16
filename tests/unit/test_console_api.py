"""Field console server: REST, WebSocket, MJPEG and the offline PWA shell."""

import json
import re
from pathlib import Path

import cv2
import numpy as np
import pytest

from helpers import console_client
from x500_companion import __version__
from x500_companion.console.server import BOUNDARY, COMMANDS, STATIC_DIR, CommandError, create_app, validate_command

TEXT_ASSETS = ["/", "/static/app.css", "/static/app.js", "/manifest.webmanifest", "/sw.js"]
REQUIRED_CONTROLS = ["SAFE LAND", "INJECT HAZARD ABORT", "GPS-KILL TEST", "TAP-TO-ORBIT", "HOLD", "RTL"]


@pytest.fixture()
def flying(stack):
    stack.airborne(10.0, -6.0, 8.0)
    return stack


@pytest.fixture()
def client(flying):
    with console_client(create_app(flying.orch)) as test_client:
        yield test_client


def wait_for(socket, kind, limit=20):
    for _ in range(limit):
        message = json.loads(socket.receive_text())
        if message["type"] == kind:
            return message
    raise AssertionError("no %s message" % kind)


# PWA shell ---------------------------------------------------------------


def test_index_is_a_valid_ipad_web_app_page(client):
    response = client.get("/")
    assert response.status_code == 200 and response.headers["content-type"].startswith("text/html")
    html = response.text
    assert '<meta name="apple-mobile-web-app-capable" content="yes">' in html
    assert '<meta name="apple-mobile-web-app-status-bar-style" content="black-translucent">' in html
    assert "viewport-fit=cover" in html and "width=device-width" in html
    assert '<link rel="manifest" href="/manifest.webmanifest">' in html
    assert '<link rel="apple-touch-icon" href="/static/icons/icon-180.png">' in html
    for label in REQUIRED_CONTROLS:
        assert ">%s<" % label in html, label
    for element in ('id="video"', 'id="overlay"', 'id="radar"', 'id="timeline"', 'id="summaryModal"', 'id="autonomyPill"'):
        assert element in html, element


def test_every_asset_referenced_by_the_page_is_served_locally(client):
    html = client.get("/").text
    refs = re.findall(r'(?<![\w-])(?:href|src)="([^"]+)"', html)
    assert len(refs) >= 5
    for ref in refs:
        assert ref.startswith("/") and not ref.startswith("//"), ref
        assert client.get(ref).status_code == 200, ref


@pytest.mark.parametrize("path", TEXT_ASSETS)
def test_served_text_assets_make_no_external_requests(client, path):
    response = client.get(path)
    assert response.status_code == 200
    text = response.text
    assert "http://" not in text and "https://" not in text, path
    for marker in ("//cdn", "googleapis", "gstatic", "unpkg", "jsdelivr", "cloudflare", "@import", "@font-face"):
        assert marker not in text.lower(), "%s contains %s" % (path, marker)
    assert not re.search(r"""(?:src|href)\s*=\s*["']//""", text)


def test_bundled_static_files_contain_no_absolute_urls():
    files = [p for p in STATIC_DIR.rglob("*") if p.is_file()]
    assert len(files) >= 8
    for path in files:
        if path.suffix == ".png":
            continue
        text = path.read_text(encoding="ascii")
        assert "http://" not in text and "https://" not in text, path.name


def test_static_assets_have_correct_content_types(client):
    assert client.get("/static/app.css").headers["content-type"].startswith("text/css")
    assert "javascript" in client.get("/static/app.js").headers["content-type"]
    assert client.get("/static/missing.js").status_code == 404


def test_manifest_is_a_valid_standalone_web_app_manifest(client):
    response = client.get("/manifest.webmanifest")
    assert response.headers["content-type"].startswith("application/manifest+json")
    manifest = response.json()
    assert manifest["display"] == "standalone" and manifest["start_url"] == "/" and manifest["scope"] == "/"
    assert manifest["name"] and manifest["short_name"] and manifest["theme_color"] == manifest["background_color"]
    sizes = set()
    for icon in manifest["icons"]:
        png = client.get(icon["src"])
        assert png.status_code == 200 and png.headers["content-type"] == "image/png"
        image = cv2.imdecode(np.frombuffer(png.content, np.uint8), cv2.IMREAD_COLOR)
        width, height = (int(v) for v in icon["sizes"].split("x"))
        assert image.shape[:2] == (height, width)
        sizes.add(icon["sizes"])
    assert {"180x180", "192x192", "512x512"} <= sizes
    assert any(icon.get("purpose") == "maskable" for icon in manifest["icons"])


def test_service_worker_is_served_at_the_root_scope(client):
    response = client.get("/sw.js")
    assert response.status_code == 200 and "javascript" in response.headers["content-type"]
    assert response.headers["service-worker-allowed"] == "/"
    assert "no-cache" in response.headers["cache-control"]
    script = response.text
    for handler in ("'install'", "'activate'", "'fetch'"):
        assert handler in script
    shell = re.findall(r"'(/[^']*)'", script.split("];")[0])
    assert "/" in shell and "/static/app.js" in shell and "/static/app.css" in shell
    for path in shell:
        assert client.get(path).status_code == 200, path
    # Live data must never come from the cache.
    assert "/api/" in script and "/video.mjpg" in script


def test_apple_touch_icon_fallback_path(client):
    response = client.get("/apple-touch-icon.png")
    assert response.status_code == 200 and response.headers["content-type"] == "image/png"


def test_touch_targets_are_at_least_44_px():
    css = (STATIC_DIR / "app.css").read_text(encoding="ascii")
    heights = []
    for selector, body in re.findall(r"([^{}]+)\{([^{}]*)\}", css):
        if ".btn" in selector or ".chip-btn" in selector:
            heights += [int(v) for v in re.findall(r"min-height:\s*(\d+)px", body)]
    assert heights
    button_heights = [h for h in heights if h != 30]  # 30 px is the radar range chip
    assert min(button_heights) >= 44
    assert re.search(r"\.btn\s*\{[^}]*min-width:\s*44px", css)
    assert "env(safe-area-inset-top)" in css and "orientation: portrait" in css


def test_script_only_references_elements_that_exist_in_the_page():
    html = (STATIC_DIR / "index.html").read_text(encoding="ascii")
    script = (STATIC_DIR / "app.js").read_text(encoding="ascii")
    ids = set(re.findall(r"\$\('([A-Za-z0-9_]+)'\)", script))
    assert len(ids) > 30
    for element_id in ids:
        assert 'id="%s"' % element_id in html, element_id
    for command in re.findall(r'data-cmd="([a-z_]+)"', html):
        assert command in COMMANDS, command
    for command in re.findall(r"runCommand\('([a-z_]+)'", script):
        assert command in COMMANDS, command


def test_script_reads_only_fields_the_snapshot_provides(client):
    snap = client.get("/api/state").json()
    assert {"nav_source", "source_set", "healthy", "flags"} <= set(snap["vehicle"]["ekf"])
    assert {"voltage", "current", "sag", "min_voltage", "consumed_mah", "remaining_pct"} <= set(snap["vehicle"]["battery"])
    assert {"range_agl_m", "range_variance_m2", "range_variance_limit_m2", "flat_ok", "backend"} <= set(snap["perception"])
    assert {"hazards", "candidates", "target", "home_lock", "orbit_target"} == set(snap["overlay"])
    assert {"vehicle", "yaw", "fence_radius_m", "orbit", "pad", "aborted_pad", "hazards"} == set(snap["radar"])
    assert {"batt_low_v", "batt_critical_v", "clamps"} <= set(snap["safety"])


# REST --------------------------------------------------------------------


def test_health(client):
    body = client.get("/api/health").json()
    assert body["ok"] is True and body["version"] == __version__ and body["sim"] is True and body["tick"] > 0


def test_state_returns_the_latest_snapshot(client, flying):
    response = client.get("/api/state")
    assert response.status_code == 200 and "no-cache" in response.headers["cache-control"]
    snap = response.json()
    assert snap["tick"] == flying.orch.tick_count
    assert snap["autonomy"]["state"] == "IDLE" and snap["vehicle"]["mode"] == "GUIDED" and snap["vehicle"]["armed"]
    flying.run(1.0)
    assert client.get("/api/state").json()["tick"] > snap["tick"]


def test_state_before_the_first_tick_is_a_placeholder(tmp_path):
    from helpers import new_stack

    stack = new_stack(tmp_path)
    with console_client(create_app(stack.orch)) as fresh:
        assert fresh.get("/api/state").json()["starting"] is True
        assert fresh.get("/api/frame.jpg").status_code == 503
    stack.orch.recorder.close()


def test_commands_listing(client):
    listing = client.get("/api/commands").json()["commands"]
    assert set(listing) == set(COMMANDS)
    assert listing["orbit"] == ["east", "north", "radius_m", "speed_ms", "u", "v"]


def test_safe_land_command_starts_the_controller(client, flying):
    response = client.post("/api/command/safe_land", json={"north": 14.0, "east": -8.0})
    assert response.status_code == 200
    assert response.json() == {"ok": True, "message": "safe landing started"}
    flying.run(1.0)
    snap = client.get("/api/state").json()
    assert snap["autonomy"]["state"] == "APPROACH" and snap["autonomy"]["controller"] == "slz_landing"


def test_command_without_a_body(client, flying):
    assert client.post("/api/command/hold").json()["ok"] is True
    assert flying.orch.autonomy_state == "HOLD"


def test_tap_to_orbit_over_rest(client, flying):
    result = client.post("/api/command/orbit", json={"u": 0.5, "v": 0.3}).json()
    assert result["ok"] is True and result["target"][0] > 10.0
    flying.run(0.5)
    snap = client.get("/api/state").json()
    assert snap["autonomy"]["state"] == "TRANSIT" and snap["radar"]["orbit"] is not None
    assert snap["overlay"]["orbit_target"] is not None


def test_inject_hazard_gps_kill_and_rtl_over_rest(client, flying):
    assert client.post("/api/command/inject_hazard", json={"north": 11.0, "east": -6.0}).json()["ok"] is True
    assert len(flying.world.dynamic_obstacles()) == 1
    flying.sim.place_airborne(10.0, -6.0, 4.0)
    flying.run(2.0)
    assert client.post("/api/command/gps_kill", json={}).json()["ok"] is True
    flying.run(1.0)
    assert flying.sim.ekf_source == 2
    assert client.post("/api/command/hold", json={}).json()["ok"] is True
    assert client.post("/api/command/rtl", json={}).json()["ok"] is True
    flying.run(1.0)
    assert flying.sim.mode_name == "RTL"


def test_refused_command_is_a_normal_answer(client, flying):
    flying.sim.set_mode_name("LOITER")
    flying.run(1.0)
    response = client.post("/api/command/safe_land", json={})
    assert response.status_code == 200
    body = response.json()
    assert body["ok"] is False and "GUIDED" in body["message"]


def test_engage_after_a_pilot_override(client, flying):
    client.post("/api/command/safe_land", json={})
    flying.run(2.0)
    flying.sim.set_mode_name("LOITER")
    flying.run(1.0)
    assert client.get("/api/state").json()["autonomy"]["yielded"] is True
    assert client.post("/api/command/engage").json()["ok"] is False
    flying.sim.set_mode_name("GUIDED")
    flying.run(1.0)
    assert client.post("/api/command/engage").json()["ok"] is True
    flying.run(0.1)  # the snapshot is republished on the next control tick
    assert client.get("/api/state").json()["autonomy"]["yielded"] is False


@pytest.mark.parametrize(
    "name,payload,status",
    [
        ("self_destruct", {}, 404),
        ("safe_land", {"north": "abc"}, 400),
        ("safe_land", {"altitude": 3.0}, 400),
        ("safe_land", {"north": True}, 400),
        ("orbit", [1, 2], 400),
        ("gps_kill", {"simulate": "yes"}, 400),
    ],
)
def test_malformed_commands_are_rejected(client, flying, name, payload, status):
    sent = flying.orch.client.setpoints_sent
    response = client.post("/api/command/%s" % name, json=payload)
    assert response.status_code == status and "detail" in response.json()
    flying.run(0.5)
    assert flying.orch.autonomy_state == "IDLE" and flying.orch.client.setpoints_sent == sent


def test_invalid_json_body_is_rejected(client):
    response = client.post("/api/command/hold", content=b"{not json", headers={"Content-Type": "application/json"})
    assert response.status_code == 400


def test_non_finite_numbers_are_rejected():
    with pytest.raises(CommandError):
        validate_command("safe_land", {"north": float("nan")})
    with pytest.raises(CommandError):
        validate_command("orbit", {"radius_m": float("inf")})
    assert validate_command("orbit", {"u": 1, "v": 0.5, "north": None}) == {"u": 1.0, "v": 0.5}
    assert validate_command("gps_kill", {"simulate": False}) == {"simulate": False}
    assert validate_command("hold", None) == {}


def test_simulation_commands_are_refused_on_a_live_vehicle(client, flying):
    from dataclasses import replace

    flying.orch.config = replace(flying.orch.config, sim_commands=False)
    for name in ("inject_hazard", "takeoff", "land_now", "clear_hazards"):
        body = client.post("/api/command/%s" % name, json={}).json()
        assert body["ok"] is False and "simulation" in body["message"], name
    assert client.get("/api/health").json()["sim"] is False


def test_summary_endpoint(client, flying):
    client.post("/api/command/orbit", json={})
    flying.run(3.0)
    card = client.get("/api/summary").json()
    for section in ("session", "state_transitions", "slz_landing", "gps_denied", "orbit", "battery", "ekf", "safety"):
        assert section in card
    assert card["state_transitions"]["sequence"] == ["TRANSIT"] and card["safety"]["setpoints_sent"] > 0


def test_events_endpoint_filters_by_time(client, flying):
    client.post("/api/command/hold", json={})
    flying.run(0.5)
    body = client.get("/api/events").json()
    kinds = [e["kind"] for e in body["events"]]
    assert "COMMAND" in kinds and "ARMED" in kinds and body["count"] == len(body["events"])
    last_t = body["events"][-1]["t"]
    assert client.get("/api/events", params={"after": last_t}).json()["events"] == []
    assert len(client.get("/api/events", params={"limit": 1}).json()["events"]) == 1


# Video -------------------------------------------------------------------


def test_latest_frame_is_a_jpeg(client, flying):
    response = client.get("/api/frame.jpg")
    assert response.status_code == 200 and response.headers["content-type"] == "image/jpeg"
    assert int(response.headers["x-frame-seq"]) == flying.orch.last_frame.seq
    image = cv2.imdecode(np.frombuffer(response.content, np.uint8), cv2.IMREAD_UNCHANGED)
    assert image.shape == (400, 640)


def test_mjpeg_stream_delivers_decodable_frames(client):
    with client.stream("GET", "/video.mjpg", params={"frames": 2, "fps": 30}) as response:
        assert response.status_code == 200
        assert response.headers["content-type"] == "multipart/x-mixed-replace; boundary=%s" % BOUNDARY
        body = b"".join(response.iter_bytes())
    parts = [part for part in body.split(b"--" + BOUNDARY.encode("ascii")) if part.strip()]
    assert len(parts) == 2
    for part in parts:
        head, _, payload = part.partition(b"\r\n\r\n")
        headers = dict(line.split(b": ", 1) for line in head.strip().split(b"\r\n"))
        assert headers[b"Content-Type"] == b"image/jpeg"
        length = int(headers[b"Content-Length"])
        jpeg = payload[:length]
        assert jpeg[:2] == b"\xff\xd8" and jpeg[-2:] == b"\xff\xd9"
        assert cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_UNCHANGED).shape == (400, 640)


# WebSocket ---------------------------------------------------------------


def test_websocket_pushes_state_and_acknowledges_commands(client, flying):
    with client.websocket_connect("/ws") as socket:
        first = wait_for(socket, "state")
        assert first["data"]["tick"] == flying.orch.tick_count
        assert first["data"]["autonomy"]["state"] == "IDLE"
        socket.send_text(json.dumps({"id": 7, "cmd": "safe_land", "params": {"north": 14.0, "east": -8.0}}))
        ack = wait_for(socket, "ack")
        assert ack["id"] == 7 and ack["cmd"] == "safe_land" and ack["result"]["ok"] is True
        flying.run(1.0)
        update = wait_for(socket, "state")
        assert update["data"]["tick"] > first["data"]["tick"]
        assert update["data"]["autonomy"]["state"] == "APPROACH"
        assert any(e["kind"] == "COMMAND" for e in update["data"]["events"])


def test_websocket_rejects_bad_messages_without_closing(client, flying):
    with client.websocket_connect("/ws") as socket:
        wait_for(socket, "state")
        socket.send_text("{not json")
        assert wait_for(socket, "ack")["result"]["ok"] is False
        socket.send_text(json.dumps({"id": 1, "cmd": "self_destruct"}))
        bad = wait_for(socket, "ack")
        assert bad["id"] == 1 and bad["result"]["ok"] is False and "unknown" in bad["result"]["message"]
        socket.send_text(json.dumps({"id": 2, "cmd": "orbit", "params": {"u": "left"}}))
        assert wait_for(socket, "ack")["result"]["ok"] is False
        socket.send_text(json.dumps({"id": 3, "type": "ping"}))
        assert wait_for(socket, "pong")["id"] == 3
        socket.send_text(json.dumps({"id": 4, "cmd": "hold"}))
        assert wait_for(socket, "ack")["result"]["ok"] is True
    assert flying.orch.autonomy_state == "HOLD"


def test_two_websocket_clients_see_the_same_state(client, flying):
    with client.websocket_connect("/ws") as first, client.websocket_connect("/ws") as second:
        a = wait_for(first, "state")
        b = wait_for(second, "state")
        assert a["data"]["tick"] == b["data"]["tick"]


def test_static_directory_layout():
    names = {p.relative_to(STATIC_DIR).as_posix() for p in STATIC_DIR.rglob("*") if p.is_file()}
    assert {"index.html", "app.css", "app.js", "manifest.webmanifest", "sw.js"} <= names
    assert {"icons/icon-180.png", "icons/icon-192.png", "icons/icon-512.png", "icons/icon-512-maskable.png"} <= names
    assert isinstance(STATIC_DIR, Path)
