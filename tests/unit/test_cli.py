import os
import subprocess
import sys
import time

import pytest

from x500_companion import __version__
from x500_companion.cli import build_parser, build_stack, main, select_camera, stack_config
from x500_companion.config import SafetyConfig, StackConfig
from x500_companion.mavlink_client import MavlinkClient
from x500_companion.perception.camera import NullCamera, SyntheticOV9281Camera
from x500_companion.sim.loopback import LoopbackConnection
from x500_companion.sim.world import GroundWorld


def parse(*argv):
    return build_parser().parse_args(list(argv))


def test_a_source_is_required_and_exclusive(capsys):
    with pytest.raises(SystemExit):
        parse()
    with pytest.raises(SystemExit):
        parse("--demo-sim", "--connect", "udpin:0.0.0.0:14551")
    capsys.readouterr()


def test_defaults():
    args = parse("--demo-sim")
    # The console binds loopback unless the operator opens it to the network (X5-1).
    assert args.port == 8080 and args.host == "127.0.0.1"
    assert args.camera == "auto" and args.detector == "auto" and args.battery == "lipo"
    assert args.connect is None and not args.sitl


def test_connect_arguments():
    args = parse("--connect", "serial:/dev/ttyAMA0:921600", "--port", "9000", "--detector", "hailo", "--hef", "m.hef")
    assert args.connect == "serial:/dev/ttyAMA0:921600" and args.port == 9000
    assert args.detector == "hailo" and args.hef == "m.hef" and not args.demo_sim


def test_stack_config_for_each_source():
    demo = stack_config(parse("--demo-sim"))
    assert demo.sim_commands and not demo.range_profile_overlay
    sitl = stack_config(parse("--connect", "tcp:127.0.0.1:5760", "--sitl"))
    assert sitl.sim_commands and sitl.range_profile_overlay
    live = stack_config(parse("--connect", "udpin:0.0.0.0:14551"))
    assert not live.sim_commands and not live.range_profile_overlay
    assert live.safety == SafetyConfig()


def test_liion_thresholds():
    config = stack_config(parse("--connect", "udpin:0.0.0.0:14551", "--battery", "liion"))
    assert config.safety.batt_low_v == 13.2 and config.safety.batt_critical_v == 12.4


def test_invalid_flag_combinations_exit(capsys):
    with pytest.raises(SystemExit):
        main(["--demo-sim", "--tls-cert", "cert.pem"])
    with pytest.raises(SystemExit):
        main(["--demo-sim", "--sitl"])
    capsys.readouterr()


def test_bad_link_string_exits_cleanly(tmp_path):
    args = parse("--connect", "bogus:link", "--session-dir", str(tmp_path), "--connect-timeout", "0.1")
    with pytest.raises(SystemExit) as info:
        build_stack(args)
    assert "MAVLink link error" in str(info.value)


def test_camera_selection():
    config = StackConfig()
    client = MavlinkClient(connection=LoopbackConnection())
    camera, note = select_camera("none", False, client, None, config)
    assert isinstance(camera, NullCamera) and camera.read() is None and "disabled" in note
    # Off the Pi there is no picamera2: auto degrades, an explicit request fails.
    camera, note = select_camera("auto", False, client, None, config)
    assert isinstance(camera, NullCamera) and note.startswith("no camera")
    with pytest.raises(SystemExit):
        select_camera("picamera", False, client, None, config)
    camera, note = select_camera("auto", True, client, GroundWorld(), config)
    assert isinstance(camera, SyntheticOV9281Camera) and "SITL" in note
    with pytest.raises(SystemExit):
        select_camera("synthetic", False, client, None, config)
    assert camera.intrinsics.width == 640


def test_demo_stack_is_built_with_the_bench_vehicle(tmp_path):
    orch, cleanup, note = build_stack(parse("--demo-sim", "--session-dir", str(tmp_path / "s")))
    try:
        assert orch.config.sim_commands and orch.world is not None
        assert "bench vehicle" in note and orch.session_dir == tmp_path / "s"
        # The realtime bench vehicle runs on its own thread: its first
        # heartbeat can land a moment after the first tick.
        deadline = time.monotonic() + 5.0
        orch.tick()
        while not orch.state.connected and time.monotonic() < deadline:
            time.sleep(0.02)
            orch.tick()
        assert orch.state.connected
    finally:
        orch.recorder.close()
        cleanup()


def test_module_entry_point_reports_the_version(repo_root):
    env = dict(os.environ)
    env["PYTHONPATH"] = str(repo_root / "src") + os.pathsep + env.get("PYTHONPATH", "")
    result = subprocess.run(
        [sys.executable, "-m", "x500_companion", "--version"], capture_output=True, text=True, timeout=60, env=env
    )
    assert result.returncode == 0 and __version__ in result.stdout


def test_console_script_is_registered(repo_root):
    text = (repo_root / "pyproject.toml").read_text(encoding="ascii")
    assert 'x500-console = "x500_companion.cli:main"' in text
    assert 'version = "%s"' % __version__ in text
