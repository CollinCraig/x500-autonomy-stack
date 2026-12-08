"""Ground station options of the command line: battery profile, map tiles and logs."""

from dataclasses import replace
from pathlib import Path

import pytest

from x500_companion.battery_profiles import ALIASES, PROFILE_LIION, PROFILE_LIPO, PROFILES, profile_for_safety
from x500_companion.cli import build_parser, build_stack, console_options, main, stack_config
from x500_companion.config import SafetyConfig
from x500_companion.console.options import ConsoleOptions


def parse(*argv):
    return build_parser().parse_args(list(argv))


def test_ground_station_defaults():
    args = parse("--demo-sim")
    assert args.battery == "lipo"
    assert args.tile_cache is None and args.tile_upstream is None
    assert args.sessions_root is None and args.logs_dir == [] and args.binlog is None
    assert args.demo_log is False
    assert console_options(args) == ConsoleOptions()
    # Nothing is fetched from a tile server unless the operator configures one.
    assert console_options(args).tile_upstream is None


@pytest.mark.parametrize(
    "choice,profile,low_v,critical_v",
    [
        ("lipo", PROFILE_LIPO, 14.4, 14.0),
        ("battery_zeee_lipo", PROFILE_LIPO, 14.4, 14.0),
        ("liion", PROFILE_LIION, 13.2, 12.4),
        ("battery_auline_liion", PROFILE_LIION, 13.2, 12.4),
    ],
)
def test_battery_option_sets_the_thresholds_and_the_profile(choice, profile, low_v, critical_v):
    for source in (("--demo-sim",), ("--connect", "udpin:0.0.0.0:14551"), ("--connect", "tcp:127.0.0.1:5760", "--sitl")):
        config = stack_config(parse(*source, "--battery", choice))
        assert config.safety.batt_low_v == low_v and config.safety.batt_critical_v == critical_v
        assert profile_for_safety(config.safety).name == profile
        assert config.safety == PROFILES[profile].safety_config()
    # Only the battery thresholds differ between the two packs.
    default = SafetyConfig()
    assert replace(config.safety, batt_low_v=default.batt_low_v, batt_critical_v=default.batt_critical_v) == default


def test_battery_choices_are_the_aliases_and_the_profile_names(capsys):
    action = next(a for a in build_parser()._actions if a.dest == "battery")
    assert set(action.choices) == set(ALIASES) | set(PROFILES) == {"lipo", "liion", PROFILE_LIPO, PROFILE_LIION}
    for bad in ("nimh", "LIPO", "battery_unknown", ""):
        with pytest.raises(SystemExit):
            parse("--demo-sim", "--battery", bad)
    assert "invalid choice" in capsys.readouterr().err


@pytest.mark.parametrize("choice,profile", [("lipo", PROFILE_LIPO), ("liion", PROFILE_LIION), (PROFILE_LIION, PROFILE_LIION)])
def test_battery_option_reaches_the_running_stack(tmp_path, choice, profile):
    orch, cleanup, _ = build_stack(parse("--demo-sim", "--battery", choice, "--session-dir", str(tmp_path / "s")))
    try:
        assert orch.battery_profile.name == profile
        assert orch.safety.config.batt_low_v == PROFILES[profile].low_v
        orch.tick()
        snap = orch.snapshot()
        assert snap["battery_profile"]["name"] == profile
        assert snap["safety"]["batt_low_v"] == PROFILES[profile].low_v
        assert snap["safety"]["batt_critical_v"] == PROFILES[profile].critical_v
    finally:
        orch.recorder.close()
        cleanup()


def test_tile_options(tmp_path):
    args = parse("--demo-sim", "--tile-cache", str(tmp_path / "tiles"), "--tile-upstream", "http://127.0.0.1:8081/{z}/{x}/{y}.png")
    options = console_options(args)
    assert options.tile_cache_dir == tmp_path / "tiles" and isinstance(options.tile_cache_dir, Path)
    assert options.resolved_tile_cache_dir() == tmp_path / "tiles"
    assert options.tile_upstream == "http://127.0.0.1:8081/{z}/{x}/{y}.png"
    assert options.resolved_tile_upstream() == options.tile_upstream
    # An empty value is the same as no value.
    empty = console_options(parse("--demo-sim", "--tile-cache", "", "--tile-upstream", ""))
    assert empty.tile_cache_dir is None and empty.tile_upstream is None


def test_tile_options_fall_back_to_the_environment(tmp_path, monkeypatch):
    monkeypatch.delenv("X500_TILE_UPSTREAM", raising=False)
    monkeypatch.setenv("X500_TILE_CACHE", str(tmp_path / "env-tiles"))
    options = console_options(parse("--demo-sim"))
    assert options.resolved_tile_cache_dir() == tmp_path / "env-tiles"
    assert options.resolved_tile_upstream() is None
    monkeypatch.setenv("X500_TILE_UPSTREAM", "http://127.0.0.1:8081/{z}/{x}/{y}.png")
    assert options.resolved_tile_upstream() == "http://127.0.0.1:8081/{z}/{x}/{y}.png"
    # The command line wins over the environment.
    explicit = console_options(parse("--demo-sim", "--tile-cache", str(tmp_path / "cli-tiles"), "--tile-upstream", "http://127.0.0.1:9/{z}/{x}/{y}"))
    assert explicit.resolved_tile_cache_dir() == tmp_path / "cli-tiles"
    assert explicit.resolved_tile_upstream() == "http://127.0.0.1:9/{z}/{x}/{y}"
    # Without either, the cache is in the user cache folder, never in the repository.
    monkeypatch.delenv("X500_TILE_CACHE")
    monkeypatch.setenv("XDG_CACHE_HOME", str(tmp_path / "cache"))
    assert console_options(parse("--demo-sim")).resolved_tile_cache_dir() == tmp_path / "cache" / "x500-console" / "tiles"


def test_log_options(tmp_path, monkeypatch):
    monkeypatch.delenv("X500_LOGS_DIR", raising=False)
    args = parse(
        "--demo-sim",
        "--sessions-root", str(tmp_path / "sessions"),
        "--logs-dir", str(tmp_path / "sd-card"),
        "--logs-dir", str(tmp_path / "archive"),
        "--binlog", "/opt/binlog-rs/binlog",
    )
    assert args.logs_dir == [str(tmp_path / "sd-card"), str(tmp_path / "archive")]
    options = console_options(args)
    assert options.sessions_root == tmp_path / "sessions"
    assert options.logs_dirs == (tmp_path / "sd-card", tmp_path / "archive")
    assert options.binlog_path == "/opt/binlog-rs/binlog"
    assert options.resolved_sessions_root(tmp_path / "elsewhere" / "run") == tmp_path / "sessions"
    assert options.resolved_logs_dirs() == (tmp_path / "sd-card", tmp_path / "archive", tmp_path / "sessions" / "logs")
    # One --logs-dir, and a folder from the environment after the ones on the command line.
    monkeypatch.setenv("X500_LOGS_DIR", str(tmp_path / "env-logs"))
    single = console_options(parse("--demo-sim", "--logs-dir", str(tmp_path / "sd-card")))
    assert single.logs_dirs == (tmp_path / "sd-card",)
    assert single.resolved_logs_dirs(tmp_path / "sessions" / "run") == (
        tmp_path / "sd-card",
        tmp_path / "env-logs",
        tmp_path / "sessions" / "logs",
    )


def test_sessions_root_defaults_to_the_folder_of_the_session(tmp_path):
    options = console_options(parse("--demo-sim", "--session-dir", str(tmp_path / "sessions" / "run-1")))
    assert options.sessions_root is None and options.binlog_path is None and options.logs_dirs == ()
    assert options.resolved_sessions_root(tmp_path / "sessions" / "run-1") == tmp_path / "sessions"
    assert options.resolved_sessions_root() == Path("sessions")


def test_demo_log_flag():
    assert parse("--demo-sim", "--demo-log").demo_log is True
    assert parse("--connect", "udpin:0.0.0.0:14551", "--demo-log").demo_log is True
    assert parse("--connect", "udpin:0.0.0.0:14551").demo_log is False


def test_help_lists_the_ground_station_options(capsys):
    with pytest.raises(SystemExit) as info:
        parse("--help")
    assert info.value.code == 0
    text = capsys.readouterr().out
    for flag in ("--battery", "--tile-cache", "--tile-upstream", "--sessions-root", "--logs-dir", "--binlog", "--demo-log"):
        assert flag in text, flag
    assert text.isascii()


def test_main_hands_the_options_to_the_console(tmp_path, monkeypatch, capsys):
    import uvicorn

    served = {}

    def fake_run(app, **kwargs):
        served["app"] = app
        served["kwargs"] = kwargs

    monkeypatch.setattr(uvicorn, "run", fake_run)
    monkeypatch.delenv("X500_LOGS_DIR", raising=False)
    sessions = tmp_path / "sessions"
    code = main(
        [
            "--demo-sim",
            "--no-auto-takeoff",
            "--host", "127.0.0.1",
            "--port", "8123",
            "--battery", "liion",
            "--session-dir", str(sessions / "run"),
            "--sessions-root", str(sessions),
            "--logs-dir", str(tmp_path / "bin"),
            "--tile-cache", str(tmp_path / "tiles"),
            "--demo-log",
        ]
    )
    out = capsys.readouterr().out
    assert code == 0 and served["kwargs"]["host"] == "127.0.0.1" and served["kwargs"]["port"] == 8123
    app = served["app"]
    options = app.state.options
    assert options.tile_cache_dir == tmp_path / "tiles" and options.sessions_root == sessions
    assert options.logs_dirs == (tmp_path / "bin",) and options.tile_upstream is None
    orch = app.state.orchestrator
    assert orch.battery_profile.name == PROFILE_LIION and orch.session_dir == sessions / "run"
    assert not orch.loop_running, "the loop is stopped when the server returns"
    # --demo-log wrote one synthetic session below the sessions root, nothing elsewhere.
    line = next(row for row in out.splitlines() if row.startswith("demo flight log: "))
    demo = Path(line.split(": ", 1)[1])
    assert demo.parent == sessions and demo.is_dir() and any(demo.iterdir())
    assert sorted(p.name for p in sessions.iterdir()) == sorted([demo.name, "run"])
    assert not (tmp_path / "tiles").exists(), "the tile cache folder is only created when a tile is stored"
    assert "field console on http://127.0.0.1:8123" in out


def test_main_without_demo_log_writes_no_demo_session(tmp_path, monkeypatch, capsys):
    import uvicorn

    monkeypatch.setattr(uvicorn, "run", lambda app, **kwargs: None)
    sessions = tmp_path / "sessions"
    assert main(["--demo-sim", "--no-auto-takeoff", "--session-dir", str(sessions / "run"),
                 "--tile-cache", str(tmp_path / "tiles")]) == 0
    assert "demo flight log" not in capsys.readouterr().out
    assert [p.name for p in sessions.iterdir()] == ["run"]
