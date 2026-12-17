"""Command line entry point: x500-console / python -m x500_companion.

    x500-console --demo-sim
        Bench preview. Runs the whole stack against the built-in kinematic
        vehicle and a synthetic OV9281 scene. No autopilot needed.

    x500-console --connect udpin:0.0.0.0:14551
        Flight configuration on the Raspberry Pi 5 behind mavlink-router.

    x500-console --connect tcp:127.0.0.1:5760 --sitl
        ArduCopter SITL. Renders the synthetic camera from the simulator
        ground truth and enables the simulation-only commands.

Ground station options: --battery picks the battery profile, --tile-cache and
--tile-upstream configure the offline map, --sessions-root, --logs-dir and
--binlog configure the LOGS tab, and --demo-log writes a synthetic flight
session so the LOGS tab has something to show on the bench.

Access: the console binds 127.0.0.1 unless --host says otherwise, and every
route needs the console token (--token, --token-file or X500_CONSOLE_TOKEN;
without one a random token is generated). The start-up line prints the
console URL with the token; opening it once signs the browser in.
"""

from __future__ import annotations

import argparse
import os
import sys
import time
from pathlib import Path
from typing import Any, Callable, Sequence

from . import __version__
from .battery_profiles import ALIASES, PROFILES, get_profile
from .config import StackConfig
from .console.options import ConsoleOptions
from .guard_policy import GuardPolicyError, load_policy
from .console.security import TOKEN_ENV, TOKEN_FILE_ENV, TokenError, check_token, generate_token, load_or_create_token_file
from .mavlink_client import LinkError, MavlinkClient
from .orchestrator import Orchestrator
from .perception.camera import (
    CameraSource,
    CameraUnavailable,
    NullCamera,
    PiCameraOV9281Source,
    SyntheticOV9281Camera,
    telemetry_pose_provider,
)
from .perception.hailo_adapter import build_detector


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="x500-console",
        description="X500 V2 onboard autonomy stack and iPad field console.",
    )
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--demo-sim", action="store_true", help="run against the built-in bench vehicle")
    source.add_argument("--connect", metavar="URI", help="MAVLink link, e.g. udpin:0.0.0.0:14551 or serial:/dev/ttyAMA0:921600")
    parser.add_argument("--sitl", action="store_true", help="the link is ArduCopter SITL: synthetic camera and simulation commands")
    parser.add_argument(
        "--host",
        default="127.0.0.1",
        help="console bind address (default 127.0.0.1; use 0.0.0.0 on the field network, the token is always required)",
    )
    parser.add_argument("--port", type=int, default=8080, help="console port (default 8080)")
    parser.add_argument("--camera", choices=("auto", "picamera", "synthetic", "none"), default="auto")
    parser.add_argument("--detector", choices=("auto", "opencv", "hailo"), default="auto")
    parser.add_argument("--hef", metavar="PATH", help="Hailo HEF model for the hazard detector")
    parser.add_argument("--hef-format", choices=("nms", "mask"), default="nms", help="HEF output layout")
    parser.add_argument(
        "--battery",
        choices=tuple(sorted(ALIASES)) + tuple(sorted(PROFILES)),
        default="lipo",
        help="4S battery profile for the voltage thresholds and the mission time estimates",
    )
    parser.add_argument("--session-dir", metavar="DIR", help="where to write events, summaries and orbit frames")
    parser.add_argument("--sessions-root", metavar="DIR", help="folder of recorded sessions shown in the LOGS tab (default: next to the session)")
    parser.add_argument("--logs-dir", metavar="DIR", action="append", default=[], help="folder with DataFlash .bin logs for the LOGS tab (repeatable)")
    parser.add_argument("--binlog", metavar="PATH", help="binlog-rs command line tool for DataFlash logs (default: X500_BINLOG_RS, then PATH)")
    parser.add_argument("--demo-log", action="store_true", help="write a synthetic flight session into the sessions folder at startup")
    parser.add_argument("--tile-cache", metavar="DIR", help="offline map tile cache (default: X500_TILE_CACHE, then the user cache folder)")
    parser.add_argument("--tile-upstream", metavar="TEMPLATE", help="tile URL template with {z}/{x}/{y} for prefetching; without it no tile is ever fetched")
    parser.add_argument(
        "--mavguard-config",
        metavar="TOML",
        help="the link runs behind mavguard-rs with this configuration (e.g. config/x500_v2.toml): commands its policy "
        "refuses (ARM, START MISSION, GUIDED/AUTO, mission writes, parameter writes) are refused up front with its reason code",
    )
    parser.add_argument("--connect-timeout", type=float, default=30.0, help="seconds to wait for the autopilot heartbeat")
    parser.add_argument("--no-auto-takeoff", action="store_true", help="demo only: leave the bench vehicle on the ground")
    parser.add_argument(
        "--token",
        metavar="TOKEN",
        help="console access token, at least 16 characters (default: X500_CONSOLE_TOKEN, then --token-file, then a random token)",
    )
    parser.add_argument(
        "--token-file",
        metavar="PATH",
        help="read the console token from this file, creating it with a random token (mode 0600) if it does not exist "
        "(default: X500_CONSOLE_TOKEN_FILE)",
    )
    parser.add_argument(
        "--allowed-host",
        metavar="NAME",
        action="append",
        default=[],
        help="extra host name the console answers to (repeatable). IP addresses, localhost and this machine's names are always allowed",
    )
    parser.add_argument("--tls-cert", metavar="PEM", help="serve HTTPS with this certificate (enables the service worker on an iPad)")
    parser.add_argument("--tls-key", metavar="PEM", help="private key for --tls-cert")
    parser.add_argument(
        "--forwarded-allow-ips",
        metavar="ADDRS",
        help="comma-separated reverse proxy addresses whose X-Forwarded-Proto and X-Forwarded-For are trusted "
        "(default: none, the console uses the scheme and client address it sees itself)",
    )
    parser.add_argument("--log-level", default="warning", choices=("critical", "error", "warning", "info", "debug"))
    parser.add_argument("--version", action="version", version="x500-autonomy-stack %s" % __version__)
    return parser


def uvicorn_options(args: argparse.Namespace) -> dict[str, Any]:
    """Keyword arguments for uvicorn.run.

    Forwarded headers are off unless --forwarded-allow-ips names the proxies
    to trust. Uvicorn would otherwise take the request scheme from
    X-Forwarded-Proto for local clients, and the console's Origin check
    compares the page scheme with the request scheme.
    """
    options: dict[str, Any] = {
        "host": args.host,
        "port": args.port,
        "log_level": args.log_level,
        "ssl_certfile": args.tls_cert,
        "ssl_keyfile": args.tls_key,
        "proxy_headers": False,
    }
    if args.forwarded_allow_ips:
        options["proxy_headers"] = True
        options["forwarded_allow_ips"] = args.forwarded_allow_ips
    return options


def default_session_dir() -> Path:
    return Path("sessions") / time.strftime("%Y%m%d-%H%M%S", time.gmtime())


def stack_config(args: argparse.Namespace) -> StackConfig:
    safety = get_profile(args.battery).safety_config()
    simulated = bool(args.demo_sim or args.sitl)
    guard = None
    if getattr(args, "mavguard_config", None):
        try:
            guard = load_policy(args.mavguard_config)
        except GuardPolicyError as exc:
            raise SystemExit("mavguard config error: %s" % exc) from exc
    return StackConfig(
        safety=safety,
        sim_commands=simulated,
        guard=guard,
        # In SITL the autopilot's simulated rangefinder cannot see obstacles
        # that only exist in the companion-side scene.
        range_profile_overlay=bool(args.sitl and not args.demo_sim),
    )


def resolve_token(args: argparse.Namespace) -> str:
    """Console token: --token, X500_CONSOLE_TOKEN, --token-file / X500_CONSOLE_TOKEN_FILE, else a new random token."""
    explicit = getattr(args, "token", None) or os.environ.get(TOKEN_ENV)
    if explicit:
        return check_token(explicit)
    token_file = getattr(args, "token_file", None) or os.environ.get(TOKEN_FILE_ENV)
    if token_file:
        return load_or_create_token_file(token_file)
    return generate_token()


def console_options(args: argparse.Namespace, token: str | None = None) -> ConsoleOptions:
    return ConsoleOptions(
        tile_cache_dir=Path(args.tile_cache) if args.tile_cache else None,
        tile_upstream=args.tile_upstream or None,
        sessions_root=Path(args.sessions_root) if args.sessions_root else None,
        logs_dirs=tuple(Path(folder) for folder in args.logs_dir),
        binlog_path=args.binlog or None,
        token=token,
        allowed_hosts=tuple(getattr(args, "allowed_host", None) or ()),
    )


def select_camera(choice: str, sitl: bool, client: MavlinkClient, world: object | None, config: StackConfig) -> tuple[CameraSource, str]:
    """Pick the camera source for a live link. Returns (camera, note)."""
    if choice == "none":
        return NullCamera(config.camera), "camera disabled"
    if choice == "synthetic" or (choice == "auto" and sitl):
        if world is None:
            raise SystemExit("the synthetic camera needs --sitl (it renders from simulator ground truth)")
        provider = telemetry_pose_provider(lambda: client.state)
        return SyntheticOV9281Camera(world, provider, config.camera), "synthetic OV9281 (SITL ground truth)"
    try:
        return PiCameraOV9281Source(config.camera), "OV9281 via picamera2"
    except CameraUnavailable as exc:
        if choice == "picamera":
            raise SystemExit("camera error: %s" % exc) from exc
        return NullCamera(config.camera), "no camera (%s)" % exc


def build_stack(args: argparse.Namespace) -> tuple[Orchestrator, Callable[[], None], str]:
    """Create the orchestrator for the chosen source. Returns (orch, cleanup, note)."""
    config = stack_config(args)
    session_dir = Path(args.session_dir) if args.session_dir else default_session_dir()
    detector, detector_note = build_detector(args.detector, args.hef, args.hef_format)

    if args.demo_sim:
        from .sim.session import SimStack

        stack = SimStack(config=config, session_dir=session_dir, realtime=True)
        stack.orch.detector = detector
        stack.orch.detector_note = detector_note
        return stack.orch, lambda: None, "bench vehicle (kinematic model), %s" % detector_note

    client = MavlinkClient(args.connect)
    try:
        client.connect(timeout_s=args.connect_timeout)
    except (LinkError, ValueError, OSError) as exc:
        raise SystemExit("MAVLink link error: %s" % exc) from exc
    world = None
    if args.sitl:
        from .sim.world import GroundWorld

        world = GroundWorld()
    camera, camera_note = select_camera(args.camera, args.sitl, client, world, config)
    orch = Orchestrator(
        client,
        camera,
        config=config,
        world=world,
        detector=detector,
        detector_note=detector_note,
        session_dir=session_dir,
    )

    def cleanup() -> None:
        camera.close()
        client.close()

    return orch, cleanup, "%s, %s, %s" % (args.connect, camera_note, detector_note)


def main(argv: Sequence[str] | None = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    if bool(args.tls_cert) != bool(args.tls_key):
        parser.error("--tls-cert and --tls-key must be given together")
    if args.sitl and args.demo_sim:
        parser.error("--sitl applies to --connect, not to --demo-sim")

    try:
        token = resolve_token(args)
    except TokenError as exc:
        parser.error(str(exc))

    import uvicorn

    from .console.server import create_app

    orch, cleanup, note = build_stack(args)
    options = console_options(args, token)
    if args.demo_log:
        from .flightlog import write_demo_session

        demo = write_demo_session(options.resolved_sessions_root(orch.session_dir))
        print("demo flight log: %s" % demo)
    orch.start()
    if args.demo_sim and not args.no_auto_takeoff:
        orch.submit("takeoff")
    scheme = "https" if args.tls_cert else "http"
    shown_host = "localhost" if args.host in ("0.0.0.0", "::") else args.host
    print("x500-console %s: %s" % (__version__, note))
    print("field console on %s://%s:%d/?token=%s (session: %s)" % (scheme, shown_host, args.port, token, orch.session_dir))
    if args.host not in ("127.0.0.1", "localhost", "::1"):
        print("the console listens on %s: keep the token private, every client needs it" % args.host)
    sys.stdout.flush()
    try:
        uvicorn.run(create_app(orch, options=options), **uvicorn_options(args))
    finally:
        orch.stop()
        cleanup()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
