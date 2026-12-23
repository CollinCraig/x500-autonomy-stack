"""Field console server: REST commands, WebSocket telemetry and MJPEG video.

Everything the browser needs is served from this process. There are no CDN
links, web fonts or other external requests, so the console works on a field
network with no internet uplink.

    GET  /                      console page
    GET  /static/...            bundled CSS, JS and icons
    GET  /manifest.webmanifest  PWA manifest
    GET  /sw.js                 service worker (root scope)
    GET  /api/health            liveness and version
    GET  /api/state             latest telemetry and overlay snapshot
    GET  /api/summary           post-flight summary card
    GET  /api/events?after=T    event timeline
    GET  /api/commands          operator commands and their parameters
    POST /api/command/{name}    operator command, JSON body with parameters
    POST /api/command/goto      tap-to-GoTo (HTTP 400 when the target is refused)
    GET  /api/frame.jpg         latest camera frame
    GET  /video.mjpg            MJPEG camera stream
    WS   /ws                    snapshot push at 10 Hz, commands with acks

Mission planner:

    GET  /api/mission           mission known on the vehicle, validation, metrics
    POST /api/mission/validate  check a mission and compute its metrics
    POST /api/mission/upload    validate, upload and read back
    POST /api/mission/download  read the mission from the vehicle
    POST /api/mission/clear     clear the mission on the vehicle
    POST /api/mission/current   set the current mission item
    POST /api/mission/start     start the mission in AUTO
    POST /api/mission/survey    survey grid generator
    POST /api/mission/import    parse a QGC WPL 110 .waypoints file
    POST /api/mission/export    write a QGC WPL 110 .waypoints file

Parameters:

    GET  /api/params            inspector table (q, profile, diff_only, refresh)
    POST /api/params/refresh    read the whole table from the vehicle
    POST /api/params/set        guarded PARAM_SET with readback
    PUT  /api/params/{name}     same, with the name in the path
    GET  /api/battery/profiles  battery profiles and the active one

Offline map tiles (tile_routes.py) and flight logs (log_routes.py):

    GET  /api/tiles/{z}/{x}/{y}     cached tile, or a generated tactical tile
    POST /api/tiles/prefetch        fill the tile cache for a bounding box
    GET  /api/tiles/status          cache size
    GET  /api/logs                  recorded sessions and DataFlash logs
    GET  /api/logs/{log_id}         health report, track and time series
    POST /api/logs/demo             write a synthetic demo session

    GET  /api/openapi.json      OpenAPI 3.1 description of the routes above

Access control (security.py): every route except the static shell needs the
console token, the Host header must name this machine, a foreign Origin is
refused, and state-changing requests need "X-X500-CSRF: 1" and a JSON
content type. Opening /?token=<token> once sets an HttpOnly, SameSite=Strict
cookie, so the bundled console needs nothing else.

HTTP status codes: a refused operator command is a normal operational answer
(HTTP 200 with ok false). A request that fails validation (a GoTo target or a
mission outside the envelope, a malformed body, a blocked parameter) is an
HTTP 4xx with a structured body: ok, code, message and the details.
"""

from __future__ import annotations

import asyncio
import json
import math
import re
from pathlib import Path
from typing import Any, AsyncIterator

from fastapi import FastAPI, HTTPException, Request, WebSocket, WebSocketDisconnect
from fastapi.exceptions import RequestValidationError
from fastapi.responses import FileResponse, JSONResponse, Response, StreamingResponse
from fastapi.staticfiles import StaticFiles
from starlette.concurrency import run_in_threadpool

from .. import __version__
from ..battery_profiles import PROFILES
from ..linkops import LinkOpError
from ..mission import (
    SUPPORTED_COMMANDS,
    HomePoint,
    MissionItem,
    SurveyError,
    WplError,
    default_test_box,
    mission_from_wpl,
    mission_to_wpl,
    survey_grid,
    survey_mission,
)
from ..orchestrator import Orchestrator
from . import log_routes, tile_routes
from .models import (
    GotoRequest,
    MissionCurrentRequest,
    MissionExportRequest,
    MissionImportRequest,
    MissionItemModel,
    MissionRequest,
    MissionUploadRequest,
    ParamSetRequest,
    ParamValueRequest,
    SurveyRequest,
)
from .options import ConsoleOptions
from .schema import COMMAND_ERRORS, FRAME_ERRORS, complete_errors
from .security import ConsoleSecurity, ConsoleSecurityMiddleware

STATIC_DIR = Path(__file__).resolve().parent / "static"
BOUNDARY = "x500frame"

# Operator commands and the parameters each accepts.
COMMANDS: dict[str, frozenset[str]] = {
    "safe_land": frozenset({"north", "east"}),
    "gps_kill": frozenset({"simulate"}),
    "gps_restore": frozenset(),
    "orbit": frozenset({"u", "v", "north", "east", "radius_m", "speed_ms"}),
    "hold": frozenset(),
    "rtl": frozenset(),
    "engage": frozenset(),
    "inject_hazard": frozenset({"north", "east", "size_m", "height_m"}),
    "clear_hazards": frozenset(),
    "takeoff": frozenset({"alt_m"}),
    "land_now": frozenset(),
    "goto": frozenset({"lat", "lon", "alt_m", "speed_ms", "yaw_deg"}),
    "mission_start": frozenset(),
    "arm": frozenset(),
    "disarm": frozenset(),
    "guided_takeoff": frozenset({"alt_m"}),
    "set_mode": frozenset({"mode"}),
    "set_battery_profile": frozenset({"profile"}),
}
BOOL_PARAMS = frozenset({"simulate"})
STRING_PARAMS = frozenset({"mode", "profile"})
NO_CACHE = {"Cache-Control": "no-cache, no-store, must-revalidate"}
_NAME_RE = re.compile(r"[A-Za-z][A-Za-z0-9_]{0,31}")
# HTTP status for link operation failures that carry no status of their own.
_LINK_STATUS = {"BUSY": 409, "TIMEOUT": 504}

# Error answers of the mission and parameter routes, for the API description.
_BUSY = {409: {"description": "Another transfer is running"}}
_TIMEOUT = {504: {"description": "The vehicle did not answer in time"}}
_REFUSED = {502: {"description": "The vehicle refused the request"}}
_GUARDED = {403: {"description": "The mavguard-rs policy does not allow mission writes"}}


class CommandError(ValueError):
    """Raised for a malformed operator command."""


def validate_command(name: str, params: Any) -> dict[str, Any]:
    """Check a command name and its parameters. Returns the clean parameters."""
    allowed = COMMANDS.get(name)
    if allowed is None:
        raise CommandError("unknown command: %s" % name)
    if params is None:
        return {}
    if not isinstance(params, dict):
        raise CommandError("parameters must be a JSON object")
    clean: dict[str, Any] = {}
    for key, value in params.items():
        if key not in allowed:
            raise CommandError("%s does not accept parameter %r" % (name, key))
        if value is None:
            continue
        if key in BOOL_PARAMS:
            if not isinstance(value, bool):
                raise CommandError("%s must be true or false" % key)
            clean[key] = value
            continue
        if key in STRING_PARAMS:
            if not isinstance(value, str) or not _NAME_RE.fullmatch(value):
                raise CommandError("%s must be a short name" % key)
            clean[key] = value
            continue
        try:
            number = float(value) if isinstance(value, (int, float)) and not isinstance(value, bool) else math.nan
        except OverflowError:  # an integer beyond the float range
            number = math.inf
        if not math.isfinite(number):
            raise CommandError("%s must be a finite number" % key)
        clean[key] = number
    return clean


def _command_body() -> dict[str, Any]:
    """OpenAPI request body of POST /api/command/{name}. validate_command() checks the real one."""
    users: dict[str, list[str]] = {}
    for name in sorted(COMMANDS):
        if name != "goto":  # has a route of its own
            for key in COMMANDS[name]:
                users.setdefault(key, []).append(name)
    properties: dict[str, Any] = {}
    for key in sorted(users):
        schema: dict[str, Any] = {"type": ["number", "null"]}
        if key in BOOL_PARAMS:
            schema = {"type": ["boolean", "null"]}
        elif key in STRING_PARAMS:
            schema = {"type": ["string", "null"], "pattern": "^%s$" % _NAME_RE.pattern}
        properties[key] = {**schema, "description": "Accepted by: %s" % ", ".join(users[key])}
    return {
        "required": False,
        "description": "Command parameters. A command refuses the parameters of another one. null means not given",
        "content": {
            "application/json": {
                "schema": {
                    "title": "CommandParameters",
                    "type": ["object", "null"],
                    "properties": properties,
                    "additionalProperties": False,
                }
            }
        },
    }


def _mission_items(models: list[MissionItemModel]) -> list[MissionItem]:
    return [MissionItem.from_dict(model.model_dump()) for model in models]


def _finite_or_null(value: Any) -> Any:
    if isinstance(value, float):
        return value if math.isfinite(value) else None
    if isinstance(value, dict):
        return {key: _finite_or_null(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [_finite_or_null(item) for item in value]
    return value


def _dumps(content: Any) -> str:
    """Standard JSON. NaN and infinity, which a browser cannot parse, become null.

    One such number from the vehicle must not blank the whole console.
    """
    try:
        return json.dumps(content, allow_nan=False)
    except ValueError:
        return json.dumps(_finite_or_null(content), allow_nan=False)


class _SafeJSONResponse(JSONResponse):
    def render(self, content: Any) -> bytes:
        return _dumps(content).encode("ascii")


def _json(content: Any, status_code: int = 200) -> JSONResponse:
    return _SafeJSONResponse(content, status_code=status_code, headers=NO_CACHE)


def _rejection(code: str, message: str, status_code: int = 400, **extra: Any) -> JSONResponse:
    body = {"ok": False, "code": code, "message": message}
    body.update(extra)
    return _json(body, status_code)


def _link_error(exc: LinkOpError) -> JSONResponse:
    status = getattr(exc, "status", None) or _LINK_STATUS.get(exc.code, 502)
    return _json(exc.to_dict(), int(status))


def create_app(orch: Orchestrator, snapshot_hz: float = 10.0, options: ConsoleOptions | None = None) -> FastAPI:
    options = options or ConsoleOptions()
    # The OpenAPI document is served, the interactive viewers are not: they
    # load their scripts from a CDN and the console must work offline.
    app = FastAPI(
        title="X500 Field Console",
        version=__version__,
        description="Ground control station API of the X500 V2 companion computer.",
        docs_url=None,
        redoc_url=None,
        openapi_url="/api/openapi.json",
    )
    fastapi_document = app.openapi

    def openapi() -> dict[str, Any]:
        if app.openapi_schema is None:
            app.openapi_schema = complete_errors(fastapi_document())
        return app.openapi_schema

    app.openapi = openapi  # type: ignore[method-assign]
    app.state.orchestrator = orch
    app.state.options = options
    security = ConsoleSecurity.build(options.token, options.allowed_hosts)
    app.state.console_security = security
    app.state.console_token = security.token
    app.add_middleware(ConsoleSecurityMiddleware, security=security)
    app.mount("/static", StaticFiles(directory=str(STATIC_DIR)), name="static")

    @app.exception_handler(RequestValidationError)
    async def invalid_request(request: Request, exc: RequestValidationError) -> JSONResponse:
        errors = [
            {"field": ".".join(str(part) for part in error.get("loc", ())[1:]), "message": str(error.get("msg", ""))}
            for error in exc.errors()
        ]
        first = errors[0] if errors else {"field": "", "message": "invalid request"}
        message = "%s: %s" % (first["field"], first["message"]) if first["field"] else first["message"]
        return _rejection("INVALID_REQUEST", message, 400, errors=errors)

    def state_payload() -> dict[str, Any]:
        snap = orch.snapshot()
        return snap if snap else {"t": 0.0, "tick": 0, "starting": True}

    async def run_command(name: str, params: Any) -> dict[str, Any]:
        clean = validate_command(name, params)
        return await run_in_threadpool(orch.submit, name, **clean)

    # Pages and PWA files ------------------------------------------------

    @app.get("/", include_in_schema=False)
    async def index() -> FileResponse:
        return FileResponse(STATIC_DIR / "index.html", media_type="text/html", headers=NO_CACHE)

    @app.get("/manifest.webmanifest", include_in_schema=False)
    async def manifest() -> FileResponse:
        return FileResponse(STATIC_DIR / "manifest.webmanifest", media_type="application/manifest+json")

    @app.get("/sw.js", include_in_schema=False)
    async def service_worker() -> FileResponse:
        headers = dict(NO_CACHE)
        headers["Service-Worker-Allowed"] = "/"
        return FileResponse(STATIC_DIR / "sw.js", media_type="text/javascript", headers=headers)

    @app.get("/apple-touch-icon.png", include_in_schema=False)
    async def touch_icon() -> FileResponse:
        return FileResponse(STATIC_DIR / "icons" / "icon-180.png", media_type="image/png")

    # REST ---------------------------------------------------------------

    @app.get("/api/health", tags=["status"], summary="Liveness and version")
    async def health() -> dict[str, Any]:
        snap = orch.snapshot()
        guard = orch.config.guard
        return {
            "ok": True,
            "version": __version__,
            "tick": snap.get("tick", 0),
            "sim": orch.config.sim_commands,
            # The mavguard-rs policy declared with --mavguard-config, or null.
            "guard": guard.to_dict() if guard is not None else None,
        }

    @app.get("/api/state", tags=["status"], summary="Latest telemetry snapshot (same object as the WebSocket state)")
    async def state() -> JSONResponse:
        return _json(state_payload())

    @app.get("/api/summary", tags=["status"], summary="Post-flight summary card")
    async def summary() -> JSONResponse:
        return _json(await run_in_threadpool(orch.summary))

    @app.get("/api/events", tags=["status"], summary="Event timeline")
    async def events(after: float = -1.0, limit: int = 200) -> JSONResponse:
        limit = max(1, min(int(limit), 2000))
        items = [e for e in list(orch.recorder.events) if e["t"] > after]
        return _json({"events": items[-limit:], "count": len(items)})

    @app.get("/api/commands", tags=["commands"], summary="Operator commands and their parameters")
    async def commands() -> dict[str, Any]:
        return {"commands": {name: sorted(params) for name, params in COMMANDS.items()}}

    @app.post(
        "/api/command/goto",
        tags=["commands"],
        summary="Tap-to-GoTo: fly to a point in GUIDED",
        responses={400: {"description": "Target refused: outside the geofence or the altitude limits"}},
    )
    async def goto(body: GotoRequest) -> JSONResponse:
        params = {key: value for key, value in body.model_dump().items() if value is not None}
        result = await run_in_threadpool(orch.submit, "goto", **params)
        # A target outside the envelope is a rejected request. A refusal for an
        # operational reason (pilot has control, not GUIDED) stays HTTP 200.
        return _json(result, 400 if result.get("rejected") else 200)

    @app.post(
        "/api/command/{name}",
        tags=["commands"],
        summary="Operator command",
        responses=COMMAND_ERRORS,
        openapi_extra={"requestBody": _command_body()},
    )
    async def command(name: str, request: Request) -> JSONResponse:
        body = await request.body()
        params: Any = None
        if body.strip():
            try:
                params = json.loads(body)
            except (ValueError, RecursionError):
                raise HTTPException(status_code=400, detail="body must be JSON") from None
        if name not in COMMANDS:
            raise HTTPException(status_code=404, detail="unknown command: %s" % name)
        try:
            result = await run_command(name, params)
        except CommandError as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from None
        # A refused command is a normal operational answer, not an HTTP error.
        return _json(result)

    # Mission planner ----------------------------------------------------

    def planned(items: list[MissionItem], **extra: Any) -> dict[str, Any]:
        """Items with their validation and metrics, as the planner shows them."""
        items = orch.mission_at_home(items)
        report = orch.mission_validate(items)
        body = {"ok": True, "items": [item.to_dict(seq) for seq, item in enumerate(items, start=1)]}
        body.update(report)
        body.update(extra)
        return body

    @app.get("/api/mission", tags=["mission"], summary="Mission known on the vehicle")
    async def mission_status() -> JSONResponse:
        status = await run_in_threadpool(orch.mission_status)
        status["commands"] = list(SUPPORTED_COMMANDS)
        return _json(status)

    @app.post("/api/mission/validate", tags=["mission"], summary="Validate a mission and compute its metrics")
    async def mission_validate(body: MissionRequest) -> JSONResponse:
        return _json(await run_in_threadpool(planned, _mission_items(body.items)))

    @app.post(
        "/api/mission/upload",
        tags=["mission"],
        summary="Validate, upload and read back a mission",
        responses={
            400: {"description": "Mission refused by the validator, nothing was sent"},
            **_GUARDED,
            409: {"description": "Another transfer or an AUTO mission is running"},
            502: {"description": "The vehicle refused the mission"},
            504: {"description": "The transfer timed out"},
        },
    )
    async def mission_upload(body: MissionUploadRequest) -> JSONResponse:
        items = _mission_items(body.items)
        try:
            result = await run_in_threadpool(orch.mission_upload, items, body.verify)
        except LinkOpError as exc:
            return _link_error(exc)
        if result["ok"]:
            return _json(result)
        if result.get("blocked_by"):
            return _json(result, 403)
        status = {"VALIDATION": 400, "HOME_UNKNOWN": 400, "BUSY": 409}.get(result["code"], 502)
        return _json(result, status)

    @app.post(
        "/api/mission/download",
        tags=["mission"],
        summary="Read the mission from the vehicle",
        responses={**_BUSY, **_REFUSED, **_TIMEOUT},
    )
    async def mission_download() -> JSONResponse:
        try:
            return _json(await run_in_threadpool(orch.mission_download))
        except LinkOpError as exc:
            return _link_error(exc)

    @app.post(
        "/api/mission/clear",
        tags=["mission"],
        summary="Clear the mission on the vehicle",
        responses={
            **_GUARDED,
            409: {"description": "Another transfer or an AUTO mission is running"},
            **_REFUSED,
            **_TIMEOUT,
        },
    )
    async def mission_clear() -> JSONResponse:
        try:
            result = await run_in_threadpool(orch.mission_clear)
        except LinkOpError as exc:
            return _link_error(exc)
        if result.get("blocked_by"):
            return _json(result, 403)
        return _json(result, 200 if result["ok"] else 409)

    @app.post(
        "/api/mission/current",
        tags=["mission"],
        summary="Set the current mission item",
        responses={
            400: {"description": "The mission has no such item"},
            **_GUARDED,
            **_BUSY,
            **_REFUSED,
            **_TIMEOUT,
        },
    )
    async def mission_current(body: MissionCurrentRequest) -> JSONResponse:
        try:
            result = await run_in_threadpool(orch.mission_set_current, body.seq)
        except LinkOpError as exc:
            return _link_error(exc)
        if result.get("blocked_by"):
            return _json(result, 403)
        return _json(result, 200 if result["ok"] else 400)

    @app.post("/api/mission/start", tags=["mission"], summary="Start the mission in AUTO")
    async def mission_start() -> JSONResponse:
        return _json(await run_in_threadpool(orch.submit, "mission_start"))

    @app.post(
        "/api/mission/survey",
        tags=["mission"],
        summary="Survey grid generator: lawnmower transects inside a polygon",
        responses={400: {"description": "The polygon or the settings cannot produce a grid"}},
    )
    async def mission_survey(body: SurveyRequest) -> JSONResponse:
        polygon = [(float(lat), float(lon)) for lat, lon in (body.polygon or [])]
        if body.use_default_box or not polygon:
            home = orch.mission_validate([])["home"]
            if home is None:
                return _rejection("HOME_UNKNOWN", "home position is not known: the default box is centred on home")
            polygon = default_test_box(HomePoint(home["lat"], home["lon"], home["alt_m"]), body.box_size_m)
        try:
            grid = survey_grid(polygon, body.alt_m, body.spacing_m, body.angle_deg)
        except SurveyError as exc:
            return _rejection("SURVEY", str(exc))
        items = survey_mission(grid, takeoff=body.takeoff, rtl=body.rtl, speed_ms=body.speed_ms)
        result = await run_in_threadpool(
            planned, items, grid=grid.to_dict(), polygon=[[round(lat, 7), round(lon, 7)] for lat, lon in polygon]
        )
        return _json(result)

    @app.post(
        "/api/mission/import",
        tags=["mission"],
        summary="Parse a QGC WPL 110 .waypoints file",
        responses={400: {"description": "The file is not a valid QGC WPL 110 file"}},
    )
    async def mission_import(body: MissionImportRequest) -> JSONResponse:
        try:
            home, items = mission_from_wpl(body.text)
        except WplError as exc:
            return _rejection("WPL_PARSE", str(exc), line=exc.line)
        result = await run_in_threadpool(planned, items, file_home=home.to_dict() if home else None)
        return _json(result)

    @app.post(
        "/api/mission/export",
        tags=["mission"],
        summary="Write a QGC WPL 110 .waypoints file",
        responses={400: {"description": "The home position is not known and the request names none"}},
    )
    async def mission_export(body: MissionExportRequest) -> JSONResponse:
        if body.home is not None:
            home = HomePoint(body.home.lat, body.home.lon, body.home.alt_m)
        else:
            known = orch.mission_validate([])["home"]
            if known is None:
                return _rejection("HOME_UNKNOWN", "home position is not known: send a home with the request")
            home = HomePoint(known["lat"], known["lon"], known["alt_m"])
        items = _mission_items(body.items)
        text = mission_to_wpl(items, home)
        return _json({"ok": True, "filename": "x500-mission.waypoints", "count": len(items), "text": text})

    # Parameters ---------------------------------------------------------

    @app.get(
        "/api/params",
        tags=["params"],
        summary="Parameter inspector: live values against the battery profile and the autonomy overlay",
        responses={400: {"description": "Unknown battery profile"}, **_BUSY, **_TIMEOUT},
    )
    async def params(
        q: str | None = None, profile: str | None = None, diff_only: bool = False, refresh: bool = False
    ) -> JSONResponse:
        if profile is not None and profile not in PROFILES:
            return _rejection("UNKNOWN_PROFILE", "profile must be one of %s" % ", ".join(sorted(PROFILES)))
        if refresh:
            try:
                await run_in_threadpool(orch.params_refresh)
            except LinkOpError as exc:
                return _link_error(exc)
        return _json(await run_in_threadpool(orch.param_table, profile, q, diff_only))

    @app.post(
        "/api/params/refresh",
        tags=["params"],
        summary="Read the whole parameter table from the vehicle",
        responses={**_BUSY, **_TIMEOUT},
    )
    async def params_refresh() -> JSONResponse:
        try:
            result = await run_in_threadpool(orch.params_refresh)
        except LinkOpError as exc:
            return _link_error(exc)
        return _json({"ok": True, **result})

    async def write_param(name: str, value: float) -> JSONResponse:
        try:
            return _json(await run_in_threadpool(orch.param_write, name.strip().upper(), value))
        except LinkOpError as exc:
            return _link_error(exc)

    param_errors: dict[int | str, dict[str, Any]] = {
        400: {"description": "Invalid name or value, or the value is out of range"},
        403: {"description": "The parameter is protected, or the mavguard-rs policy does not allow the write"},
        404: {"description": "The parameter has not been read from the vehicle"},
        409: {"description": "The vehicle is ARMED: parameter writes are locked. Or another transfer is running"},
        502: {"description": "The readback does not match the written value"},
        504: {"description": "The vehicle did not answer"},
    }

    @app.post(
        "/api/params/set", tags=["params"], summary="Guarded PARAM_SET with readback", responses=param_errors
    )
    async def params_set(body: ParamSetRequest) -> JSONResponse:
        return await write_param(body.name, body.value)

    @app.put(
        "/api/params/{name}", tags=["params"], summary="Guarded PARAM_SET with readback", responses=param_errors
    )
    async def params_put(name: str, body: ParamValueRequest) -> JSONResponse:
        return await write_param(name, body.value)

    @app.get("/api/battery/profiles", tags=["params"], summary="Battery profiles and the active one")
    async def battery_profiles() -> JSONResponse:
        return _json(
            {
                "active": orch.battery_profile.name,
                "profiles": [PROFILES[name].to_dict() for name in sorted(PROFILES)],
            }
        )

    # Tiles and logs -----------------------------------------------------

    tile_routes.register(app, options)
    log_routes.register(app, orch, options)

    # Video --------------------------------------------------------------

    @app.get("/api/frame.jpg", tags=["video"], summary="Latest camera frame", responses=FRAME_ERRORS)
    async def frame() -> Response:
        data, seq = orch.latest_jpeg()
        if not data:
            raise HTTPException(status_code=503, detail="no camera frame yet")
        headers = dict(NO_CACHE)
        headers["X-Frame-Seq"] = str(seq)
        return Response(content=data, media_type="image/jpeg", headers=headers)

    async def mjpeg(frames: int, fps: float) -> AsyncIterator[bytes]:
        period = 1.0 / max(1.0, min(fps, 30.0))
        sent = 0
        last_seq = -1
        idle = 0.0
        while frames <= 0 or sent < frames:
            data, seq = orch.latest_jpeg()
            # Repeat the last frame once a second so the stream stays open
            # when the camera stalls.
            if data and (seq != last_seq or idle >= 1.0):
                last_seq = seq
                idle = 0.0
                sent += 1
                header = "--%s\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\nX-Frame-Seq: %d\r\n\r\n" % (
                    BOUNDARY,
                    len(data),
                    seq,
                )
                yield header.encode("ascii") + data + b"\r\n"
            await asyncio.sleep(period)
            idle += period

    @app.get("/video.mjpg", tags=["video"], summary="MJPEG camera stream")
    async def video(frames: int = 0, fps: float = 15.0) -> StreamingResponse:
        return StreamingResponse(
            mjpeg(frames, fps),
            media_type="multipart/x-mixed-replace; boundary=%s" % BOUNDARY,
            headers=NO_CACHE,
        )

    # WebSocket ----------------------------------------------------------

    @app.websocket("/ws")
    async def ws(socket: WebSocket) -> None:
        await socket.accept()
        period = 1.0 / max(1.0, min(snapshot_hz, 30.0))

        async def push() -> None:
            last_tick = -1
            while True:
                snap = state_payload()
                tick = snap.get("tick", 0)
                if tick != last_tick:
                    last_tick = tick
                    await socket.send_text(_dumps({"type": "state", "data": snap}))
                await asyncio.sleep(period)

        async def answer(message: dict[str, Any]) -> None:
            reply: dict[str, Any] = {"type": "ack", "id": message.get("id")}
            name = str(message.get("cmd", ""))
            reply["cmd"] = name
            try:
                reply["result"] = await run_command(name, message.get("params"))
            except (ValueError, CommandError) as exc:
                reply["result"] = {"ok": False, "message": str(exc)}
            try:
                await socket.send_text(_dumps(reply))
            except (WebSocketDisconnect, RuntimeError):
                pass

        sender = asyncio.create_task(push())
        # Each command is answered by its own task. ARM, a mode change and a
        # mission start wait for the vehicle's answer, and a HOLD or RTL sent
        # meanwhile on the same socket must not queue behind them.
        commands: set[asyncio.Task[None]] = set()
        try:
            while True:
                text = await socket.receive_text()
                try:
                    message = json.loads(text)
                    if not isinstance(message, dict):
                        raise CommandError("message must be a JSON object")
                except (ValueError, RecursionError, CommandError) as exc:
                    refusal = {"type": "ack", "id": None, "result": {"ok": False, "message": str(exc)}}
                    await socket.send_text(json.dumps(refusal))
                    continue
                if message.get("type") == "ping":
                    await socket.send_text(_dumps({"type": "pong", "id": message.get("id")}))
                    continue
                task = asyncio.create_task(answer(message))
                commands.add(task)
                task.add_done_callback(commands.discard)
        except WebSocketDisconnect:
            pass
        finally:
            for task in [sender, *commands]:
                task.cancel()
            for task in [sender, *commands]:
                try:
                    await task
                except (asyncio.CancelledError, Exception):
                    pass

    return app
