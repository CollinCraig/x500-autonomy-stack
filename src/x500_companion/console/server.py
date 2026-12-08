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
    POST /api/command/{name}    operator command, JSON body with parameters
    GET  /api/frame.jpg         latest camera frame
    GET  /video.mjpg            MJPEG camera stream
    WS   /ws                    snapshot push at 10 Hz, commands with acks
"""

from __future__ import annotations

import asyncio
import json
import math
from pathlib import Path
from typing import Any, AsyncIterator

from fastapi import FastAPI, HTTPException, Request, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse, JSONResponse, Response, StreamingResponse
from fastapi.staticfiles import StaticFiles
from starlette.concurrency import run_in_threadpool

from .. import __version__
from ..orchestrator import Orchestrator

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
}
BOOL_PARAMS = frozenset({"simulate"})
NO_CACHE = {"Cache-Control": "no-cache, no-store, must-revalidate"}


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
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
            raise CommandError("%s must be a finite number" % key)
        clean[key] = float(value)
    return clean


def create_app(orch: Orchestrator, snapshot_hz: float = 10.0) -> FastAPI:
    app = FastAPI(title="X500 Field Console", version=__version__, docs_url=None, redoc_url=None, openapi_url=None)
    app.state.orchestrator = orch
    app.mount("/static", StaticFiles(directory=str(STATIC_DIR)), name="static")

    def state_payload() -> dict[str, Any]:
        snap = orch.snapshot()
        return snap if snap else {"t": 0.0, "tick": 0, "starting": True}

    async def run_command(name: str, params: Any) -> dict[str, Any]:
        clean = validate_command(name, params)
        return await run_in_threadpool(orch.submit, name, **clean)

    # Pages and PWA files ------------------------------------------------

    @app.get("/")
    async def index() -> FileResponse:
        return FileResponse(STATIC_DIR / "index.html", media_type="text/html", headers=NO_CACHE)

    @app.get("/manifest.webmanifest")
    async def manifest() -> FileResponse:
        return FileResponse(STATIC_DIR / "manifest.webmanifest", media_type="application/manifest+json")

    @app.get("/sw.js")
    async def service_worker() -> FileResponse:
        headers = dict(NO_CACHE)
        headers["Service-Worker-Allowed"] = "/"
        return FileResponse(STATIC_DIR / "sw.js", media_type="text/javascript", headers=headers)

    @app.get("/apple-touch-icon.png")
    async def touch_icon() -> FileResponse:
        return FileResponse(STATIC_DIR / "icons" / "icon-180.png", media_type="image/png")

    # REST ---------------------------------------------------------------

    @app.get("/api/health")
    async def health() -> dict[str, Any]:
        snap = orch.snapshot()
        return {"ok": True, "version": __version__, "tick": snap.get("tick", 0), "sim": orch.config.sim_commands}

    @app.get("/api/state")
    async def state() -> JSONResponse:
        return JSONResponse(state_payload(), headers=NO_CACHE)

    @app.get("/api/summary")
    async def summary() -> JSONResponse:
        return JSONResponse(await run_in_threadpool(orch.summary), headers=NO_CACHE)

    @app.get("/api/events")
    async def events(after: float = -1.0, limit: int = 200) -> JSONResponse:
        limit = max(1, min(int(limit), 2000))
        items = [e for e in list(orch.recorder.events) if e["t"] > after]
        return JSONResponse({"events": items[-limit:], "count": len(items)}, headers=NO_CACHE)

    @app.get("/api/commands")
    async def commands() -> dict[str, Any]:
        return {"commands": {name: sorted(params) for name, params in COMMANDS.items()}}

    @app.post("/api/command/{name}")
    async def command(name: str, request: Request) -> JSONResponse:
        body = await request.body()
        params: Any = None
        if body.strip():
            try:
                params = json.loads(body)
            except ValueError:
                raise HTTPException(status_code=400, detail="body must be JSON") from None
        if name not in COMMANDS:
            raise HTTPException(status_code=404, detail="unknown command: %s" % name)
        try:
            result = await run_command(name, params)
        except CommandError as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from None
        # A refused command is a normal operational answer, not an HTTP error.
        return JSONResponse(result, headers=NO_CACHE)

    # Video --------------------------------------------------------------

    @app.get("/api/frame.jpg")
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

    @app.get("/video.mjpg")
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
                    await socket.send_text(json.dumps({"type": "state", "data": snap}))
                await asyncio.sleep(period)

        sender = asyncio.create_task(push())
        try:
            while True:
                text = await socket.receive_text()
                reply: dict[str, Any] = {"type": "ack", "id": None}
                try:
                    message = json.loads(text)
                    if not isinstance(message, dict):
                        raise CommandError("message must be a JSON object")
                    reply["id"] = message.get("id")
                    if message.get("type") == "ping":
                        reply = {"type": "pong", "id": message.get("id")}
                    else:
                        name = str(message.get("cmd", ""))
                        reply["cmd"] = name
                        reply["result"] = await run_command(name, message.get("params"))
                except (ValueError, CommandError) as exc:
                    reply["result"] = {"ok": False, "message": str(exc)}
                await socket.send_text(json.dumps(reply))
        except WebSocketDisconnect:
            pass
        finally:
            sender.cancel()
            try:
                await sender
            except (asyncio.CancelledError, Exception):
                pass

    return app
