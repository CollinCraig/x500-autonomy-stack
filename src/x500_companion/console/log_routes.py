"""Flight log routes for the LOGS tab.

    GET  /api/logs            recorded sessions and DataFlash .bin logs, newest first
    GET  /api/logs/{log_id}   health report, replay track and time series of one log
    POST /api/logs/demo       write a synthetic demo session into the sessions folder

Sessions come from the sessions folder (one sub-folder per run, the running
session included). DataFlash logs come from the configured log folders. See
flightlog.py for the readers and the health thresholds.
"""

from __future__ import annotations

from typing import Any

from fastapi import FastAPI
from fastapi.responses import JSONResponse
from starlette.concurrency import run_in_threadpool

from ..flightlog import FlightLogError, FlightLogLibrary
from ..orchestrator import Orchestrator
from .models import DemoLogRequest
from .options import ConsoleOptions

NO_CACHE = {"Cache-Control": "no-cache, no-store, must-revalidate"}
_LOG_ERRORS: dict[int | str, dict[str, Any]] = {
    404: {"description": "No such log"},
    413: {"description": "The log is too large for the built-in reader"},
    422: {"description": "The file is not a readable log"},
}


def _json(content: Any, status_code: int = 200) -> JSONResponse:
    return JSONResponse(content, status_code=status_code, headers=NO_CACHE)


def register(app: FastAPI, orch: Orchestrator, options: ConsoleOptions) -> None:
    library = FlightLogLibrary(
        sessions_root=options.resolved_sessions_root(orch.session_dir),
        logs_dirs=options.resolved_logs_dirs(orch.session_dir),
        binlog_path=options.binlog_path,
        active_session=orch.session_dir,
        profile=lambda: orch.battery_profile,
    )
    app.state.flight_logs = library

    @app.get("/api/logs", tags=["logs"], summary="Recorded sessions and DataFlash logs, newest first")
    async def logs() -> JSONResponse:
        return _json(await run_in_threadpool(library.listing))

    @app.post(
        "/api/logs/demo",
        tags=["logs"],
        summary="Write a synthetic demo flight session",
        responses={500: {"description": "The sessions folder cannot be written"}},
    )
    async def logs_demo(body: DemoLogRequest | None = None) -> JSONResponse:
        request = body or DemoLogRequest()
        try:
            log_id = await run_in_threadpool(library.write_demo, request.duration_s, request.seed)
        except OSError as exc:
            message = "cannot write the demo session: %s" % (exc.strerror or "error")
            return _json({"ok": False, "code": "WRITE_FAILED", "message": message}, 500)
        return _json({"ok": True, "id": log_id})

    @app.get(
        "/api/logs/{log_id}",
        tags=["logs"],
        summary="Health report, replay track and time series of one log",
        responses=_LOG_ERRORS,
    )
    async def log_report(log_id: str) -> JSONResponse:
        try:
            return _json(await run_in_threadpool(library.report, log_id))
        except FlightLogError as exc:
            return _json(exc.to_dict(), exc.status)
