"""Offline map tile routes.

    GET  /api/tiles/{z}/{x}/{y}      cached raster tile, else the generated tactical tile
    GET  /api/tiles/{z}/{x}/{y}.svg  always the generated tactical tile
    GET  /api/tiles/{z}/{x}/{y}.png  cached raster tile only, 404 when there is none
    POST /api/tiles/prefetch         fill the cache for a bounding box
    GET  /api/tiles/status           cache size

A tile request never opens a network connection. Only a prefetch downloads
anything, and only from the upstream template the operator configured when
the console was started (--tile-upstream or X500_TILE_UPSTREAM). A request
cannot name a URL of its own: that would let any client make the companion
fetch arbitrary addresses on its networks.
"""

from __future__ import annotations

import re
from typing import Any

from fastapi import FastAPI
from fastapi.responses import JSONResponse, Response
from starlette.concurrency import run_in_threadpool

from ..tiles import SVG_TYPE, TileCache, TileError, prefetch, render_svg_tile, valid_tile
from .models import TilePrefetchRequest
from .options import ConsoleOptions

NO_CACHE = {"Cache-Control": "no-cache, no-store, must-revalidate"}
_Y_RE = re.compile(r"(\d{1,8})(\.svg|\.png)?")
_TILE_RESPONSES: dict[int | str, dict[str, Any]] = {
    200: {
        "description": "A 256 px tile. X-Tile-Source says cache or generated",
        "content": {SVG_TYPE: {}, "image/png": {}, "image/jpeg": {}, "image/webp": {}},
    },
    400: {"description": "Malformed tile address"},
    404: {"description": "The tile does not exist, or .png was asked and no raster tile is cached"},
}


def _error(exc: TileError, status_code: int = 400) -> JSONResponse:
    return JSONResponse(exc.to_dict(), status_code=status_code, headers=NO_CACHE)


def register(app: FastAPI, options: ConsoleOptions) -> None:
    cache = TileCache(options.resolved_tile_cache_dir())
    app.state.tile_cache = cache

    @app.get("/api/tiles/status", tags=["tiles"], summary="Offline tile cache size")
    async def tile_status() -> JSONResponse:
        stats = await run_in_threadpool(cache.stats)
        stats["upstream_configured"] = bool(options.resolved_tile_upstream())
        return JSONResponse(stats, headers=NO_CACHE)

    @app.post(
        "/api/tiles/prefetch",
        tags=["tiles"],
        summary="Fill the offline tile cache for a bounding box",
        responses={400: {"description": "Invalid box or zoom range, an invalid configured upstream, or too many tiles"}},
    )
    async def tile_prefetch(body: TilePrefetchRequest) -> JSONResponse:
        # Only the operator-configured template, never one from the request.
        upstream = options.resolved_tile_upstream()
        try:
            result = await run_in_threadpool(
                prefetch,
                cache,
                body.south,
                body.west,
                body.north,
                body.east,
                body.z_min,
                body.z_max,
                upstream=upstream,
                max_tiles=body.max_tiles,
            )
        except TileError as exc:
            return _error(exc)
        return JSONResponse(result, headers=NO_CACHE)

    @app.get(
        "/api/tiles/{z}/{x}/{y}",
        tags=["tiles"],
        summary="Map tile: cached raster, else a generated tactical tile (y may end in .svg or .png)",
        response_class=Response,
        responses=_TILE_RESPONSES,
    )
    async def tile(z: int, x: int, y: str) -> Response:
        match = _Y_RE.fullmatch(y)
        if match is None:
            return _error(TileError("INVALID_TILE", "tile row must be a number, optionally with .svg or .png"))
        row = int(match.group(1))
        suffix = match.group(2) or ""
        if not valid_tile(z, x, row):
            return _error(TileError("TILE_OUT_OF_RANGE", "tile %d/%d/%d does not exist" % (z, x, row)), 404)
        if suffix != ".svg":
            cached = cache.find_raster(z, x, row)
            if cached is not None:
                data = await run_in_threadpool(cached.path.read_bytes)
                headers = {"Cache-Control": "public, max-age=3600", "X-Tile-Source": "cache"}
                return Response(content=data, media_type=cached.media_type, headers=headers)
            if suffix == ".png":
                return _error(TileError("NOT_CACHED", "no raster tile is cached for %d/%d/%d" % (z, x, row)), 404)
        # The generated tile is the same every time. Without a suffix it may be
        # replaced by a raster tile after a prefetch, so it is cached briefly.
        age = 86400 if suffix == ".svg" else 300
        headers = {"Cache-Control": "public, max-age=%d" % age, "X-Tile-Source": "generated"}
        return Response(content=render_svg_tile(z, x, row), media_type=SVG_TYPE, headers=headers)
