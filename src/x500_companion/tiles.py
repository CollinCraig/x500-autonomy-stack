"""Offline map tiles: Web Mercator maths, a generated tactical tile and a disk cache.

The console map never needs the internet. A tile request is answered from the
on-disk cache when a raster tile is there, and otherwise with a tile that is
drawn here: a dark background with a latitude and longitude graticule, degree
labels and a scale bar. That is enough to fly a small site by coordinates.

Raster imagery only enters the cache when the operator asks for it: a prefetch
request downloads the tiles of a bounding box once, before going to the
field, from the upstream URL template the operator configured in the console
options. Without a template nothing here opens a network connection.

Cache layout: {cache}/{z}/{x}/{y}.{ext} with ext one of png, jpg, webp or svg.
Every path component is built from validated integers.
"""

from __future__ import annotations

import http.client
import math
import os
import threading
import time
import urllib.error
import urllib.request
import uuid
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Callable, Iterator

TILE_SIZE = 256
MAX_ZOOM = 22
MAX_LATITUDE = 85.0511287798066
EARTH_CIRCUMFERENCE_M = 40075016.686
RASTER_TYPES: dict[str, str] = {"png": "image/png", "jpg": "image/jpeg", "webp": "image/webp"}
SVG_TYPE = "image/svg+xml"
USER_AGENT = "x500-console-tile-prefetch"
# Hard limit on the tiles one prefetch request may cover.
PREFETCH_HARD_LIMIT = 20000
# Stop asking the upstream after this many failures in a row, or this many seconds.
UPSTREAM_MAX_CONSECUTIVE_FAILURES = 5
UPSTREAM_TIME_BUDGET_S = 180.0
UPSTREAM_TIMEOUT_S = 5.0
UPSTREAM_MAX_BYTES = 2_000_000
# Windows refuses to replace a file that another process (a second console, a
# virus scanner) has open. Try again this many times, this far apart.
REPLACE_ATTEMPTS = 20
REPLACE_RETRY_S = 0.01

# Graticule steps in degrees, largest first.
_STEPS = (
    90.0, 45.0, 30.0, 15.0, 10.0, 5.0, 2.0, 1.0, 0.5, 0.2, 0.1, 0.05, 0.02, 0.01,
    0.005, 0.002, 0.001, 0.0005, 0.0002, 0.0001, 0.00005, 0.00002, 0.00001,
)
# Width of one label character in the 9 px monospace font, pixels.
_LABEL_CHAR_PX = 5.5
# Scale bar lengths in metres.
_SCALE_LENGTHS = tuple(m * 10.0**e for e in range(-1, 8) for m in (1.0, 2.0, 5.0))


class TileError(ValueError):
    """A tile request or a prefetch request is not valid. code is stable."""

    def __init__(self, code: str, message: str, detail: dict[str, Any] | None = None) -> None:
        super().__init__(message)
        self.code = code
        self.message = message
        self.detail = detail or {}

    def to_dict(self) -> dict[str, Any]:
        body: dict[str, Any] = {"ok": False, "code": self.code, "message": self.message}
        body.update(self.detail)
        return body


# Web Mercator ---------------------------------------------------------------


def lon_to_x(lon: float, z: int) -> float:
    """Fractional tile column of a longitude at zoom z."""
    return (lon + 180.0) / 360.0 * (1 << z)


def lat_to_y(lat: float, z: int) -> float:
    """Fractional tile row of a latitude at zoom z (clamped to the Mercator limit)."""
    lat = max(-MAX_LATITUDE, min(MAX_LATITUDE, lat))
    rad = math.radians(lat)
    return (1.0 - math.asinh(math.tan(rad)) / math.pi) / 2.0 * (1 << z)


def x_to_lon(x: float, z: int) -> float:
    return x / (1 << z) * 360.0 - 180.0


def y_to_lat(y: float, z: int) -> float:
    return math.degrees(math.atan(math.sinh(math.pi * (1.0 - 2.0 * y / (1 << z)))))


def tile_for(lat: float, lon: float, z: int) -> tuple[int, int]:
    """The tile (x, y) that contains a coordinate."""
    last = (1 << z) - 1
    x = int(math.floor(lon_to_x(lon, z)))
    y = int(math.floor(lat_to_y(lat, z)))
    return max(0, min(last, x)), max(0, min(last, y))


def tile_bounds(z: int, x: int, y: int) -> tuple[float, float, float, float]:
    """(south, west, north, east) of a tile in degrees."""
    return y_to_lat(y + 1, z), x_to_lon(x, z), y_to_lat(y, z), x_to_lon(x + 1, z)


def valid_tile(z: int, x: int, y: int) -> bool:
    return 0 <= z <= MAX_ZOOM and 0 <= x < (1 << z) and 0 <= y < (1 << z)


def ground_resolution_m(lat: float, z: int) -> float:
    """Metres per pixel at a latitude and zoom."""
    return EARTH_CIRCUMFERENCE_M * math.cos(math.radians(lat)) / (TILE_SIZE * (1 << z))


def tile_range(south: float, west: float, north: float, east: float, z: int) -> tuple[int, int, int, int]:
    """(x_min, y_min, x_max, y_max), inclusive, of the tiles that cover a box."""
    x_min, y_min = tile_for(north, west, z)
    x_max, y_max = tile_for(south, east, z)
    return x_min, y_min, x_max, y_max


def count_tiles(south: float, west: float, north: float, east: float, z_min: int, z_max: int) -> int:
    total = 0
    for z in range(z_min, z_max + 1):
        x_min, y_min, x_max, y_max = tile_range(south, west, north, east, z)
        total += (x_max - x_min + 1) * (y_max - y_min + 1)
    return total


def tiles_for_bbox(
    south: float, west: float, north: float, east: float, z_min: int, z_max: int
) -> Iterator[tuple[int, int, int]]:
    """Every (z, x, y) that covers a box, low zoom first."""
    for z in range(z_min, z_max + 1):
        x_min, y_min, x_max, y_max = tile_range(south, west, north, east, z)
        for x in range(x_min, x_max + 1):
            for y in range(y_min, y_max + 1):
                yield z, x, y


# Generated tactical tile ----------------------------------------------------


def graticule_step(z: int) -> float:
    """Spacing of the labelled graticule lines at a zoom, degrees."""
    span = 360.0 / (1 << z)
    for step in _STEPS:
        if step <= span / 1.5:
            return step
    return _STEPS[-1]


def _decimals(step: float) -> int:
    return max(0, int(math.ceil(-math.log10(step) - 1e-9)))


def format_degrees(value: float, positive: str, negative: str, decimals: int) -> str:
    """ASCII degree label, for example S35.3630 or E149.1650."""
    hemisphere = negative if value < 0.0 else positive
    return "%s%.*f" % (hemisphere, decimals, abs(value))


def _scale_bar(lat: float, z: int) -> tuple[float, str]:
    """(pixels, label) of the longest round distance that fits in 90 pixels."""
    resolution = ground_resolution_m(lat, z)
    best = _SCALE_LENGTHS[0]
    for length in _SCALE_LENGTHS:
        if length / resolution <= 90.0:
            best = length
    if best >= 1000.0:
        label = "%g km" % (best / 1000.0)
    else:
        label = "%g m" % best
    return best / resolution, label


def render_svg_tile(z: int, x: int, y: int) -> str:
    """The tactical tile for (z, x, y): graticule, labels, scale bar. Deterministic."""
    if not valid_tile(z, x, y):
        raise TileError("TILE_OUT_OF_RANGE", "tile %d/%d/%d does not exist" % (z, x, y))
    south, west, north, east = tile_bounds(z, x, y)
    step = graticule_step(z)
    decimals = _decimals(step)
    size = TILE_SIZE
    out: list[str] = [
        '<svg xmlns="http://www.w3.org/2000/svg" width="%d" height="%d" viewBox="0 0 %d %d">' % (size, size, size, size),
        '<rect width="%d" height="%d" fill="#0b1410"/>' % (size, size),
    ]
    minor: list[str] = []
    major: list[str] = []
    labels: list[str] = []

    # Faint fifth-step lines when they are far enough apart to read.
    fine = step / 5.0
    if size * fine / (east - west) >= 12.0:
        for k in range(int(math.ceil(west / fine - 1e-9)), int(math.floor(east / fine + 1e-9)) + 1):
            if k % 5 == 0:
                continue
            px = (k * fine - west) / (east - west) * size
            if 0.0 <= px < size:
                minor.append("M%.2f 0V%d" % (px, size))
        for k in range(int(math.ceil(south / fine - 1e-9)), int(math.floor(north / fine + 1e-9)) + 1):
            if k % 5 == 0:
                continue
            py = (lat_to_y(k * fine, z) - y) * size
            if 0.0 <= py < size:
                minor.append("M0 %.2fH%d" % (py, size))

    label_end = -1e9
    for k in range(int(math.ceil(west / step - 1e-9)), int(math.floor(east / step + 1e-9)) + 1):
        lon = k * step
        px = (lon - west) / (east - west) * size
        if not 0.0 <= px < size:
            continue
        major.append("M%.2f 0V%d" % (px, size))
        text = format_degrees(lon, "E", "W", decimals)
        # A label that would be cut by the tile edge, or would run into the
        # label before it, is left out. Its neighbours carry the scale.
        width = _LABEL_CHAR_PX * len(text)
        if px + 3.0 + width <= size and px + 3.0 >= label_end + 6.0:
            labels.append('<text x="%.1f" y="11">%s</text>' % (px + 3.0, text))
            label_end = px + 3.0 + width
    for k in range(int(math.ceil(south / step - 1e-9)), int(math.floor(north / step + 1e-9)) + 1):
        lat = k * step
        if abs(lat) > MAX_LATITUDE:
            continue
        py = (lat_to_y(lat, z) - y) * size
        if not 0.0 <= py < size:
            continue
        major.append("M0 %.2fH%d" % (py, size))
        # Keep the label inside the tile and clear of the longitude labels.
        text_y = py - 3.0 if py >= 26.0 else py + 11.0
        labels.append('<text x="3" y="%.1f">%s</text>' % (text_y, format_degrees(lat, "N", "S", decimals)))

    if minor:
        out.append('<path d="%s" stroke="#16261c" stroke-width="1" fill="none"/>' % "".join(minor))
    out.append('<path d="M0 0H%dV%dH0Z" stroke="#12201a" stroke-width="1" fill="none"/>' % (size, size))
    if major:
        out.append('<path d="%s" stroke="#2c5a3c" stroke-width="1" fill="none"/>' % "".join(major))
    if labels:
        out.append(
            '<g font-family="monospace" font-size="9" fill="#6fae84">%s</g>' % "".join(labels)
        )
    bar_px, bar_label = _scale_bar((south + north) / 2.0, z)
    out.append(
        '<path d="M6 %dv4h%.1fv-4" stroke="#8fd3a4" stroke-width="1" fill="none"/>' % (size - 12, bar_px)
    )
    out.append(
        '<g font-family="monospace" font-size="8" fill="#4d7f5f">'
        '<text x="%.1f" y="%d">%s</text>'
        '<text x="%d" y="%d" text-anchor="end">%d/%d/%d</text></g>'
        % (bar_px + 10.0, size - 6, bar_label, size - 4, size - 6, z, x, y)
    )
    out.append("</svg>")
    return "\n".join(out) + "\n"


# Disk cache -----------------------------------------------------------------


def _sniff_extension(data: bytes, content_type: str = "") -> str | None:
    """File extension of a raster tile, from its first bytes or its content type."""
    if data.startswith(b"\x89PNG\r\n\x1a\n"):
        return "png"
    if data.startswith(b"\xff\xd8\xff"):
        return "jpg"
    if data[:4] == b"RIFF" and data[8:12] == b"WEBP":
        return "webp"
    kind = content_type.split(";")[0].strip().lower()
    for ext, media in RASTER_TYPES.items():
        if kind == media and data:
            return ext
    return None


def _replace(partial: Path, path: Path, data: bytes) -> None:
    """Move a finished tile into place. Raises OSError when that stays impossible."""
    for attempt in range(REPLACE_ATTEMPTS):
        try:
            os.replace(partial, path)
            return
        except PermissionError:
            if attempt == REPLACE_ATTEMPTS - 1:
                # Fine when another writer has stored the same tile.
                if _same_content(path, data):
                    return
                raise
        time.sleep(REPLACE_RETRY_S)


def _same_content(path: Path, data: bytes) -> bool:
    try:
        return path.read_bytes() == data
    except OSError:
        return False


@dataclass(frozen=True)
class CachedTile:
    path: Path
    media_type: str
    size: int


class TileCache:
    """Tiles on disk under one folder."""

    def __init__(self, root: Path | str) -> None:
        self.root = Path(root)
        # Windows cannot replace a file while a thread reads it, nor read it while
        # it is replaced, so the two take turns.
        self._lock = threading.Lock()

    def path(self, z: int, x: int, y: int, ext: str) -> Path:
        if not valid_tile(int(z), int(x), int(y)):
            raise TileError("TILE_OUT_OF_RANGE", "tile %s/%s/%s does not exist" % (z, x, y))
        if ext not in RASTER_TYPES and ext != "svg":
            raise TileError("INVALID_TILE", "unsupported tile type: %s" % ext)
        return self.root / str(int(z)) / str(int(x)) / ("%d.%s" % (int(y), ext))

    def _find(self, z: int, x: int, y: int, extensions: tuple[str, ...]) -> CachedTile | None:
        for ext in extensions:
            path = self.path(z, x, y, ext)
            try:
                size = path.stat().st_size
            except OSError:
                continue
            if size > 0:
                return CachedTile(path, RASTER_TYPES.get(ext, SVG_TYPE), size)
        return None

    def find_raster(self, z: int, x: int, y: int) -> CachedTile | None:
        return self._find(z, x, y, tuple(RASTER_TYPES))

    def find_svg(self, z: int, x: int, y: int) -> CachedTile | None:
        return self._find(z, x, y, ("svg",))

    def read(self, tile: CachedTile) -> bytes:
        with self._lock:
            return tile.path.read_bytes()

    def store(self, z: int, x: int, y: int, ext: str, data: bytes) -> Path:
        path = self.path(z, x, y, ext)
        path.parent.mkdir(parents=True, exist_ok=True)
        # Every writer has its own temporary file. _find() and stats() only know
        # the plain tile names, so they never serve or count one.
        partial = path.with_name("%s.%s.part" % (path.name, uuid.uuid4().hex))
        try:
            with open(partial, "xb") as handle:
                handle.write(data)
            with self._lock:
                _replace(partial, path, data)
        finally:
            try:
                partial.unlink(missing_ok=True)
            except OSError:
                pass
        return path

    def stats(self) -> dict[str, Any]:
        """Number of tiles, bytes on disk and the zoom levels present."""
        tiles = 0
        size = 0
        zooms: set[int] = set()
        known = set(RASTER_TYPES) | {"svg"}
        if self.root.is_dir():
            for zoom_dir in self.root.iterdir():
                if not zoom_dir.is_dir() or not zoom_dir.name.isdigit():
                    continue
                for column in zoom_dir.iterdir():
                    if not column.is_dir() or not column.name.isdigit():
                        continue
                    for entry in column.iterdir():
                        stem, _, ext = entry.name.partition(".")
                        if not stem.isdigit() or ext not in known:
                            continue
                        try:
                            size += entry.stat().st_size
                        except OSError:
                            continue
                        tiles += 1
                        zooms.add(int(zoom_dir.name))
        return {"tiles": tiles, "bytes": size, "zoom_levels": sorted(zooms)}


# Upstream and prefetch ------------------------------------------------------

Opener = Callable[[str, float], tuple[bytes, str]]


def check_upstream_template(template: str) -> str:
    """Validate an operator-provided tile URL template. Returns it stripped."""
    clean = (template or "").strip()
    scheme = clean.split("://", 1)[0].lower() if "://" in clean else ""
    if scheme not in ("http", "https"):
        raise TileError("INVALID_UPSTREAM", "upstream template must start with http:// or https://")
    for field in ("{z}", "{x}", "{y}"):
        if field not in clean:
            raise TileError("INVALID_UPSTREAM", "upstream template must contain {z}, {x} and {y}")
    return clean


def upstream_url(template: str, z: int, x: int, y: int) -> str:
    return template.replace("{z}", str(int(z))).replace("{x}", str(int(x))).replace("{y}", str(int(y)))


def declared_length(headers: Any) -> int | None:
    """Content-Length of a response, None when it declares none. Raises OSError when malformed."""
    if (headers.get("Transfer-Encoding") or "").strip().lower() == "chunked":
        return None  # a Content-Length does not count here, and http.client checks the chunks
    values = {part.strip() for value in headers.get_all("Content-Length") or [] for part in str(value).split(",")}
    if not values:
        return None
    value = values.pop()
    # A repeated header is fine as long as every copy says the same.
    if values or not (value.isascii() and value.isdigit()) or len(value) > 18:
        raise OSError("upstream sent an invalid Content-Length")
    return int(value)


def url_opener(url: str, timeout_s: float) -> tuple[bytes, str]:
    """Fetch one tile. Returns (data, content type). Raises OSError on failure or a cut-off answer."""
    request = urllib.request.Request(url, headers={"User-Agent": USER_AGENT})
    with urllib.request.urlopen(request, timeout=timeout_s) as response:  # noqa: S310 - operator-provided URL
        # urllib asks for identity and does not decode, so an encoded body is no image.
        encoding = (response.headers.get("Content-Encoding") or "identity").strip().lower()
        if encoding != "identity":
            raise OSError("upstream sent an encoded tile (%s)" % encoding[:40])
        expected = declared_length(response.headers)
        if expected is not None and expected > UPSTREAM_MAX_BYTES:
            raise OSError("tile is larger than %d bytes" % UPSTREAM_MAX_BYTES)
        data = response.read(UPSTREAM_MAX_BYTES + 1)
        if len(data) > UPSTREAM_MAX_BYTES:
            raise OSError("tile is larger than %d bytes" % UPSTREAM_MAX_BYTES)
        # read(n) returns a short body without an error when the connection drops.
        if expected is not None and len(data) != expected:
            raise OSError("tile is cut off: %d of %d bytes" % (len(data), expected))
        return data, response.headers.get("Content-Type", "")


def prefetch(
    cache: TileCache,
    south: float,
    west: float,
    north: float,
    east: float,
    z_min: int,
    z_max: int,
    *,
    upstream: str | None = None,
    max_tiles: int = 4000,
    opener: Opener | None = None,
    clock: Callable[[], float] = time.monotonic,
) -> dict[str, Any]:
    """Fill the cache for a bounding box.

    Without an upstream template every missing tile is generated offline and
    stored as SVG. With one, missing raster tiles are downloaded first, and a
    tile that cannot be downloaded falls back to the generated tile.
    """
    if not (south < north and west < east):
        raise TileError("INVALID_BBOX", "the box needs south < north and west < east")
    if not (0 <= z_min <= z_max <= MAX_ZOOM):
        raise TileError("INVALID_ZOOM", "zoom range needs 0 <= z_min <= z_max <= %d" % MAX_ZOOM)
    template = check_upstream_template(upstream) if upstream else None
    limit = max(1, min(int(max_tiles), PREFETCH_HARD_LIMIT))
    total = count_tiles(south, west, north, east, z_min, z_max)
    if total > limit:
        raise TileError(
            "TOO_MANY_TILES",
            "the box covers %d tiles at zoom %d to %d, the limit is %d" % (total, z_min, z_max, limit),
            {"tiles": total, "max_tiles": limit},
        )
    fetch = opener or url_opener
    result = {"generated": 0, "fetched": 0, "cached": 0, "failed": 0}
    size = 0
    consecutive_failures = 0
    upstream_live = template is not None
    started = clock()
    aborted = False
    for z, x, y in tiles_for_bbox(south, west, north, east, z_min, z_max):
        raster = cache.find_raster(z, x, y)
        if raster is not None:
            result["cached"] += 1
            size += raster.size
            continue
        if upstream_live and template is not None:
            if clock() - started > UPSTREAM_TIME_BUDGET_S:
                upstream_live = False
                aborted = True
            else:
                try:
                    data, content_type = fetch(upstream_url(template, z, x, y), UPSTREAM_TIMEOUT_S)
                    ext = _sniff_extension(data, content_type)
                    if ext is None:
                        raise OSError("upstream did not return an image")
                    cache.store(z, x, y, ext, data)
                    result["fetched"] += 1
                    size += len(data)
                    consecutive_failures = 0
                    continue
                except (OSError, ValueError, http.client.HTTPException):  # URLError is an OSError
                    result["failed"] += 1
                    consecutive_failures += 1
                    if consecutive_failures >= UPSTREAM_MAX_CONSECUTIVE_FAILURES:
                        upstream_live = False
                        aborted = True
        existing = cache.find_svg(z, x, y)
        if existing is not None:
            result["cached"] += 1
            size += existing.size
            continue
        data = render_svg_tile(z, x, y).encode("ascii")
        cache.store(z, x, y, "svg", data)
        result["generated"] += 1
        size += len(data)
    return {
        "ok": True,
        "tiles": total,
        "bytes": size,
        **result,
        "z_min": z_min,
        "z_max": z_max,
        "upstream_used": template is not None,
        "upstream_aborted": aborted,
    }
