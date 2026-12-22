"""Offline map tiles: Web Mercator maths, the generated tile, the cache and prefetch."""

import http.client
import http.server
import math
import threading
import xml.etree.ElementTree as ET

import pytest

from x500_companion import tiles
from x500_companion.tiles import (
    MAX_LATITUDE,
    MAX_ZOOM,
    TILE_SIZE,
    TileCache,
    TileError,
    check_upstream_template,
    count_tiles,
    format_degrees,
    graticule_step,
    ground_resolution_m,
    lat_to_y,
    lon_to_x,
    prefetch,
    render_svg_tile,
    tile_bounds,
    tile_for,
    tile_range,
    tiles_for_bbox,
    upstream_url,
    url_opener,
    valid_tile,
    x_to_lon,
    y_to_lat,
)

HOME = (-35.363261, 149.165230)
BOX = {"south": -35.3645, "west": 149.1640, "north": -35.3620, "east": 149.1665}
PNG = b"\x89PNG\r\n\x1a\n" + b"\x00" * 40
JPG = b"\xff\xd8\xff\xe0" + b"\x00" * 40


def box_args():
    return BOX["south"], BOX["west"], BOX["north"], BOX["east"]


# Web Mercator -------------------------------------------------------------


def test_known_tile_addresses():
    assert tile_for(0.0, 0.0, 0) == (0, 0)
    assert tile_for(0.0, 0.0, 1) == (1, 1)
    assert tile_for(10.0, -10.0, 1) == (0, 0)
    # Central London at zoom 10, the usual slippy map example.
    assert tile_for(51.5074, -0.1278, 10) == (511, 340)
    # The default SITL home.
    assert tile_for(HOME[0], HOME[1], 18) == (239690, 158632)


def test_tile_addresses_are_clamped_to_the_grid():
    assert tile_for(89.9, 179.9999, 3) == (7, 0)
    assert tile_for(-89.9, -180.0, 3) == (0, 7)
    assert tile_for(0.0, 180.0, 2) == (3, 2)


def test_mercator_round_trip():
    for z in (0, 5, 12, 18, 22):
        for lat, lon in ((HOME[0], HOME[1]), (51.5, -0.12), (0.0, 0.0), (-80.0, -170.0)):
            assert x_to_lon(lon_to_x(lon, z), z) == pytest.approx(lon, abs=1e-9)
            assert y_to_lat(lat_to_y(lat, z), z) == pytest.approx(lat, abs=1e-9)


def test_latitude_limit():
    assert lat_to_y(MAX_LATITUDE, 4) == pytest.approx(0.0, abs=1e-9)
    assert lat_to_y(-MAX_LATITUDE, 4) == pytest.approx(16.0, abs=1e-9)
    assert lat_to_y(90.0, 4) == pytest.approx(0.0, abs=1e-9)
    assert y_to_lat(0, 7) == pytest.approx(MAX_LATITUDE, abs=1e-6)


def test_tile_bounds_contain_the_point_and_share_edges():
    z = 17
    x, y = tile_for(HOME[0], HOME[1], z)
    south, west, north, east = tile_bounds(z, x, y)
    assert south < HOME[0] < north and west < HOME[1] < east
    assert tile_bounds(z, x + 1, y)[1] == pytest.approx(east)
    assert tile_bounds(z, x, y + 1)[2] == pytest.approx(south)
    assert tile_bounds(0, 0, 0) == pytest.approx((-MAX_LATITUDE, -180.0, MAX_LATITUDE, 180.0))


def test_ground_resolution():
    assert ground_resolution_m(0.0, 0) == pytest.approx(156543.03, abs=0.01)
    assert ground_resolution_m(0.0, 1) == pytest.approx(78271.52, abs=0.01)
    assert ground_resolution_m(60.0, 10) == pytest.approx(ground_resolution_m(0.0, 10) / 2.0, rel=1e-6)


def test_valid_tile():
    assert valid_tile(0, 0, 0) and valid_tile(3, 7, 7) and valid_tile(MAX_ZOOM, 0, 0)
    assert not valid_tile(3, 8, 0) and not valid_tile(3, 0, 8) and not valid_tile(3, -1, 0)
    assert not valid_tile(-1, 0, 0) and not valid_tile(MAX_ZOOM + 1, 0, 0)


def test_tiles_for_bbox_matches_the_count_and_covers_the_box():
    found = list(tiles_for_bbox(*box_args(), 15, 19))
    assert len(found) == count_tiles(*box_args(), 15, 19) == 52
    assert len(set(found)) == len(found)
    assert [z for z, _, _ in found] == sorted(z for z, _, _ in found)
    for z in range(15, 20):
        assert (z, *tile_for(HOME[0], HOME[1], z)) in found
        x_min, y_min, x_max, y_max = tile_range(*box_args(), z)
        assert x_min <= x_max and y_min <= y_max
    assert count_tiles(-10.0, -10.0, 10.0, 10.0, 0, 0) == 1


# Generated tile -----------------------------------------------------------


def test_graticule_step_follows_the_zoom():
    steps = [graticule_step(z) for z in range(0, MAX_ZOOM + 1)]
    assert steps == sorted(steps, reverse=True)
    for z, step in enumerate(steps):
        span = 360.0 / (1 << z)
        assert step <= span / 1.5 or step == 0.00001
    assert graticule_step(0) == 90.0 and graticule_step(18) == 0.0005


def test_format_degrees():
    assert format_degrees(-35.363, "N", "S", 4) == "S35.3630"
    assert format_degrees(149.165, "E", "W", 4) == "E149.1650"
    assert format_degrees(-0.5, "E", "W", 1) == "W0.5"
    assert format_degrees(10.0, "N", "S", 0) == "N10"


def test_rendered_tile_is_small_deterministic_ascii_svg():
    x, y = tile_for(HOME[0], HOME[1], 18)
    svg = render_svg_tile(18, x, y)
    assert svg == render_svg_tile(18, x, y)
    assert svg.encode("ascii") and len(svg) < 4000
    root = ET.fromstring(svg)
    assert root.tag.endswith("svg")
    assert root.attrib["width"] == root.attrib["height"] == str(TILE_SIZE)
    assert "18/%d/%d" % (x, y) in svg
    # Southern and eastern hemisphere labels with four decimals at this zoom.
    assert "S35.36" in svg and "E149.16" in svg
    assert " m</text>" in svg


def test_rendered_tile_has_no_external_references():
    svg = render_svg_tile(16, *tile_for(HOME[0], HOME[1], 16))
    lowered = svg.lower()
    for marker in ("href", "<image", "url(", "<script", "@import", "<style"):
        assert marker not in lowered
    # The only address in the tile is the SVG namespace.
    assert lowered.count("http") == 1 and 'xmlns="http://www.w3.org/2000/svg"' in svg


def test_northern_and_western_labels():
    svg = render_svg_tile(10, *tile_for(51.5074, -0.1278, 10))
    assert ">N51." in svg and ">W0." in svg


def test_every_zoom_draws_a_labelled_graticule():
    for z in range(0, MAX_ZOOM + 1):
        svg = render_svg_tile(z, *tile_for(HOME[0], HOME[1], z))
        ET.fromstring(svg)
        assert svg.count("<text") >= 3, z
        assert len(svg) < 6000, z


def test_labels_stay_inside_the_tile():
    for z in (4, 14, 18, 20):
        x, y = tile_for(HOME[0], HOME[1], z)
        for dx in range(-2, 3):
            root = ET.fromstring(render_svg_tile(z, (x + dx) % (1 << z), y))
            for node in root.iter():
                if not node.tag.endswith("text") or not node.text or "/" in node.text or node.text.endswith(" m"):
                    continue
                width = 5.5 * len(node.text)
                start = float(node.attrib["x"])
                if node.attrib.get("text-anchor") == "end":
                    assert start - width >= 0.0
                else:
                    assert start + width <= TILE_SIZE
                assert 0.0 < float(node.attrib["y"]) <= TILE_SIZE


def test_render_rejects_a_tile_outside_the_grid():
    with pytest.raises(TileError) as caught:
        render_svg_tile(2, 4, 0)
    assert caught.value.code == "TILE_OUT_OF_RANGE"
    assert caught.value.to_dict()["ok"] is False


# Cache ----------------------------------------------------------------------


def test_cache_store_and_find(tmp_path):
    cache = TileCache(tmp_path / "tiles")
    assert cache.find_raster(5, 3, 2) is None and cache.find_svg(5, 3, 2) is None
    assert cache.stats() == {"tiles": 0, "bytes": 0, "zoom_levels": []}
    path = cache.store(5, 3, 2, "png", PNG)
    assert path == tmp_path / "tiles" / "5" / "3" / "2.png"
    found = cache.find_raster(5, 3, 2)
    assert found is not None and found.media_type == "image/png" and found.size == len(PNG)
    cache.store(5, 3, 2, "svg", b"<svg/>")
    cache.store(6, 1, 1, "jpg", JPG)
    assert cache.find_svg(5, 3, 2).media_type == "image/svg+xml"
    assert cache.find_raster(6, 1, 1).media_type == "image/jpeg"
    assert cache.stats() == {"tiles": 3, "bytes": len(PNG) + 6 + len(JPG), "zoom_levels": [5, 6]}
    assert not list((tmp_path / "tiles").rglob("*.part"))


def test_cache_ignores_foreign_and_empty_files(tmp_path):
    cache = TileCache(tmp_path)
    cache.store(5, 3, 2, "png", PNG)
    (tmp_path / "5" / "3" / "notes.txt").write_text("x")
    (tmp_path / "5" / "3" / "9.png").write_bytes(b"")
    (tmp_path / "readme").write_text("x")
    assert cache.stats()["tiles"] == 2
    assert cache.find_raster(5, 3, 9) is None


def test_cache_paths_are_built_from_integers_only(tmp_path):
    cache = TileCache(tmp_path)
    for bad in ((3, 9, 0, "png"), (3, 0, -1, "png"), (40, 0, 0, "png"), (3, 0, 0, "exe"), (3, 0, 0, "../png")):
        with pytest.raises(TileError):
            cache.path(*bad)
    with pytest.raises(ValueError):
        cache.path("..", 0, 0, "png")
    with pytest.raises(ValueError):
        cache.path(3, "../../etc", 0, "png")
    assert cache.path(3, 1, 2, "svg").resolve().is_relative_to(tmp_path.resolve())


# Prefetch -------------------------------------------------------------------


def no_network(url, timeout_s):
    raise AssertionError("the network must not be used: %s" % url)


def test_prefetch_offline_generates_and_then_reuses(tmp_path, monkeypatch):
    monkeypatch.setattr(tiles, "url_opener", no_network)
    cache = TileCache(tmp_path)
    first = prefetch(cache, *box_args(), 15, 19)
    assert first["ok"] and first["tiles"] == 52 and first["generated"] == 52
    assert first["fetched"] == first["cached"] == first["failed"] == 0
    assert first["upstream_used"] is False and first["upstream_aborted"] is False
    assert (first["z_min"], first["z_max"]) == (15, 19)
    stats = cache.stats()
    assert stats["tiles"] == 52 and stats["bytes"] == first["bytes"] and stats["zoom_levels"] == [15, 16, 17, 18, 19]
    x, y = tile_for(HOME[0], HOME[1], 18)
    assert cache.find_svg(18, x, y).path.read_text(encoding="ascii") == render_svg_tile(18, x, y)
    second = prefetch(cache, *box_args(), 15, 19)
    assert second["generated"] == 0 and second["cached"] == 52 and second["bytes"] == first["bytes"]


def test_prefetch_rejects_bad_requests(tmp_path):
    cache = TileCache(tmp_path)
    with pytest.raises(TileError) as caught:
        prefetch(cache, -36.0, 149.0, -35.0, 150.0, 15, 19)
    assert caught.value.code == "TOO_MANY_TILES"
    body = caught.value.to_dict()
    assert body["tiles"] == count_tiles(-36.0, 149.0, -35.0, 150.0, 15, 19) and body["max_tiles"] == 4000
    for args, code in (
        ((BOX["north"], BOX["west"], BOX["south"], BOX["east"], 15, 16), "INVALID_BBOX"),
        ((BOX["south"], BOX["east"], BOX["north"], BOX["west"], 15, 16), "INVALID_BBOX"),
        ((*box_args(), 17, 16), "INVALID_ZOOM"),
        ((*box_args(), 0, 23), "INVALID_ZOOM"),
    ):
        with pytest.raises(TileError) as caught:
            prefetch(cache, *args)
        assert caught.value.code == code
    assert cache.stats()["tiles"] == 0


def test_prefetch_limit_cannot_be_raised_past_the_hard_limit(tmp_path):
    with pytest.raises(TileError) as caught:
        prefetch(TileCache(tmp_path), -36.0, 149.0, -35.0, 150.0, 15, 19, max_tiles=10**9)
    assert caught.value.to_dict()["max_tiles"] == tiles.PREFETCH_HARD_LIMIT


def test_upstream_template_checks():
    assert check_upstream_template(" https://tiles.example/{z}/{x}/{y}.png ") == "https://tiles.example/{z}/{x}/{y}.png"
    for bad in ("", "tiles.example/{z}/{x}/{y}", "ftp://tiles.example/{z}/{x}/{y}", "file:///tmp/{z}/{x}/{y}", "https://tiles.example/{z}/{x}"):
        with pytest.raises(TileError) as caught:
            check_upstream_template(bad)
        assert caught.value.code == "INVALID_UPSTREAM"
    assert upstream_url("http://127.0.0.1:1/{z}/{x}/{y}.png", 3, 4, 5) == "http://127.0.0.1:1/3/4/5.png"


def test_prefetch_with_upstream_stores_rasters(tmp_path):
    calls = []

    def opener(url, timeout_s):
        calls.append(url)
        return (JPG, "image/jpeg") if url.endswith("/15/29961/19829.img") else (PNG, "image/png")

    cache = TileCache(tmp_path)
    result = prefetch(cache, *box_args(), 15, 16, upstream="http://127.0.0.1:9/{z}/{x}/{y}.img", opener=opener)
    assert result["upstream_used"] is True and result["failed"] == 0 and result["generated"] == 0
    assert result["fetched"] == result["tiles"] == len(calls) == count_tiles(*box_args(), 15, 16)
    x, y = tile_for(HOME[0], HOME[1], 16)
    assert cache.find_raster(16, x, y).media_type == "image/png"
    assert cache.find_raster(15, 29961, 19829).media_type == "image/jpeg"
    again = prefetch(cache, *box_args(), 15, 16, upstream="http://127.0.0.1:9/{z}/{x}/{y}.img", opener=no_network)
    assert again["cached"] == again["tiles"] and again["fetched"] == 0


def test_prefetch_falls_back_to_generated_tiles_when_upstream_fails(tmp_path):
    calls = []

    def opener(url, timeout_s):
        calls.append(url)
        if len(calls) % 2:
            raise OSError("refused")
        return b"<html>not a tile</html>", "text/html"

    cache = TileCache(tmp_path)
    result = prefetch(cache, *box_args(), 15, 19, upstream="http://127.0.0.1:9/{z}/{x}/{y}", opener=opener)
    # The upstream is dropped after five failures in a row, the rest is generated offline.
    assert len(calls) == tiles.UPSTREAM_MAX_CONSECUTIVE_FAILURES == result["failed"]
    assert result["upstream_aborted"] is True and result["fetched"] == 0
    assert result["generated"] == result["tiles"] == 52
    assert cache.find_raster(18, *tile_for(HOME[0], HOME[1], 18)) is None


def test_prefetch_survives_a_broken_http_answer(tmp_path):
    """A transfer cut short raises http.client.IncompleteRead, which is not an OSError."""

    def opener(url, timeout_s):
        raise http.client.IncompleteRead(b"half a tile")

    result = prefetch(TileCache(tmp_path), *box_args(), 15, 16, upstream="http://127.0.0.1:9/{z}/{x}/{y}", opener=opener)
    assert result["ok"] and result["failed"] > 0 and result["generated"] == result["tiles"]


def test_prefetch_stops_asking_the_upstream_after_its_time_budget(tmp_path):
    now = [0.0]

    def opener(url, timeout_s):
        now[0] += 100.0
        return PNG, "image/png"

    result = prefetch(
        TileCache(tmp_path), *box_args(), 15, 19, upstream="http://127.0.0.1:9/{z}/{x}/{y}", opener=opener, clock=lambda: now[0]
    )
    assert result["fetched"] == 2 and result["upstream_aborted"] is True
    assert result["generated"] == result["tiles"] - 2 and result["failed"] == 0


def test_url_opener_fetches_with_a_generic_user_agent():
    seen = {}

    class Handler(http.server.BaseHTTPRequestHandler):
        def do_GET(self):
            seen["agent"] = self.headers.get("User-Agent")
            seen["path"] = self.path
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
    try:
        template = "http://127.0.0.1:%d/{z}/{x}/{y}.png" % server.server_address[1]
        data, content_type = url_opener(upstream_url(template, 3, 4, 5), 5.0)
    finally:
        server.shutdown()
        server.server_close()
    assert data == PNG and content_type == "image/png"
    assert seen == {"agent": tiles.USER_AGENT, "path": "/3/4/5.png"}
    assert "x500" in tiles.USER_AGENT and "@" not in tiles.USER_AGENT


def test_url_opener_reports_a_dead_upstream_as_oserror():
    server = http.server.HTTPServer(("127.0.0.1", 0), http.server.BaseHTTPRequestHandler)
    port = server.server_address[1]
    server.server_close()
    with pytest.raises(OSError):
        url_opener("http://127.0.0.1:%d/1/0/0.png" % port, 2.0)


def test_extension_sniffing():
    sniff = tiles._sniff_extension
    assert sniff(PNG) == "png" and sniff(JPG) == "jpg"
    assert sniff(b"RIFF\x00\x00\x00\x00WEBPVP8 ") == "webp"
    assert sniff(b"\x00\x01\x02", "image/png; charset=binary") == "png"
    assert sniff(b"<html>", "text/html") is None and sniff(b"", "image/png") is None


def test_scale_bar_is_a_round_distance_that_fits():
    for z in range(0, MAX_ZOOM + 1):
        pixels, label = tiles._scale_bar(HOME[0], z)
        assert 0.0 < pixels <= 90.0
        value, unit = label.split(" ")
        # 1, 2 or 5 times a power of ten.
        assert unit in ("m", "km") and ("%e" % float(value))[0] in "125" and ("%e" % float(value))[2:8] == "000000"
        metres = float(value) * (1000.0 if unit == "km" else 1.0)
        assert pixels == pytest.approx(metres / ground_resolution_m(HOME[0], z))
    assert math.isclose(tiles._scale_bar(HOME[0], 18)[0], 20.0 / ground_resolution_m(HOME[0], 18))
