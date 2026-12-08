"""Structure of the four-tab field console (FLY, PLAN, SYSTEM, LOGS).

These tests read the static files of the console and check them without a
browser: the tabs and their panels, the element ids every script refers to,
the labels the operator relies on, the slide-to-confirm controls, the touch
target sizes, the offline rules and the service worker shell list.
"""

import json
import re
import shutil
import subprocess
from html.parser import HTMLParser

import pytest

from x500_companion.console.server import COMMANDS, STATIC_DIR, create_app

SCRIPTS = ["map.js", "app.js", "plan.js", "system.js", "logs.js"]
TABS = ["fly", "plan", "system", "logs"]
RC_LABELS = ["Roll", "Pitch", "Throttle", "Yaw", "Flight Mode", "Kill Switch / E-Stop", "Aux1", "Aux2"]
HEALTH_CARDS = {
    "duration": "Duration",
    "max_alt": "Max AGL",
    "distance": "Distance",
    "vibration": "Vib RMS",
    "battery": "Battery Min V / Sag",
    "ekf": "EKF Peak",
    "landing": "Landing Error",
}
# Slide-to-confirm control -> console command it sends.
SLIDES = {
    "arm": "arm",
    "takeoff": "guided_takeoff",
    "mission": "mission_start",
    "safe_land": "safe_land",
    "gps_kill": "gps_kill",
    "rtl": "rtl",
    "plan_mission": "mission_start",
}
# Classes of the controls an operator presses with a finger.
TOUCH_CLASSES = ["btn", "tab", "chip-btn", "slide", "plan-item", "log-item", "health-card", "spark-svg"]
VOID_TAGS = {"area", "base", "br", "col", "embed", "hr", "img", "input", "link", "meta", "source", "track", "wbr"}
FORBIDDEN = ("http://", "https://", "//cdn", "googleapis", "gstatic", "unpkg", "jsdelivr", "cloudflare", "@import", "@font-face")


class Node:
    def __init__(self, tag, attrs, parent):
        self.tag = tag
        self.attrs = dict(attrs)
        self.parent = parent
        self.children = []
        self.text = ""

    @property
    def classes(self):
        return (self.attrs.get("class") or "").split()

    def walk(self):
        yield self
        for child in self.children:
            yield from child.walk()

    def all_text(self):
        return " ".join((self.text + " " + " ".join(child.all_text() for child in self.children)).split())

    def ancestors(self):
        node = self.parent
        while node is not None:
            yield node
            node = node.parent


class Tree(HTMLParser):
    def __init__(self):
        super().__init__(convert_charrefs=True)
        self.root = Node("#root", [], None)
        self.current = self.root

    def handle_starttag(self, tag, attrs):
        node = Node(tag, attrs, self.current)
        self.current.children.append(node)
        if tag not in VOID_TAGS:
            self.current = node

    def handle_endtag(self, tag):
        node = self.current
        while node is not None and node.tag != tag:
            node = node.parent
        if node is not None and node.parent is not None:
            self.current = node.parent

    def handle_data(self, data):
        self.current.text += data


def read(name):
    return (STATIC_DIR / name).read_text(encoding="ascii")


@pytest.fixture(scope="module")
def html():
    return read("index.html")


@pytest.fixture(scope="module")
def page(html):
    tree = Tree()
    tree.feed(html)
    return tree.root


@pytest.fixture(scope="module")
def scripts():
    return {name: read(name) for name in SCRIPTS}


@pytest.fixture(scope="module")
def css():
    return re.sub(r"/\*.*?\*/", "", read("app.css"), flags=re.S)


def by_id(page, element_id):
    found = [node for node in page.walk() if node.attrs.get("id") == element_id]
    assert len(found) == 1, "%s: %d elements" % (element_id, len(found))
    return found[0]


def with_class(page, name):
    return [node for node in page.walk() if name in node.classes]


def css_rules(css):
    """(selector, body) of every rule, the rules inside media queries included."""
    rules = []
    for selectors, body in re.findall(r"([^{}]+)\{([^{}]*)\}", css):
        for selector in selectors.split(","):
            rules.append((" ".join(selector.split()), body))
    return rules


def subject_classes(selector):
    """Classes of the element a selector styles (its last compound selector)."""
    last = selector.split(" ")[-1] if selector else ""
    if "::" in last:
        return []
    return re.findall(r"\.([A-Za-z0-9_-]+)", last.split(":")[0])


# Tabs and panels -----------------------------------------------------------


def test_four_tabs_and_their_panels(page):
    tabs = with_class(page, "tab")
    assert [tab.attrs.get("data-tab") for tab in tabs] == TABS
    assert [tab.all_text() for tab in tabs] == ["FLY", "PLAN", "SYSTEM", "LOGS"]
    assert [tab.attrs.get("aria-selected") for tab in tabs] == ["true", "false", "false", "false"]
    for tab in tabs:
        assert tab.tag == "button" and tab.attrs.get("role") == "tab"
    panels = with_class(page, "panel")
    assert [panel.attrs.get("data-panel") for panel in panels] == TABS
    for name, tab, panel in zip(TABS, tabs, panels):
        assert tab.attrs["id"] == "tab" + name.capitalize()
        assert panel.attrs["id"] == "panel" + name.capitalize()
        assert panel.attrs.get("role") == "tabpanel" and panel.attrs.get("aria-labelledby") == tab.attrs["id"]
        # Only the FLY panel is visible when the page opens.
        assert ("hidden" in panel.classes) == (name != "fly")


def test_top_bar_is_outside_the_panels_and_always_reachable(page):
    panels = with_class(page, "panel")
    for element_id in ("tabs", "linkBadge", "modeBadge", "armedBadge", "autonomyPill", "btnHold", "telemetryStrip",
                       "tmBattV", "tmBattPct", "tmBattProfile", "tmGps", "tmFix", "navValue", "tmAgl", "tmGs", "btnEngage"):
        node = by_id(page, element_id)
        assert not any(ancestor in panels for ancestor in node.ancestors()), element_id
    hold = by_id(page, "btnHold")
    assert hold.tag == "button" and hold.attrs.get("data-cmd") == "hold"
    assert "HOLD" in hold.all_text() and "ABORT" in hold.all_text()
    engage = by_id(page, "btnEngage")
    assert engage.tag == "button" and engage.attrs.get("data-cmd") == "engage" and engage.all_text() == "RE-ENGAGE"


def test_each_tab_holds_its_main_controls(page):
    expected = {
        "panelFly": ["flyMap", "video", "overlay", "pfd", "flyPop", "flyAlt", "btnFlyGo", "btnSwap", "btnPfd", "btnFollow",
                     "btnZoomIn", "btnZoomOut", "btnOrbit", "btnInject", "modeSelect", "timeline"],
        "panelPlan": ["planMap", "planList", "planEditor", "edCommand", "btnPlanUpload", "btnPlanDownload", "btnPlanClear",
                      "btnPlanImport", "btnPlanExport", "planFile", "btnSurveyBox", "btnSurveyGen", "surveySpacing",
                      "surveyAngle", "surveyAlt", "sumItems", "sumDist", "sumLipo", "sumLiion", "sumFence", "sumMsg"],
        "panelSystem": ["preflightList", "rcBars", "rcKill", "paramSearch", "btnParamAll", "btnParamDiff", "paramProfile",
                        "btnParamRefresh", "paramLock", "paramMsg", "paramTable", "stList", "stFilter", "btnStClear", "radar"],
        "panelLogs": ["logList", "btnLogsRefresh", "btnLogDemo", "logCards", "logSparks", "sparkAlt", "sparkBatt", "sparkEkf",
                      "sparkVib", "logMap", "btnLogPlay", "btnSpeed1", "btnSpeed2", "btnSpeed5", "logScrub"],
    }
    for panel_id, ids in expected.items():
        panel = by_id(page, panel_id)
        inside = {node.attrs.get("id") for node in panel.walk()}
        for element_id in ids:
            assert element_id in inside, "%s is not in %s" % (element_id, panel_id)


def test_element_ids_are_unique(page):
    ids = [node.attrs["id"] for node in page.walk() if "id" in node.attrs]
    assert len(ids) > 150
    assert sorted(ids) == sorted(set(ids))


def test_scripts_only_reference_elements_that_exist(page, html, scripts):
    ids = {node.attrs["id"] for node in page.walk() if "id" in node.attrs}
    total = 0
    for name, script in scripts.items():
        referenced = set(re.findall(r"\$\('([A-Za-z0-9_]+)'\)", script))
        referenced |= set(re.findall(r"setText\('([A-Za-z0-9_]+)'", script))
        referenced |= set(re.findall(r"getElementById\('([A-Za-z0-9_]+)'\)", script))
        total += len(referenced)
        for element_id in sorted(referenced):
            assert element_id in ids, "%s refers to #%s" % (name, element_id)
        for selector_id in re.findall(r"querySelector(?:All)?\('#([A-Za-z0-9_]+)", script):
            assert selector_id in ids, "%s selects #%s" % (name, selector_id)
    assert total > 150
    # Every tab script is used by the page, in dependency order.
    order = re.findall(r'<script src="/static/([a-z]+\.js)"></script>', html)
    assert order == SCRIPTS


def test_scripts_only_send_known_commands(page, scripts):
    for node in page.walk():
        if "data-cmd" in node.attrs:
            assert node.attrs["data-cmd"] in COMMANDS, node.attrs["data-cmd"]
    for name, script in scripts.items():
        for command in re.findall(r"(?:runCommand|send)\('([a-z_]+)'", script):
            assert command in COMMANDS, "%s sends %s" % (name, command)
    assert "set_battery_profile" in scripts["system.js"] and "set_mode" in scripts["app.js"]


def test_scripts_only_call_routes_the_server_has(stack, scripts):
    routes = [getattr(route, "path", "") for route in create_app(stack.orch).routes]
    patterns = [re.compile("^" + re.sub(r"\{[^}]+\}", "[^/]+", path) + "$") for path in routes if path.startswith("/api/")]
    assert len(patterns) > 25
    used = set()
    for script in scripts.values():
        used |= set(re.findall(r"'(/api/[a-z_/]*)", script))
    assert len(used) >= 18
    for path in sorted(used):
        # A path that ends with a slash is completed by the script with an id.
        probe = path + "x" if path.endswith("/") else path
        if path == "/api/tiles/":
            probe = "/api/tiles/1/2/3"
        assert any(pattern.match(probe) for pattern in patterns), path


def test_scripts_are_valid_javascript():
    node = shutil.which("node")
    if node is None:
        pytest.skip("node is not installed")
    for name in SCRIPTS + ["sw.js"]:
        result = subprocess.run([node, "--check", str(STATIC_DIR / name)], capture_output=True, text=True, timeout=60)
        assert result.returncode == 0, "%s: %s" % (name, result.stderr[-600:])


# Labels ----------------------------------------------------------------------


def test_rc_bar_graph_has_eight_labelled_channels(page, scripts):
    rows = with_class(page, "rc-row")
    assert [row.attrs.get("data-ch") for row in rows] == [str(n) for n in range(1, 9)]
    labels = [[child.all_text() for child in row.children if "rc-name" in child.classes][0] for row in rows]
    assert labels == RC_LABELS
    for row in rows:
        assert [child for child in row.walk() if "rc-fill" in child.classes]
        assert [child for child in row.walk() if "rc-pwm" in child.classes]
    card = by_id(page, "rcCard").all_text()
    assert "SAFE" in card and "KILL ACTIVE" in card
    system = scripts["system.js"]
    assert "'SAFE'" in system and "'KILL ACTIVE'" in system and "Kill Switch / E-Stop" in system


def test_health_cards_cover_every_post_flight_check(page, scripts):
    cards = with_class(page, "health-card")
    assert [card.attrs.get("data-check") for card in cards] == list(HEALTH_CARDS)
    for card in cards:
        title = [child.all_text() for child in card.children if "hc-title" in child.classes]
        assert title == [HEALTH_CARDS[card.attrs["data-check"]]]
        assert [child for child in card.children if "hc-value" in child.classes]
        assert [child for child in card.children if "hc-status" in child.classes]
    logs = scripts["logs.js"]
    for status in ("PASS", "WARN", "FAIL"):
        assert status in logs
    assert "hc-value" in logs and "hc-status" in logs
    for series, element in (("alt_m", "sparkAlt"), ("batt_v", "sparkBatt"), ("ekf_var", "sparkEkf"), ("vib_rms", "sparkVib")):
        spark = by_id(page, element)
        assert spark.tag == "svg" and spark.parent.attrs.get("data-series") == series
        assert "'%s'" % series in logs


def test_plan_summary_shows_the_geofence_verdict(page, scripts):
    plan = scripts["plan.js"]
    assert "GEOFENCE PASS" in plan and "GEOFENCE VIOLATION" in plan
    assert "violating_seqs" in plan and "/api/mission/validate" in plan
    assert "battery_zeee_lipo" in plan and "battery_auline_liion" in plan
    summary = by_id(page, "planSummary").all_text()
    for label in ("ITEMS", "DISTANCE", "LIPO TIME", "LI-ION TIME", "GEOFENCE", "START MISSION"):
        assert label in summary, label
    commands = [option.attrs.get("value") for option in by_id(page, "edCommand").children if option.tag == "option"]
    assert commands == ["TAKEOFF", "WAYPOINT", "LOITER_TURNS", "LOITER_TIME", "ROI", "DO_CHANGE_SPEED", "RTL", "LAND"]
    assert ".waypoints" in by_id(page, "planFile").attrs.get("accept", "")
    assert "USE DEFAULT TEST BOX" in by_id(page, "btnSurveyBox").all_text()


def test_parameter_inspector_controls(page, scripts):
    profiles = [option.attrs.get("value") for option in by_id(page, "paramProfile").children if option.tag == "option"]
    assert profiles == ["battery_zeee_lipo", "battery_auline_liion"]
    assert by_id(page, "btnParamAll").all_text() == "ALL"
    assert by_id(page, "btnParamDiff").all_text() == "PROFILE DIFF ONLY"
    lock = by_id(page, "paramLock")
    assert "ARMED" in lock.all_text() and "LOCKED" in lock.all_text() and "hidden" in lock.classes
    system = scripts["system.js"]
    for text in ("/api/params/set", "/api/params/refresh", "diff_only", "PROTECTED", "errorText", "data-diff"):
        assert text in system, text
    filters = [option.attrs.get("value") for option in by_id(page, "stFilter").children if option.tag == "option"]
    assert filters == ["7", "5", "4", "3"]


# Slide to confirm ------------------------------------------------------------


def test_slide_to_confirm_controls(page, scripts):
    slides = {node.attrs.get("data-slide"): node for node in with_class(page, "slide")}
    assert set(slides) == set(SLIDES)
    for name, command in SLIDES.items():
        slide = slides[name]
        assert slide.attrs.get("data-cmd") == command and command in COMMANDS
        # Reachable with a keyboard and announced as a control.
        assert slide.attrs.get("role") == "button" and slide.attrs.get("tabindex") == "0"
        assert slide.attrs.get("aria-label", "").startswith("Slide to confirm ")
        parts = [child.classes[0] for child in slide.children if child.classes]
        assert parts == ["slide-fill", "slide-label", "slide-thumb"]
    labels = {name: [c.all_text() for c in slides[name].children if "slide-label" in c.classes][0] for name in SLIDES}
    assert labels == {
        "arm": "ARM", "takeoff": "TAKEOFF", "mission": "START MISSION", "safe_land": "SAFE LAND",
        "gps_kill": "GPS-KILL TEST", "rtl": "RTL", "plan_mission": "START MISSION",
    }
    # A guarded command is never also a one-tap button.
    for node in page.walk():
        if node.tag == "button" and "data-cmd" in node.attrs:
            assert node.attrs["data-cmd"] not in SLIDES.values(), node.attrs["data-cmd"]


def test_slide_to_confirm_has_pointer_keyboard_and_test_hook(scripts):
    app = scripts["app.js"]
    for event in ("pointerdown", "pointermove", "pointerup", "pointercancel", "keydown"):
        assert "el.addEventListener('%s'" % event in app, event
    assert "event.key === 'Enter'" in app and "aria-disabled" in app
    # The documented hook: window.x500.confirmSlide('arm').
    assert "window.x500 = {" in app
    assert re.search(r"confirmSlide:\s*confirmSlide", app) and "function confirmSlide(name)" in app
    assert re.search(r"setTab:\s*setTab", app) and "window.x500.confirmSlide('arm')" in app
    # The other tabs publish their hooks on the same object.
    assert "X.plan = {" in scripts["plan.js"] and "surveyDefaultBox" in scripts["plan.js"]
    assert "X.system = {" in scripts["system.js"] and "X.logs = {" in scripts["logs.js"]


# Touch targets ---------------------------------------------------------------


def test_touch_classes_are_at_least_44_px(css):
    rules = css_rules(css)
    for name in TOUCH_CLASSES:
        sizes = []
        for selector, body in rules:
            if selector == "." + name:
                sizes += [int(v) for v in re.findall(r"(?<![\w-])min-height:\s*(\d+)px", body)]
        assert sizes and min(sizes) >= 44, "%s: %s" % (name, sizes)
    # No rule, media queries included, makes a pressed control smaller.
    checked = 0
    for selector, body in rules:
        classes = subject_classes(selector)
        if not any(cls in TOUCH_CLASSES or cls.startswith("btn-") for cls in classes):
            continue
        for value in re.findall(r"(?<![\w-])(?:min-)?height:\s*(\d+)px", body):
            checked += 1
            assert int(value) >= 44, "%s: %s px" % (selector, value)
    assert checked >= 15
    assert re.search(r"\.btn\s*\{[^}]*min-width:\s*44px", css)
    assert re.search(r"\.tab\s*\{[^}]*min-width:\s*\d\d+px", css)


def test_form_controls_are_at_least_44_px(page, css):
    rules = css_rules(css)
    for selector in (".field input", ".field select"):
        sizes = [int(v) for s, body in rules if s == selector for v in re.findall(r"min-height:\s*(\d+)px", body)]
        assert sizes and min(sizes) >= 44, selector
    scrub = [int(v) for s, body in rules if s == ".scrub" for v in re.findall(r"(?<![\w-])height:\s*(\d+)px", body)]
    assert scrub and min(scrub) >= 44
    for node in page.walk():
        if node.tag not in ("input", "select"):
            continue
        if node.attrs.get("type") == "file":
            assert "hidden" in node.classes        # opened by the IMPORT button
        elif node.attrs.get("type") == "range":
            assert "scrub" in node.classes
        else:
            assert any(a.tag == "label" and "field" in a.classes for a in node.ancestors()), node.attrs.get("id")


def test_every_button_uses_a_touch_class(page, scripts):
    buttons = [node for node in page.walk() if node.tag == "button"]
    assert len(buttons) > 45
    for button in buttons:
        assert {"btn", "tab", "chip-btn"} & set(button.classes), button.attrs.get("id")
        assert button.attrs.get("type") == "button", button.attrs.get("id")
    for node in page.walk():
        if node.attrs.get("role") == "button":
            assert "slide" in node.classes
    # Buttons and rows built by the scripts use the same classes.
    for name, script in scripts.items():
        for classes in re.findall(r'<button class="([^"]+)"', script):
            assert "btn" in classes.split(), "%s: %s" % (name, classes)
    assert 'class="plan-item"' in scripts["plan.js"] and 'class="log-item"' in scripts["logs.js"]


def test_layout_supports_landscape_and_portrait(css, html):
    assert "env(safe-area-inset-top)" in css and "env(safe-area-inset-bottom)" in css
    portrait = re.search(r"@media \(orientation: portrait\)[^{]*\{(.*?)\n\}", css, flags=re.S)
    assert portrait
    for panel in (".panel-fly", ".panel-plan", ".panel-system", ".panel-logs"):
        assert panel in css and panel in portrait.group(1), panel
    assert "viewport-fit=cover" in html and "user-scalable=no" in html


# Offline rules -----------------------------------------------------------------


def static_files():
    return sorted(path for path in STATIC_DIR.rglob("*") if path.is_file())


def test_static_text_files_are_ascii_lf_and_offline():
    files = static_files()
    assert len(files) >= 13
    for path in files:
        if path.suffix == ".png":
            continue
        data = path.read_bytes()
        assert data, path.name
        assert all(byte < 128 for byte in data), "%s has non-ASCII characters" % path.name
        assert b"\r" not in data, "%s has CR line endings" % path.name
        assert data.endswith(b"\n"), "%s does not end with a newline" % path.name
        text = data.decode("ascii")
        for marker in FORBIDDEN:
            assert marker not in text, "%s contains %s" % (path.name, marker)
        assert "\t" not in text, "%s contains tabs" % path.name


def test_service_worker_shell_lists_every_static_file(html):
    script = read("sw.js")
    shell = re.findall(r"'(/[^']*)'", script.split("];")[0])
    assert len(shell) == len(set(shell))
    expected = set()
    for path in static_files():
        relative = path.relative_to(STATIC_DIR).as_posix()
        if relative == "sw.js":
            continue
        expected.add({"index.html": "/", "manifest.webmanifest": "/manifest.webmanifest"}.get(relative, "/static/" + relative))
    assert set(shell) == expected
    for reference in re.findall(r'(?<![\w-])(?:href|src)="([^"]+)"', html):
        assert reference in shell, reference
    assert re.search(r"var CACHE = 'x500-console-v\d+';", script)
    for live in ("/api/", "/video.mjpg", "/ws"):
        assert live in script


def test_manifest_is_valid_json_with_local_icons():
    manifest = json.loads(read("manifest.webmanifest"))
    assert manifest["display"] == "standalone" and manifest["start_url"] == "/" and manifest["scope"] == "/"
    assert manifest["name"] and manifest["short_name"]
    assert manifest["theme_color"] == manifest["background_color"]
    assert len(manifest["icons"]) >= 4
    for icon in manifest["icons"]:
        assert icon["src"].startswith("/static/icons/")
        assert (STATIC_DIR / icon["src"][len("/static/"):]).is_file(), icon["src"]


def test_svg_is_built_without_a_namespace_url(scripts):
    # The namespace string of createElementNS is an absolute URL, which the
    # offline rule forbids. Charts are written as markup into inline svg tags.
    for name, script in scripts.items():
        assert "createElementNS" not in script, name
    assert "innerHTML" in scripts["logs.js"] and "<polyline" in scripts["logs.js"]
