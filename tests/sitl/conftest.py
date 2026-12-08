"""Fixtures for the live ArduCopter SITL suite."""

from __future__ import annotations

import json
import os
import time
from pathlib import Path

import pytest

from sitl_harness import ROOT, SitlRig, ardupilot_home

RESULTS: dict[str, dict] = {}
OUTCOMES: dict[str, str] = {}
META: dict[str, str] = {}


def pytest_collection_modifyitems(config, items):
    if ardupilot_home() is not None:
        return
    skip = pytest.mark.skip(reason="ARDUPILOT_HOME is not set to an ArduPilot tree with build/sitl/bin/arducopter")
    for item in items:
        if "sitl" in item.keywords:
            item.add_marker(skip)


@pytest.hookimpl(hookwrapper=True)
def pytest_runtest_makereport(item, call):
    outcome = yield
    report = outcome.get_result()
    if "sitl" not in item.keywords:
        return
    if report.when == "call" or (report.when == "setup" and report.outcome != "passed"):
        OUTCOMES[item.name] = report.outcome
    if report.when == "call" and report.failed:
        # Keep the evidence: pytest's temporary directories are rotated away.
        rig = getattr(item, "funcargs", {}).get("rig")
        folder = ROOT / "sessions" / "sitl-failures"
        folder.mkdir(parents=True, exist_ok=True)
        stamp = time.strftime("%Y%m%dT%H%M%SZ", time.gmtime())
        text = report.longreprtext + "\n\n" + (rig.failure_report() if rig is not None else "no rig")
        (folder / ("%s-%s.txt" % (stamp, item.name))).write_text(text, encoding="utf-8", errors="replace")


@pytest.fixture()
def rig(tmp_path):
    sitl_rig = SitlRig(tmp_path)
    if "firmware" not in META:
        META["firmware"] = sitl_rig.firmware_banner()
    try:
        yield sitl_rig
    finally:
        sitl_rig.close()


@pytest.fixture()
def record(request):
    """Store measured values for docs/sitl-verification-summary.json."""

    def _record(metrics: dict) -> None:
        RESULTS[request.node.name] = metrics

    return _record


def pytest_sessionfinish(session, exitstatus):
    if not OUTCOMES:
        return
    summary = {
        "generated_utc": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
        "simulator": {
            "firmware": META.get("firmware", ""),
            "vehicle_model": "stock ArduCopter SITL quad-X (--model x), not a tuned X500 model",
            "parameters": "Tools/autotest/default_params/copter.parm + params/sitl_x500_autonomy.parm",
            "speedup": 1,
            "camera": "synthetic OV9281 rendered from SIM_STATE ground truth",
            "range_profile": "simulated rangefinder plus companion-side overlay for injected obstacles",
        },
        "tests": {
            name: {"outcome": OUTCOMES[name], "metrics": RESULTS.get(name, {})} for name in sorted(OUTCOMES)
        },
        "passed": sum(1 for v in OUTCOMES.values() if v == "passed"),
        "failed": sum(1 for v in OUTCOMES.values() if v == "failed"),
        "skipped": sum(1 for v in OUTCOMES.values() if v == "skipped"),
    }
    target = os.environ.get("X500_SITL_SUMMARY")
    path = Path(target) if target else ROOT / "sessions" / "sitl-verification-summary.json"
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(summary, indent=2) + "\n", encoding="ascii")
    print("\nSITL summary written to %s" % path)
