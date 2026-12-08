"""Publication hygiene: the working tree must pass the content audit."""

import importlib.util
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]


@pytest.fixture(scope="module")
def audit():
    spec = importlib.util.spec_from_file_location("audit_repo", ROOT / "scripts" / "audit_repo.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_source_tree_has_no_em_dash_non_ascii_or_private_data(audit):
    findings, scanned = audit.scan_files(audit.tree_files(ROOT), ROOT)
    assert scanned > 50
    assert findings == []


@pytest.mark.parametrize(
    "line, expected",
    [
        ("range " + chr(0x2014) + " 12 m", "em dash"),
        ("angle 110" + chr(0xB0), "non-ASCII"),
        ("cd /home/" + "pilot/ardupilot", "user home path"),
        ("mail " + "someone" + "@" + "example.org", "e-mail address"),
        ("udpout:192.168." + "4.1:14550", "private network address"),
        ("ssh 100.101." + "102.103", "private network address"),
        ("host pi5.tail1234" + ".ts.net", "tailnet hostname"),
        ("call 555-" + "867-5309", "phone number"),
    ],
)
def test_scanner_flags_each_pattern(audit, line, expected):
    findings = audit.scan_text("sample", line)
    assert len(findings) == 1 and expected in findings[0]


@pytest.mark.parametrize(
    "line",
    [
        "udpin:127.0.0.1:14551",
        "--host 0.0.0.0 --port 8080",
        "--home -35.363261,149.165230,584,0",
        "WorkingDirectory=/var/lib/x500",
        "ArduCopter V4.8.0-dev (44d4d68b)",
        "version 2.0.0, range 0.08 to 12.0 m",
    ],
)
def test_scanner_accepts_public_content(audit, line):
    assert audit.scan_text("sample", line) == []
