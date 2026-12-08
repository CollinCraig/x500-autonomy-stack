#!/usr/bin/env python3
"""Publication audit for the repository.

Checks, over every tracked file and every commit message:

- no em dash (U+2014) and no other non-ASCII character in text files
- no private data patterns: user home paths, e-mail addresses, private or
  carrier-grade NAT addresses, tailnet hostnames, phone numbers, key material
- no git remote configured and a clean working tree (skipped with --content-only)

Exit status is 0 only when every check passes.

    python scripts/audit_repo.py
    python scripts/audit_repo.py --content-only
"""

from __future__ import annotations

import argparse
import os
import re
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]

EM_DASH = chr(0x2014)
BINARY_SUFFIXES = {".png", ".jpg", ".jpeg", ".ico", ".hef", ".bin"}
SKIP_DIRS = {".git", ".venv", "venv", "sessions", "__pycache__", ".pytest_cache", ".sitl", "build", "dist"}

# Addresses that are fine to publish: loopback, wildcard bind, documentation.
ALLOWED_ADDRESSES = {"127.0.0.1", "0.0.0.0"}

PRIVATE_PATTERNS: list[tuple[str, re.Pattern[str]]] = [
    ("user home path", re.compile(r"(?:/home/|/Users/|[A-Za-z]:\\Users\\)[A-Za-z0-9._-]+")),
    ("e-mail address", re.compile(r"[A-Za-z0-9._%+-]+@[A-Za-z0-9-]+(?:\.[A-Za-z0-9-]+)*\.[A-Za-z]{2,}")),
    (
        "private network address",
        re.compile(
            r"(?<![\d.])(?:10\.\d{1,3}|192\.168|172\.(?:1[6-9]|2\d|3[01])|100\.(?:6[4-9]|[7-9]\d|1[01]\d|12[0-7]))"
            r"\.\d{1,3}\.\d{1,3}(?![\d.])"
        ),
    ),
    ("tailnet hostname", re.compile(r"[A-Za-z0-9-]+\.ts\.net\b")),
    ("phone number", re.compile(r"(?<![\d.])(?:\+?1[ .-])?\(?\d{3}\)?[ .-]\d{3}[ .-]\d{4}(?![\d.])")),
    ("private key block", re.compile(r"-----BEGIN [A-Z ]*PRIVATE KEY-----")),
    ("access token", re.compile(r"\b(?:ghp|gho|ghs|github_pat)_[A-Za-z0-9_]{20,}|\bAKIA[0-9A-Z]{16}\b|\bsk-[A-Za-z0-9_-]{20,}")),
]

# The home path placeholder used by the deployment guide is not private data.
ALLOWED_MATCHES = {"/home/x500"}


def git(*args: str) -> str:
    done = subprocess.run(["git", "-C", str(ROOT), *args], capture_output=True, text=True, encoding="utf-8")
    if done.returncode != 0:
        raise RuntimeError("git %s failed: %s" % (" ".join(args), done.stderr.strip()))
    return done.stdout


def tracked_files() -> list[Path]:
    return [ROOT / line for line in git("ls-files").splitlines() if line]


def tree_files(root: Path = ROOT) -> list[Path]:
    """Every file below the root except build, session and VCS directories."""
    found = []
    for folder, dirs, names in os.walk(root):
        dirs[:] = sorted(d for d in dirs if d not in SKIP_DIRS and not d.endswith(".egg-info"))
        found.extend(Path(folder) / name for name in sorted(names))
    return found


def scan_text(label: str, text: str) -> list[str]:
    """Return one finding per offending line of a text blob."""
    findings = []
    for number, line in enumerate(text.splitlines(), start=1):
        where = "%s:%d" % (label, number)
        if EM_DASH in line:
            findings.append("%s: em dash (U+2014)" % where)
        other = sorted({"U+%04X" % ord(ch) for ch in line if ord(ch) > 126 and ch != EM_DASH})
        if other:
            findings.append("%s: non-ASCII characters %s" % (where, ", ".join(other)))
        for name, pattern in PRIVATE_PATTERNS:
            for match in pattern.finditer(line):
                value = match.group(0)
                if value in ALLOWED_ADDRESSES or value in ALLOWED_MATCHES:
                    continue
                findings.append("%s: %s (%s)" % (where, name, value))
    return findings


def scan_files(paths: list[Path], root: Path = ROOT) -> tuple[list[str], int]:
    """Scan text files. Returns (findings, number of text files scanned)."""
    findings: list[str] = []
    scanned = 0
    for path in paths:
        if path.suffix.lower() in BINARY_SUFFIXES or not path.is_file():
            continue
        label = path.relative_to(root).as_posix()
        try:
            text = path.read_bytes().decode("utf-8")
        except UnicodeDecodeError:
            findings.append("%s: not valid UTF-8" % label)
            continue
        scanned += 1
        findings.extend(scan_text(label, text))
    return findings, scanned


def scan_commit_messages() -> tuple[list[str], int]:
    log = git("log", "--format=%H%x00%an <%ae>%x00%B%x01")
    findings: list[str] = []
    count = 0
    for entry in log.split("\x01"):
        entry = entry.strip("\n")
        if not entry:
            continue
        sha, _author, body = entry.split("\x00", 2)
        count += 1
        findings.extend(scan_text("commit %s" % sha[:7], body))
    return findings, count


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--content-only", action="store_true", help="skip the remote and clean-tree checks")
    args = parser.parse_args(argv)

    results: list[tuple[str, bool, str]] = []
    files = tracked_files()
    file_findings, scanned = scan_files(files)
    em_files = sum(1 for f in file_findings if "em dash" in f)
    results.append(("em dashes in tracked files", em_files == 0, "%d in %d text files" % (em_files, scanned)))
    non_ascii = sum(1 for f in file_findings if "non-ASCII" in f)
    results.append(("non-ASCII lines in tracked files", non_ascii == 0, str(non_ascii)))
    private = [f for f in file_findings if "em dash" not in f and "non-ASCII" not in f]
    results.append(("private data patterns in tracked files", not private, str(len(private))))

    commit_findings, commits = scan_commit_messages()
    results.append(("commit messages clean", not commit_findings, "%d findings in %d commits" % (len(commit_findings), commits)))

    if not args.content_only:
        remotes = git("remote", "-v").strip()
        results.append(("no git remote", remotes == "", remotes or "none"))
        status = git("status", "--porcelain").strip()
        results.append(("working tree clean", status == "", "%d entries" % len(status.splitlines())))

    for finding in file_findings + commit_findings:
        print("FINDING  " + finding)
    for name, ok, detail in results:
        print("%-4s  %-40s %s" % ("PASS" if ok else "FAIL", name, detail))
    return 0 if all(ok for _, ok, _ in results) else 1


if __name__ == "__main__":
    sys.exit(main())
