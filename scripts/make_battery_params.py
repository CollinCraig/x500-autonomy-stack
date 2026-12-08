#!/usr/bin/env python3
"""Write params/battery_*.param from src/x500_companion/battery_profiles.py.

    python scripts/make_battery_params.py          write the files
    python scripts/make_battery_params.py --check  exit 1 if a file is out of date

The battery profiles in the companion are the single source of the values. The
parameter inspector diffs the live vehicle against the same profiles, so the
files that are loaded in Mission Planner and the console can never disagree.
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from x500_companion.battery_profiles import PROFILES, param_file_text  # noqa: E402


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--check", action="store_true", help="do not write, exit 1 if a file differs")
    parser.add_argument("--out", metavar="DIR", default=str(ROOT / "params"), help="output folder")
    args = parser.parse_args(argv)
    out = Path(args.out)
    stale = 0
    for name in sorted(PROFILES):
        path = out / ("%s.param" % name)
        text = param_file_text(PROFILES[name])
        current = path.read_text(encoding="ascii") if path.exists() else None
        if current == text:
            print("up to date: %s" % path.name)
            continue
        stale += 1
        if args.check:
            print("out of date: %s" % path.name)
        else:
            path.write_bytes(text.encode("ascii"))
            print("wrote: %s" % path.name)
    return 1 if args.check and stale else 0


if __name__ == "__main__":
    raise SystemExit(main())
