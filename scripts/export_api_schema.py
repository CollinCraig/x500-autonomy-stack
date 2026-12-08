#!/usr/bin/env python3
"""Write docs/ipad-api-schema.json: OpenAPI 3.1 plus the WebSocket message schema.

    python scripts/export_api_schema.py          write the file
    python scripts/export_api_schema.py --check  exit 1 if the file is out of date

The document is generated from the running application and a snapshot of the
bench vehicle (see src/x500_companion/console/schema.py).
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from x500_companion.console.schema import SCHEMA_FILE, build_document  # noqa: E402


def render() -> str:
    return json.dumps(build_document(), indent=2, sort_keys=True, ensure_ascii=True) + "\n"


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--check", action="store_true", help="do not write, exit 1 if the file differs")
    args = parser.parse_args(argv)
    path = ROOT / SCHEMA_FILE
    text = render()
    current = path.read_text(encoding="ascii") if path.exists() else None
    if current == text:
        print("up to date: %s" % SCHEMA_FILE)
        return 0
    if args.check:
        print("out of date: %s" % SCHEMA_FILE)
        return 1
    path.write_bytes(text.encode("ascii"))
    print("wrote: %s (%d bytes)" % (SCHEMA_FILE, len(text)))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
