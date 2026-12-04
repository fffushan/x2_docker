#!/usr/bin/env python3
"""Export the controller's joint limits to the JSON that `joint_step_test.py` reads.

WHY A COPY.  `robot_model.h` is the table the controller clamps to (`limits.source: robot_model`),
but a release ships binaries and config only: headers are not installed.  The step tool runs on the
robot from a bare directory, so it needs the numbers in a data file it can read with the standard
library.  This script generates that file from the header, and `tools/tests/test_joint_step_test.py`
compares the two, so the copy cannot drift without a test failing.

    python3 tools/export_joint_limits.py            # writes tools/joint_limits.json
    python3 tools/export_joint_limits.py --check     # fails if the file is stale
"""
from __future__ import annotations

import argparse
import json
import re
import sys
from pathlib import Path

#: `{"name", lower, upper, velocity_deg_s, effort}`.  Only the position pair is used here.
ENTRY = re.compile(r'\{"([a-z0-9_]+_joint)",\s*(-?[\d.]+),\s*(-?[\d.]+)')


def parse_header(path: Path) -> dict:
    text = path.read_text()
    limits = {}
    for match in ENTRY.finditer(text):
        name, lower, upper = match.group(1), float(match.group(2)), float(match.group(3))
        limits[name] = [min(lower, upper), max(lower, upper)]
    if not limits:
        raise SystemExit("no joint entries found in %s" % path)
    return dict(sorted(limits.items()))


def build(header: Path) -> dict:
    return {
        "source": "x2_controller/x2_rl_deploy_controller/include/x2_rl_deploy_controller/"
                  "robot_model.h",
        "why": "this is the table the controller clamps to (config limits.source: robot_model); "
               "a release ships no headers, so the step tool carries a copy",
        "units": "radians, [lower, upper]",
        "generated_by": "tools/export_joint_limits.py",
        "limits_rad": parse_header(header),
    }


def render(payload: dict) -> str:
    """One joint per line: readable in a diff, and the file is checked into the repository."""
    head = {k: v for k, v in payload.items() if k != "limits_rad"}
    lines = [json.dumps(head, indent=1)[:-2] + ",",
             ' "limits_rad": {']
    items = list(payload["limits_rad"].items())
    for index, (name, pair) in enumerate(items):
        comma = "," if index + 1 < len(items) else ""
        lines.append('  %s: [%.6f, %.6f]%s' % (json.dumps(name), pair[0], pair[1], comma))
    lines.append(" }")
    lines.append("}")
    return "\n".join(lines) + "\n"


def main() -> int:
    root = Path(__file__).resolve().parents[1]
    default_header = root / "x2_controller/x2_rl_deploy_controller/include/x2_rl_deploy_controller" \
                            "/robot_model.h"
    out_default = root / "tools/joint_limits.json"
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--header", type=Path, default=default_header)
    ap.add_argument("--out", type=Path, default=out_default)
    ap.add_argument("--check", action="store_true", help="compare, do not write")
    args = ap.parse_args()

    payload = build(args.header)
    text = render(payload)
    if args.check:
        if not args.out.exists():
            print("missing %s" % args.out)
            return 1
        if args.out.read_text() != text:
            print("%s is stale against %s" % (args.out, args.header))
            return 1
        print("%s matches %s (%d joints)" % (args.out.name, args.header.name,
                                             len(payload["limits_rad"])))
        return 0
    args.out.write_text(text)
    print("wrote %s: %d joints" % (args.out, len(payload["limits_rad"])))
    return 0


if __name__ == "__main__":
    sys.exit(main())
