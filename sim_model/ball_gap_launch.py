#!/usr/bin/env python3
"""Re-bake the tennis overlay for a different ball height, without touching the source.

The ball is a body in a generated MuJoCo model, so its start position is fixed when the model is
built.  This makes it a launch-time choice instead: it copies the overlay, rewrites the ball
position for the gap you ask for, and prints the path to pass as the simulator's robot directory.

    python3 ball_gap_launch.py --gap-mm 20
    python3 ball_gap_launch.py --gap-mm -4.6 --dest /work/x2_docker/sim_model/x2tennis_launch

`--gap-mm` is the distance from the ball's lowest point to the bed's top surface, measured along
the bed normal at the pose the rehearsal settles into.  It is a **gap**, not a height: a positive
number drops the ball onto the plate, a negative one starts it inside the plate.  The plate is
tilted 16.3 deg at that pose, so 1 mm of gap is 0.96 mm of vertical travel.

`start_harness.sh --ball-gap-mm N` calls this and points the simulator at the copy, so a normal
rehearsal needs neither this file nor `build_overlay.py`.

The numbers come from the comment `build_overlay.py` writes above the ball body, so the settled
plate pose has one source.  This script needs no MuJoCo and no onnxruntime.
"""
from __future__ import annotations

import argparse
import re
import shutil
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
DEFAULT_SOURCE = HERE / "x2tennis_suspended"
DEFAULT_DEST = HERE / "x2tennis_launch"
# Host path prefix -> the path the simulator container sees.  /work/x2_docker is the repository's
# bind mount inside the container, so the launch overlay is visible at the same relative place.
CONTAINER_ROOT = "/work/x2_docker/sim_model"

BAKE = re.compile(
    r'<!-- tennis overlay: ball baked at gap_mm=([-\d.]+) '
    r'settled_plate="([-\d.]+) ([-\d.]+) ([-\d.]+)" '
    r'bed_normal="([-\d.]+) ([-\d.]+) ([-\d.]+)" '
    r'radius=([-\d.]+) pos="([-\d.]+) ([-\d.]+) ([-\d.]+)" -->'
)
BALL_BODY = re.compile(r'(<body name="ball" pos=")([-\d.eE ]+)(" quat=")')


def read_bake(x2_xml: Path):
    text = x2_xml.read_text()
    match = BAKE.search(text)
    if match is None:
        raise SystemExit(
            f"{x2_xml}: no bake comment. Rebuild with build_overlay.py, or this overlay was built "
            "by an older version that did not record what the ball position came from."
        )
    values = [float(v) for v in match.groups()]
    bake = {
        "gap_mm": values[0],
        "plate": values[1:4],
        "normal": values[4:7],
        "radius": values[7],
        "pos": values[8:11],
    }
    if BALL_BODY.search(text) is None:
        raise SystemExit(f"{x2_xml}: baked comment found but no ball body to rewrite")
    return text, bake


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--gap-mm", type=float, required=True,
                        help="ball lowest point to bed surface, along the bed normal; can be negative")
    parser.add_argument("--source", type=Path, default=DEFAULT_SOURCE,
                        help=f"overlay to copy (default {DEFAULT_SOURCE.name})")
    parser.add_argument("--dest", type=Path, default=DEFAULT_DEST,
                        help=f"where to write the copy (default {DEFAULT_DEST.name})")
    parser.add_argument("--keep", action="store_true",
                        help="do not delete an existing destination first")
    parser.add_argument("--print-path-only", action="store_true",
                        help="print just the path the simulator takes")
    args = parser.parse_args()

    source_xml = args.source / "robot" / args.source.name / "model_info" / "x2.xml"
    if not source_xml.is_file():
        raise SystemExit(f"{source_xml} not found; is {args.source} a built overlay?")
    text, bake = read_bake(source_xml)

    if abs(args.gap_mm - bake["gap_mm"]) < 1e-9:
        note = "identical to the baked gap"
    else:
        note = "re-baked"

    # New centre: settled plate + (radius + gap) along the bed normal.
    n = bake["normal"]
    p = bake["plate"]
    reach = bake["radius"] + args.gap_mm / 1000.0
    pos = [p[i] + n[i] * reach for i in range(3)]
    new_text = BALL_BODY.sub(
        lambda m: f'{m.group(1)}{pos[0]:.9f} {pos[1]:.9f} {pos[2]:.9f}{m.group(3)}', text, count=1)

    if args.dest.exists() and not args.keep:
        shutil.rmtree(args.dest)
    # symlinks=True keeps `meshes` and `tennis_meshes` as the relative links they are; the copy sits
    # at the same depth as the original, so they still resolve.
    shutil.copytree(args.source, args.dest, symlinks=True, dirs_exist_ok=args.keep)
    robot_dir = args.dest / "robot" / args.source.name
    dest_xml = robot_dir / "model_info" / "x2.xml"
    dest_xml.write_text(new_text)

    container_path = f"{CONTAINER_ROOT}/{args.dest.name}/robot/{args.source.name}"
    if args.print_path_only:
        print(container_path)
        return 0

    vertical = (args.gap_mm - bake["gap_mm"]) * n[2]
    print(f"ball gap      {args.gap_mm:+.2f} mm along the bed normal   ({note})")
    if args.gap_mm < 0:
        print(f"              NEGATIVE: the ball starts {abs(args.gap_mm):.2f} mm inside the plate")
    print(f"baked gap was {bake['gap_mm']:+.2f} mm; this moves the ball {vertical:+.2f} mm vertically")
    print(f"ball centre   {pos[0]:.6f} {pos[1]:.6f} {pos[2]:.6f} m (world)")
    print(f"overlay copy  {args.dest}")
    print(f"simulator dir {container_path}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
