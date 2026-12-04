#!/usr/bin/env bash
# make_chest_imu_variant.sh — create an X2 robot variant whose model defines the torso IMU.
#
# The vendor model (configuration/robot/lx2501_3_t2d5/model_info/x2.xml) defines every IMU
# sensor on the pelvis site `imu_0`.  The site `imu_1` already exists on `torso_link` at the
# URDF position, and the vendor's own model_info/default.yaml already declares the five
# `body-*-imu_1` sensor names for it, so the simulator app asks the muJoCo model for sensors
# that do not exist and falls back.  This script adds those five sensors to a COPY of the
# robot configuration, mirroring the pelvis group's spec.  The vendor directory is never
# modified.
#
# Do not uncomment the vendor's commented block: it names its sensors `imu1-gyro`,
# `imu1-acc`, `imu1-quat`, and the publisher looks for `body-*-imu_1`.  See SIM_TORSO_IMU.md
# section 2.4.
#
# Usage:
#   ./make_chest_imu_variant.sh                    # create, refuse to clobber
#   ./make_chest_imu_variant.sh --force            # recreate
#   X2_VARIANT=x2_chest_imu ./make_chest_imu_variant.sh --force
#
# Then start the simulator lane with the variant (see sim.sh --help for the robot option) and
# check /aima/hal/imu/chest/state carries a torso IMU: |a| about 9.81 at rest, and an
# orientation that follows the waist joints.
set -euo pipefail

SIM_CONFIG="${X2_SIM_CONFIG:-$HOME/projects/x2_references/aimdk-aarch64-artifacts/extra/x2_rl_deploy/x2_rl_deploy_mujoco/configuration/robot}"
SOURCE_ROBOT="${X2_SOURCE_ROBOT:-lx2501_3_t2d5}"
VARIANT="${X2_VARIANT:-x2_chest_imu}"
FORCE=0
for arg in "$@"; do
  case "$arg" in
    --force) FORCE=1 ;;
    -h|--help) sed -n '2,26p' "$0"; exit 0 ;;
    *) echo "unknown argument: $arg" >&2; exit 2 ;;
  esac
done

SRC="$SIM_CONFIG/$SOURCE_ROBOT"
DST="$SIM_CONFIG/$VARIANT"

[ -d "$SRC/model_info" ] || { echo "error: source robot not found: $SRC" >&2; exit 1; }
[ "$SOURCE_ROBOT" != "$VARIANT" ] || { echo "error: refusing to patch the vendor directory in place" >&2; exit 1; }
if [ -e "$DST" ]; then
  [ "$FORCE" = 1 ] || { echo "error: $DST exists (use --force to recreate)" >&2; exit 1; }
  rm -rf "$DST"
fi

# A sibling copy, so meshdir="../meshes" still resolves to the shared vendor meshes.
cp -a "$SRC" "$DST"
echo "copied $SOURCE_ROBOT -> $VARIANT ($(du -sh "$DST" | cut -f1))"

python3 - "$DST/model_info/x2.xml" <<'PY'
import re
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

path = Path(sys.argv[1])
text = path.read_text()
if "body-angular-velocity-imu_1" in text:
    raise SystemExit("already patched")

sensors = {
    "body-orientation-imu_1": '<framequat name="body-orientation-imu_1" objtype="site" objname="imu_1" noise="0"/>',
    "body-angular-velocity-imu_1": '<gyro name="body-angular-velocity-imu_1" site="imu_1" noise="0.001"/>',
    "body-linear-pos-imu_1": '<framepos name="body-linear-pos-imu_1" objtype="site" objname="imu_1"/>',
    "body-linear-vel-imu_1": '<velocimeter name="body-linear-vel-imu_1" site="imu_1"/>',
    "body-linear-acceleration-imu_1": '<accelerometer name="body-linear-acceleration-imu_1" site="imu_1" noise="0.001"/>',
}

# Anchor on the pelvis accelerometer, the last line of the pelvis group, so the new sensors
# sit beside the group they mirror and the vendor's commented block stays untouched.
anchor = '<accelerometer name="body-linear-acceleration" site="imu_0" noise="0.001"/>'
if text.count(anchor) != 1:
    raise SystemExit(f"expected exactly one pelvis accelerometer anchor, found {text.count(anchor)}")
block = "\n".join("    " + sensors[k] for k in sensors)
path.write_text(text.replace(anchor, anchor + "\n\n" + block))
ET.parse(path)  # fail loudly if the edit broke the XML

# The site the new sensors read must exist and must be on torso_link.
tree = ET.parse(path)
site = [s for s in tree.iter("site") if s.get("name") == "imu_1"]
if len(site) != 1:
    raise SystemExit(f"expected exactly one imu_1 site, found {len(site)}")
parents = [b.get("name") for b in tree.iter("body")
           if [s for s in b.iter("site") if s.get("name") == "imu_1"]]
print(f"imu_1 site: pos={site[0].get('pos')} inside body {parents}")
for name, xml in sensors.items():
    print(f"  added {name}")
PY

echo "variant ready: $DST"
echo "start it with the sim lane, then verify:"
echo "  ros2 topic echo --once /aima/hal/imu/chest/state    # expect |a| about 9.81 at rest"
