#!/usr/bin/env bash
# x2_record_run.sh — record the joint commands sent by our controller and the robot's
# joint response, as CSV, alongside a robot run. Run this ON PC2 in a second terminal
# while launch.sh --hardware is running; Ctrl+C finalizes the files.
#
# Usage:
#   ./x2_record_run.sh [--label NAME] [--duration S] [--out-dir DIR] [--no-imu]
#
#   --label     directory name under ~/x2_records (default: timestamp)
#   --duration  record S seconds then stop; default: until Ctrl+C
#   --out-dir   full output directory (overrides ~/x2_records/<label>)
#   --no-imu    skip the torso IMU stream
#
# Output (in the out dir):
#   {arm,head,leg,waist}_command.csv   what our controller (or native MC) commanded
#   {arm,head,leg,waist}_state.csv     what the robot actually did (up to 1000 Hz)
#   torso_imu.csv                      pelvis IMU
#   manifest.json                      counts + rates per stream
#
# Environment: mirrors x2_capture.sh — the robot's login shell does not expose
# aimdk_msgs, so the vendor prebuilt package is prepended to LD_LIBRARY_PATH.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BIN="$SCRIPT_DIR/x2_record_run"
[ -x "$BIN" ] || { echo "x2_record_run.sh: binary not found next to this script: $BIN" >&2; exit 1; }

DEFAULT_PREBUILT="/home/agi/aimdk/src/aimdk_msgs/prebuilt_aarch64"
PREBUILT="${X2_AIMDK_PREBUILT:-$DEFAULT_PREBUILT}"
[ -d "$PREBUILT/lib" ] || { echo "x2_record_run.sh: AimDK prebuilt not found: $PREBUILT" >&2; exit 1; }

LABEL=""
DURATION=""
OUT_DIR=""
NO_IMU=0
while [ "$#" -gt 0 ]; do
  case "$1" in
    --label)  LABEL="${2:?}"; shift 2 ;;
    --duration) DURATION="${2:?}"; shift 2 ;;
    --out-dir) OUT_DIR="${2:?}"; shift 2 ;;
    --no-imu) NO_IMU=1; shift ;;
    -h|--help) sed -n '2,14p' "$0" | sed 's/^# \{0,1\}//'; exit 0 ;;
    *) echo "unknown argument: $1" >&2; exit 1 ;;
  esac
done

if [ -z "${ROS_DISTRO:-}" ]; then
  source /opt/ros/humble/setup.bash
fi
export LD_LIBRARY_PATH="$PREBUILT/lib:${LD_LIBRARY_PATH:-}"

RECORDS_ROOT="${X2_RECORDS_ROOT:-$HOME/x2_records}"
if [ -z "$OUT_DIR" ]; then
  LABEL="${LABEL:-$(date +%Y%m%d-%H%M%S)}"
  OUT_DIR="$RECORDS_ROOT/$LABEL"
fi
mkdir -p "$OUT_DIR"

ARGS=(--out-dir "$OUT_DIR")
[ -n "$DURATION" ] && ARGS+=(--duration "$DURATION")
[ "$NO_IMU" = 1 ] && ARGS+=(--no-imu)

echo "[record] recording to $OUT_DIR"
echo "[record] start the controller run now (2 -> JOINT_DEFAULT, a+4 -> tracking); Ctrl+C to stop recording"
exec "$BIN" "${ARGS[@]}"
