#!/usr/bin/env bash
# Headless self test for the opt-in read-only D5 snapshot path of bandhook.c.
#
# It builds a PRIVATE libbandhook.so (never shim/libbandhook.so), a private selftest binary
# and a private snapshot/control/state/debug set, then drives the vendor libmujoco and the
# x2_suspended scene through the shim.  No GUI, simulator process, controller or ROS is
# involved.
#
# Overridable (host defaults point at the extracted vendor artifacts already on this host):
#   X2_D5_MUJOCO_LIB  directory holding libmujoco.so.3.3.7
#   X2_D5_SCENE       x2_suspended scene.xml
#   X2_D5_SELFTEST_TMP  parent directory for the private run directory
#   X2_D5_KEEP_TMP=1  keep the private run directory (debug/state logs)
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
LIB="${X2_D5_MUJOCO_LIB:-/home/agiuser/Downloads/sim_mujoco-x86-v1.0.0-20260522/lib}"
SCENE="${X2_D5_SCENE:-/home/agiuser/projects/x2_references/aimdk-aarch64-artifacts/extra/x2_rl_deploy/x2_rl_deploy_mujoco/configuration/robot/x2_suspended/model_info/scene.xml}"
TMPBASE="${X2_D5_SELFTEST_TMP:-$(dirname "$ROOT")/evidence/sim-provider/tmp}"

test -f "$LIB/libmujoco.so.3.3.7" || { echo "missing libmujoco.so.3.3.7 under $LIB" >&2; exit 2; }
test -f "$SCENE" || { echo "missing scene: $SCENE" >&2; exit 2; }

mkdir -p "$TMPBASE"
TDIR="$(mktemp -d "$TMPBASE/x2-d5-snapshot.XXXXXX")"
keep_tmp="${X2_D5_KEEP_TMP:-0}"
cleanup() { [ "$keep_tmp" = "1" ] || rm -rf -- "$TDIR"; }
trap cleanup EXIT

SO="$TDIR/libbandhook.so"
SNAP="$TDIR/snapshot.bin"
echo "=== building private shim and selftest in $TDIR"
gcc -O2 -fPIC -shared -pthread -Wall -Wextra -Werror \
    -I "$ROOT/shim/include" "$ROOT/shim/bandhook.c" -o "$SO" -ldl
gcc -O2 -Wall -Wextra -Werror -o "$TDIR/diffusion_snapshot_selftest" \
    "$ROOT/shim/diffusion_snapshot_selftest.c" -I "$ROOT/shim/include" \
    -L"$LIB" -l:libmujoco.so.3.3.7 -Wl,-rpath,"$LIB" -lm

echo "=== snapshot self test against $SCENE"
cd "$TDIR"
LD_PRELOAD="$SO" X2_DIFFUSION_SNAPSHOT="$SNAP" \
  X2_HOOK_CTRL="$TDIR/ctrl" X2_HOOK_STATE="$TDIR/state" X2_HOOK_DEBUG_FILE="$TDIR/debug.log" \
  "$TDIR/diffusion_snapshot_selftest" "$SCENE"
