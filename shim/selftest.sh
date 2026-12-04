#!/usr/bin/env bash
# Headless regression test against vendor MuJoCo, isolated from the live simulator.
set -euo pipefail

CONTAINER="${X2_CONTAINER:-x2-humble}"
REPO="${X2_CONTAINER_REPO:-/work/x2_docker}"
SIM_DIR="${X2_SIM_DIR:-/work/x2_references/aimdk-aarch64-artifacts/extra/x2_rl_deploy/x2_rl_deploy_mujoco}"
ROBOT="${X2_ROBOT:-x2_suspended}"
# Override the scene to run the same suite against a model that carries the tennis ball weld (the
# overlay writes `ball_hold` into model_info/x2.xml, not into scene.xml).
SCENE="${X2_SELFTEST_SCENE:-$SIM_DIR/configuration/robot/$ROBOT/model_info/scene.xml}"

docker exec -i "$CONTAINER" bash -s -- "$REPO" "$SCENE" "$SIM_DIR/lib" <<'BASH'
set -euo pipefail
REPO="$1"
SCENE="$2"
LIB="$3"
test -f "$SCENE" || { echo "missing scene: $SCENE" >&2; exit 1; }
TDIR="$(mktemp -d /tmp/bandhook_selftest.XXXXXX)"
trap 'rm -rf -- "$TDIR"' EXIT
# Isolate the executable and MuJoCo's warning log as well as shim control/state.
cd "$TDIR"
gcc -O2 -Wall -Wextra -Werror -o "$TDIR/selftest" "$REPO/shim/selftest.c" \
    -I"$REPO/shim/include" -L"$LIB" -l:libmujoco.so.3.3.7 -Wl,-rpath,"$LIB" -lpthread
echo "=== bandhook self test against $SCENE"
LD_PRELOAD="$REPO/shim/libbandhook.so" X2_HOOK_DEBUG=1 X2_HOOK_TRACE='' \
  X2_HOOK_CTRL="$TDIR/ctrl" X2_HOOK_STATE="$TDIR/state" X2_HOOK_DEBUG_FILE="$TDIR/debug.log" \
  "$TDIR/selftest" "$SCENE"
BASH
