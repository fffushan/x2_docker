#!/usr/bin/env bash
# Bounded single-arm D5 engagement in the vendor simulator. Runs INSIDE the container.
# usage: flow-d5-engage.sh POLICY SECONDS OUTPREFIX
set -uo pipefail
POLICY="$1"; SECS="$2"; PREFIX="$3"
cd /work/worktrees/x2_docker/flow-d5-20261016
export X2_WORKSPACE_SETUP=/tmp/x2_overlay_setup.sh
export X2_GPU_ENV=/nonexistent
export X2_DIFFUSION_SNAPSHOT=/tmp/x2_d5_snapshot.bin
CFG=x2_controller/x2_rl_deploy_controller/config/hardware/x2_sim_diffusion.yaml

rm -f /tmp/x2_keys; mkfifo /tmp/x2_keys || exit 1
exec 9<> /tmp/x2_keys   # parent-owned reader+writer: a reader can never see EOF (live-trial.sh method)
( while true; do printf '%s %s\n' "$(date +%s.%N)" "$(cat /tmp/x2_hook_state 2>/dev/null)"; sleep 0.05; done ) > "$PREFIX.watch" 2>&1 &
WATCH=$!
cleanup() {
  [ -n "${CTRL:-}" ] && kill -TERM "$CTRL" 2>/dev/null
  sleep 2
  [ -n "${CTRL:-}" ] && kill -KILL "$CTRL" 2>/dev/null
  kill "$WATCH" 2>/dev/null
  exec 9>&- 2>/dev/null
  rm -f /tmp/x2_keys
}
trap cleanup EXIT
send() { printf '%s' "$1" >&9; }

echo "== arm=$POLICY start=$(date +%s)"
./start_controller.sh --config "$CFG" --tracking-policy "$POLICY" < /tmp/x2_keys > "$PREFIX.controller" 2>&1 &
CTRL=$!
for i in $(seq 1 60); do grep -q 'X2 standing test' "$PREFIX.controller" 2>/dev/null && break; sleep 1; done
grep -q 'X2 standing test' "$PREFIX.controller" || { echo "== no banner"; tail -12 "$PREFIX.controller"; exit 1; }
echo "== banner after ${i}s"
sleep 2; send 2
for i in $(seq 1 30); do grep -q 'JOINT_DEFAULT] requested' "$PREFIX.controller" 2>/dev/null && break; sleep 1; done
echo "== joint_default after ${i}s"
sleep 7
send a; sleep 1; send 7
echo "== a+7 sent; recording ${SECS}s"
T0=$(date +%s); LATCH=""
while [ $(( $(date +%s) - T0 )) -lt "$SECS" ]; do
  if grep -q '\[safety\] LATCH' "$PREFIX.controller" 2>/dev/null; then LATCH=$(grep -o '\[safety\] LATCH: [a-z_]*' "$PREFIX.controller" | tail -1); break; fi
  kill -0 "$CTRL" 2>/dev/null || { LATCH="controller-exited"; break; }
  sleep 1
done
RAN=$(( $(date +%s) - T0 ))
echo "== arm=$POLICY recorded ${RAN}s latch='${LATCH:-none}'"
exit 0
