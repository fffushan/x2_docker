#!/usr/bin/env bash
# D5 GPU validation — ONE bounded, isolated, zero-fill nominal live trial (in-container half).
# This is the frozen Monitor #9 in-container script with three changes: the GPU D5 config
# (cuda denoiser provider), the GPU ONNX Runtime and CUDA library paths, and CUDA_CACHE_PATH.
#
# Isolation: a dedicated container (fresh network namespace, --network none, private /tmp;
# orchestrator creates and removes it). The simulator, the shim channel files, the D5 snapshot
# and the controller are the only members of that namespace. The shared `x2-humble` container,
# its simulator and its controller are never referenced or signalled.
#
# Process ownership: every long-lived child is started with `setsid`, so its own PID is its
# process-group id. Teardown signals ONLY those groups (bounded grace, then SIGKILL); there is
# no pgrep/pkill or process-name cleanup.
#
# Frozen trial budget: JOINT_DEFAULT up to 8 s; D5 preparation + ACTIVE <= 10 s.
# Observation stops near 9 s. Independent timer stops at 9.5 s and kills the exact owned
# controller group by 9.9 s. Whole live phase <=60 s; simulator readiness <=90 s.
# Stop immediately on any fail event, controller exit, harness release
# followed by a pelvis fall (z < 0.35 m), or a budget expiry.
set -eo pipefail
source /opt/ros/humble/setup.bash
set -u
export AMENT_PREFIX_PATH=/deps/aimdk:${AMENT_PREFIX_PATH:-}
export CMAKE_PREFIX_PATH=/deps/aimdk:/usr/local:${CMAKE_PREFIX_PATH:-}
export LD_LIBRARY_PATH=/ortgpu:/deps/aimdk/lib:/usr/local/lib:/x2out/install/x2_rl_deploy_controller/lib/x2_rl_deploy_controller:${LD_LIBRARY_PATH:-}
for d in /nvidia/*/lib; do [ -d "$d" ] && LD_LIBRARY_PATH="$d:$LD_LIBRARY_PATH"; done
export LD_LIBRARY_PATH
# Driver kernel cache: the launch-time denoiser compile writes and reuses it here, so controller
# startup is about a second instead of about 27 s.
export CUDA_CACHE_PATH=/cache
export PYTHONPATH=/deps/aimdk/local/lib/python3.10/dist-packages:${PYTHONPATH:-}
export ROS_DOMAIN_ID=71
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_DISABLE_DAEMON=1

SIM_SRC=/work/x2_references/aimdk-aarch64-artifacts/extra/x2_rl_deploy/x2_rl_deploy_mujoco
SHIM_SRC=/work/x2_docker/shim/bandhook.c
SHIM_INC=/work/x2_docker/shim/include
CTRL_CONFIG=/out/live-config.yaml
POLICY_DIR=/policies
CTRL_BIN=/x2out/build/x2_rl_deploy_controller/x2_rl_deploy_controller
SNAP=/tmp/x2_d5_snapshot.bin
CTRLFILE=/tmp/x2_hook_ctrl
STATEFILE=/tmp/x2_hook_state
DEBUG=/tmp/x2_hook_debug.log
RUN="${OUT_DIR:-/out/live}"
EVID="$RUN/logs/hardware_runs"
SIM_DIR="$RUN/sim"                       # writable private copy of the vendor tree
SHIM="$RUN/shim-private/libbandhook.so"  # private shim built from the checked source
mkdir -p "$RUN" "$RUN/shim-private"

PHASE=INIT
KEYS_PID=""; CTRL_PID=""; SIM_PID=""; XVFB_PID=""
FIFO="$RUN/keys.fifo"
rm -f "$FIFO"

log() { printf '[%s (+08)] %s\n' "$(TZ=Asia/Shanghai date '+%H:%M:%S')" "$*"; }
mono_seconds() { python3 -c 'import time; print(int(time.monotonic()))'; }
source /out/live-guards.sh
# Both live guards use flushed controller console markers. Finalized events are post-run only.

stop_group() {   # stop_group <name> <pid> [grace_s]
  local name="$1" pid="$2" grace="${3:-5}"
  [ -n "$pid" ] || return 0
  kill -0 -- -"$pid" 2>/dev/null || { wait "$pid" 2>/dev/null || true; return 0; }
  log "stop $name (pgid $pid)"
  kill -TERM -- -"$pid" 2>/dev/null || true
  for _ in $(seq 1 $((grace * 10))); do
    if ! kill -0 -- -"$pid" 2>/dev/null; then wait "$pid" 2>/dev/null || true; return 0; fi
    sleep 0.1
  done
  kill -KILL -- -"$pid" 2>/dev/null || true
  wait "$pid" 2>/dev/null || true
}

cleanup() {
  set +e
  # Preserve the exact final simulator state and snapshot BEFORE the simulator is stopped.
  cp "$STATEFILE" "$RUN/hook_state.final" 2>/dev/null
  cp "$SNAP" "$RUN/snapshot.final.bin" 2>/dev/null
  cp "$DEBUG" "$RUN/hook_debug.final.log" 2>/dev/null
  stop_group keys "$KEYS_PID" 2
  stop_group controller "$CTRL_PID" 5
  stop_group simulator "$SIM_PID" 5
  stop_group xvfb "$XVFB_PID" 2
  rm -f "$FIFO"
  printf 'PHASE=%s\n' "$PHASE" > "$RUN/phase.txt"
}
trap cleanup EXIT

log "phase INIT: structural isolation self-check"
[ ! -e "$SNAP" ] && [ ! -e "$STATEFILE" ] || { echo "ISOLATION_FAIL: channel files pre-exist" >&2; exit 3; }
[ -x "$CTRL_BIN" ] || { echo "missing controller $CTRL_BIN" >&2; exit 2; }
[ -f "$SHIM_SRC" ] || { echo "missing shim source $SHIM_SRC" >&2; exit 2; }
[ -f "$SIM_DIR/bin/aima-sim-app" ] || { echo "missing vendor sim copy at $SIM_DIR" >&2; exit 2; }

log "phase PREFLIGHT: publisher-free config check before simulator/controller activation"
"$CTRL_BIN" --check-config "$CTRL_CONFIG" --launch-mode simulation \
  --tracking-policy guided-vgk8-dropout50 --policy-dir "$POLICY_DIR" > "$RUN/preflight.log" 2>&1

log "phase SHIM: build the private shim from the checked source"
{
  sha256sum "$SHIM_SRC" "$SHIM_INC/x2_diffusion_snapshot.h"
  gcc -O2 -fPIC -shared -pthread -Wall -Wextra -Werror -I "$SHIM_INC" "$SHIM_SRC" -o "$SHIM" -ldl
  sha256sum "$SHIM"
} | tee "$RUN/shim-build.txt"
[ -f "$SHIM" ] || { echo "private shim build failed" >&2; exit 3; }

log "phase DISPLAY: Xvfb :99"
setsid nohup Xvfb :99 -screen 0 1280x1024x24 < /dev/null > "$RUN/xvfb.log" 2>&1 &
XVFB_PID=$!
DEADLINE=$(( $(mono_seconds) + 40 ))
while :; do
  DISPLAY=:99 timeout 5 xdpyinfo >/dev/null 2>&1 && break
  [ "$(mono_seconds)" -ge "$DEADLINE" ] && { echo "Xvfb did not come up" >&2; exit 3; }
  sleep 0.5
done
export DISPLAY=:99 LIBGL_ALWAYS_SOFTWARE=1
unset __NV_PRIME_RENDER_OFFLOAD __GLX_VENDOR_LIBRARY_NAME || true

log "phase SIM: start aima-sim-app (x2_suspended) from the private copy"
printf 'x2_suspended\n' > "$SIM_DIR/bin/sim_robot_name_cache.txt"
rm -f "$SIM_DIR/bin/sim_configuration_directory_cache.txt"
# The generated wrapper lives under the private run dir, never in a shared directory.
cat > "$RUN/x2_sim_direct.sh" <<WRAP
#!/bin/bash
source /opt/ros/humble/setup.bash
cd $SIM_DIR/bin || exit 1
install_dir=\$PWD/..
export LD_LIBRARY_PATH="\$PWD:\$install_dir/bin:\$install_dir/lib:\$LD_LIBRARY_PATH"
export EM_APP_NAME=sim
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export AGIBOT_ENABLE_HDS_COMPONENT=false
export AGIBOT_ENABLE_EVENT_COMPONENT=false
export AGIBOT_ENABLE_MONITOR_COMPONENT=false
export AGIBOT_ENABLE_MONITOR=true
export AGIBOT_ENABLE_AUDIT_COMPONENT=false
export AIMRT_PLUGIN_SHM_DEFAULT_WAIT_TIME_US=300
export LD_PRELOAD=$SHIM
export X2_DIFFUSION_SNAPSHOT=$SNAP
export X2_HOOK_CTRL=$CTRLFILE
export X2_HOOK_STATE=$STATEFILE
export X2_HOOK_DEBUG_FILE=$DEBUG
export X2_HOOK_DEBUG=1
export SIM_ROBOT_PATH="\$install_dir/configuration/robot/x2_suspended"
export SIM_RESOURCE_MODEL_PATH="\$install_dir/resource/model"
echo "== live-trial: robot=x2_suspended cfg=\$SIM_ROBOT_PATH/simulator/default.yaml"
exec ./aima-sim-app --cfg_file_path="\$SIM_ROBOT_PATH/simulator/default.yaml"
WRAP
chmod +x "$RUN/x2_sim_direct.sh"
printf 'hold\n' > "$CTRLFILE"
setsid nohup "$RUN/x2_sim_direct.sh" < /dev/null > "$RUN/sim.log" 2>&1 &
SIM_PID=$!

log "sim readiness deadline: 90 s (shim first, then bounded odometry confirmation)"
READY=0
DEADLINE=$(( $(mono_seconds) + 90 ))
while :; do
  kill -0 "$SIM_PID" 2>/dev/null || { echo "sim exited during startup" >&2; tail -20 "$RUN/sim.log" >&2; exit 3; }
  if [ -f "$STATEFILE" ] && grep -q 'mode=hold ready=1' "$STATEFILE" 2>/dev/null; then READY=1; break; fi
  [ "$(mono_seconds)" -lt "$DEADLINE" ] || break
  sleep 0.5
done
[ "$READY" = 1 ] || { echo "shim did not report hold ready=1 within 90 s" >&2; exit 3; }
log "shim ready; allow the same 10 s discovery settle used in the successful probe"
sleep 10
REMAINING=$((DEADLINE - $(mono_seconds)))
[ "$REMAINING" -gt 0 ] || { echo 'sim readiness deadline expired during settle' >&2; exit 3; }
ECHO_TIMEOUT=$((REMAINING < 10 ? REMAINING : 10))
set +e
timeout "$ECHO_TIMEOUT" ros2 topic echo --once /aima/hal/odom/state nav_msgs/msg/Odometry \
  --qos-reliability best_effort > "$RUN/readiness-odom.txt" 2>&1
ODOM_RC=$?
set -e
printf 'ODOM_READINESS_RC=%s\n' "$ODOM_RC" | tee "$RUN/readiness-result.txt"
[ "$ODOM_RC" -eq 0 ] || { echo "odometry readiness failed; see readiness-odom.txt" >&2; exit 3; }
# Verify the corrected Python binding path with an actual message before controller startup.
REMAINING=$((DEADLINE - $(mono_seconds)))
[ "$REMAINING" -gt 0 ] || { echo 'readiness deadline expired' >&2; exit 3; }
ECHO_TIMEOUT=$((REMAINING < 10 ? REMAINING : 10))
set +e
timeout "$ECHO_TIMEOUT" ros2 topic echo --once /aima/hal/joint/leg/state aimdk_msgs/msg/JointStateArray \
  --qos-reliability best_effort > "$RUN/readiness-leg.txt" 2>&1
LEG_RC=$?
set -e
printf 'LEG_READINESS_RC=%s\n' "$LEG_RC" | tee -a "$RUN/readiness-result.txt"
[ "$LEG_RC" -eq 0 ] || { echo 'leg readiness failed; see readiness-leg.txt' >&2; exit 3; }

log "phase SNAPSHOT: validate coherence/validity/freshness before any command"
python3 /snapshot_check.py "$SNAP" | tee "$RUN/snapshot-check.txt"
log "snapshot channel validated on $SNAP (env X2_DIFFUSION_SNAPSHOT=$SNAP, config sim.diffusion.snapshot matches)"

log "phase CTRL: start the controller (keys via fifo)"
cd "$RUN"      # relative evidence.dir (logs/hardware_runs) lands in this private dir
mkfifo "$FIFO"
exec 9<> "$FIFO" # one parent-owned reader/writer prevents FIFO open races
setsid "$CTRL_BIN" --simulation "$CTRL_CONFIG" --tracking-policy guided-vgk8-dropout50 --policy-dir "$POLICY_DIR" \
  > "$RUN/controller.log" 2>&1 < "$FIFO" &
CTRL_PID=$!

log "phase OBSERVE: monitoring (stop checks active from the first tick; 60 s hard budget)"
START=$(mono_seconds)
DIFF_START=""
JD_START=""
STANDING_START=""
DIFF_OWNED=0
KEY_STAGE=WAIT_HELP
RELEASED=0
STOP_REASON="budget_expired"
ELAPSED=0
while :; do
  NOW=$(mono_seconds); ELAPSED=$((NOW - START))
  kill -0 "$CTRL_PID" 2>/dev/null || { STOP_REASON="controller_exit"; break; }
  kill -0 "$SIM_PID" 2>/dev/null || { STOP_REASON=simulator_exit; break; }
  live_fault_present "$RUN/controller.log" && { STOP_REASON=fail_console; break; }
  if [ "$KEY_STAGE" = WAIT_HELP ] && grep -q 'X2 standing test' "$RUN/controller.log"; then
    printf '2' >&9; JD_START=$NOW; KEY_STAGE=WAIT_JD
    log 'sent 2 after controller startup; JOINT_DEFAULT deadline is 8 s'
  fi
  if [ "$KEY_STAGE" = WAIT_HELP ] && [ "$ELAPSED" -ge 15 ]; then STOP_REASON=controller_startup_expired; break; fi
  if [ "$KEY_STAGE" = WAIT_JD ]; then
    if joint_default_complete "$RUN/controller.log"; then
      printf 'a' >&9
      sleep 0.2
      printf '3' >&9
      STANDING_START=$NOW; KEY_STAGE=WAIT_STANDING
      log 'sent a+3; wait for standing ownership and 2 s settling'
    elif [ $((NOW-JD_START)) -ge 8 ]; then STOP_REASON=joint_default_expired; break; fi
  fi
  if [ "$KEY_STAGE" = WAIT_STANDING ]; then
    if grep -Fq 'ownership transferred: owner=standing' "$RUN/controller.log" && [ $((NOW-STANDING_START)) -ge 2 ]; then
      printf 'a' >&9; sleep 0.2; printf '8' >&9
      KEY_STAGE=WAIT_GUIDANCE_MENU
      log 'sent a+8 from standing; no a+7 was used'
    elif [ $((NOW-STANDING_START)) -ge 8 ]; then STOP_REASON=standing_not_ready; break; fi
  fi
  if [ "$KEY_STAGE" = WAIT_GUIDANCE_MENU ]; then
    if grep -Fq 'r33: vgk007, member vgk007' "$RUN/controller.log"; then
      # Start the inherited <=10 s D5 budget immediately before committing the selection.
      python3 -c 'import time; print(time.monotonic_ns())' > "$RUN/d5-request-mono-ns.txt"
      setsid python3 - "$RUN/d5-request-mono-ns.txt" "$RUN/budget-stop.txt" "$CTRL_PID" <<'PY' >&9 &
import os,pathlib,signal,sys,time
start=int(pathlib.Path(sys.argv[1]).read_text()); pgid=int(sys.argv[3])
def at(offset): time.sleep(max(0,(start+offset-time.monotonic_ns())/1e9))
at(9_500_000_000)
print('0',end='',flush=True)
pathlib.Path(sys.argv[2]).write_text(f'stop_sent_mono_ns={time.monotonic_ns()}\n')
at(9_700_000_000)
try: os.killpg(pgid,signal.SIGTERM)
except ProcessLookupError: pass
at(9_900_000_000)
try: os.killpg(pgid,signal.SIGKILL)
except ProcessLookupError: pass
PY
      KEYS_PID=$!
      printf 'r33\n' >&9
      DIFF_START=$NOW; KEY_STAGE=D5
      log 'selected vgk007 via r33; independent stop at9.5s, exact group kill by9.9s'
    elif [ $((NOW-STANDING_START)) -ge 10 ]; then STOP_REASON=guidance_menu_missing; break; fi
  fi
  if grep -Fq 'ownership transferred: owner=diffusion' "$RUN/controller.log"; then DIFF_OWNED=1; fi
  if [ "$DIFF_OWNED" = 1 ] && grep -Fq '[D5] guidance endpoint reached' "$RUN/controller.log" && \
     [ "$(grep -Fc 'ownership transferred: owner=standing' "$RUN/controller.log")" -ge 2 ]; then
    STOP_REASON=guided_endpoint_standing; break
  fi
  if [ -f "$STATEFILE" ]; then
    grep -q 'mode=release' "$STATEFILE" 2>/dev/null && RELEASED=1
    if [ "$RELEASED" = 1 ]; then
      PZ=$(grep -o 'pelvis=[^ ]*' "$STATEFILE" | head -1 | cut -d= -f2 | cut -d, -f3)
      if [ -n "${PZ:-}" ] && awk -v z="$PZ" 'BEGIN{exit !(z < 0.35)}'; then STOP_REASON="fall"; break; fi
    fi
  fi
  if [ -n "$DIFF_START" ] && [ -f "$RUN/budget-stop.txt" ]; then STOP_REASON=d5_window_complete; break; fi
  if [ -n "$DIFF_START" ] && python3 - "$RUN/d5-request-mono-ns.txt" <<'PY'
import pathlib,sys,time
sys.exit(0 if time.monotonic_ns()-int(pathlib.Path(sys.argv[1]).read_text()) >= 9_000_000_000 else 1)
PY
  then STOP_REASON=d5_window_complete; break; fi
  [ "$ELAPSED" -ge 60 ] && { STOP_REASON="budget_expired"; break; }
  sleep 0.2
done
log "phase STOP: $STOP_REASON at +${ELAPSED}s"

printf '0' >&9 || true
stop_group controller "$CTRL_PID" 2
stop_group keys "$KEYS_PID" 1
exec 9>&-
PHASE=DONE
{
  printf 'STOP_REASON=%s\n' "$STOP_REASON"
  printf 'RELEASED=%s\n' "$RELEASED"
  printf 'ELAPSED_S=%s\n' "$ELAPSED"
  printf 'D5_WINDOW_SEEN=%s\n' "$([ -n "$DIFF_START" ] && echo yes || echo no)"
  printf 'SIM_PID=%s CTRL_PID=%s XVFB_PID=%s KEYS_PID=%s\n' "$SIM_PID" "$CTRL_PID" "$XVFB_PID" "$KEYS_PID"
  printf 'D5_OWNERSHIP_PROOF=post-run evidence CSV active_policy_identity column (during-run detection is not used)\n'
} > "$RUN/summary.txt"
log "evidence collected under $RUN"
echo "LIVE_TRIAL_DONE reason=$STOP_REASON"
[ "$STOP_REASON" = guided_endpoint_standing ] || exit 4
