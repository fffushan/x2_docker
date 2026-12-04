#!/usr/bin/env bash
# Stage A launcher test: the launcher owns the root-state estimator's lifetime.
#
# No ROS, no controller, no robot: a fake bundle is built in a temp dir with python3 stubs for
# the controller and the estimator, a stub `ros2`, and two stub configs (one declaring
# `hardware.root_state`, one not). Every process check uses a recorded pid from that run;
# nothing is ever signalled or matched by name, and every stub exits by itself after 20 s so a
# failure cannot hang the test.
#
# Job control is on for this script only: a background job of a shell without job control has
# SIGINT and SIGQUIT set to SIG_IGN, and a script cannot trap a signal that is ignored on
# entry. The launcher must be signalable here, exactly as it is when an operator runs it in a
# terminal foreground.

set -euo pipefail
set -m

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"
TMP="$(mktemp -d /tmp/x2-root-state-launcher.XXXXXX)"
BUNDLE="$TMP/bundle"
PIDS="$TMP/pids"
LOG="$TMP/ros2-calls.log"
mkdir -p "$PIDS"

CHECKS=0
FAILURES=0
TRACKED_PIDS=()

check() {
  local what="$1"; shift
  CHECKS=$((CHECKS + 1))
  if "$@"; then
    echo "  [PASS] $what"
  else
    echo "  [FAIL] $what" >&2
    FAILURES=$((FAILURES + 1))
  fi
}

track() {
  TRACKED_PIDS+=("$1")
  return 0
}

exists() { [ -e "$1" ]; }
missing() { [ ! -e "$1" ]; }
alive() { [ -n "$1" ] && kill -0 "$1" 2>/dev/null; }
# An empty pid is never "gone": a pid that was never read must fail the check, not pass it.
gone() { [ -n "$1" ] && ! kill -0 "$1" 2>/dev/null; }
contains() { grep -q -- "$2" "$1"; }

cleanup() {
  # Only pids this test recorded are ever killed.
  local pid
  for pid in ${TRACKED_PIDS[@]+"${TRACKED_PIDS[@]}"}; do
    [ -n "$pid" ] || continue
    kill -KILL "$pid" 2>/dev/null || true
  done
  rm -rf "$TMP"
}
trap cleanup EXIT

pid_of() { cat "$PIDS/$1.pid" 2>/dev/null || true; }
# A stub writes its pid then keeps running, so the file can exist but be empty for a moment:
# wait for a non-empty file and read the pid back, never a blank "gone" that passes vacuously.
wait_for_pid() {
  local name="$1" limit=50 waited=0
  while [ "$waited" -lt "$limit" ]; do
    [ -s "$PIDS/$name.pid" ] && return 0
    sleep 0.1
    waited=$((waited + 1))
  done
  [ -s "$PIDS/$name.pid" ]
}
wait_for_file() {
  local path="$1" limit="${2:-5}" waited=0
  while [ "$waited" -lt "$limit" ]; do
    [ -e "$path" ] && return 0
    sleep 0.1
    waited=$((waited + 1))
  done
  [ -e "$path" ]
}
wait_gone() {
  local pid="$1" limit="${2:-5}" waited=0
  while [ "$waited" -lt "$limit" ]; do
    kill -0 "$pid" 2>/dev/null || return 0
    sleep 0.1
    waited=$((waited + 1))
  done
  ! kill -0 "$pid" 2>/dev/null
}

# --- fake bundle ------------------------------------------------------------------
mkdir -p "$BUNDLE/bin/estimator" "$BUNDLE/config/hardware" "$BUNDLE/config/rl_model" \
         "$BUNDLE/install/lib/x2_rl_deploy_controller"

cp "$ROOT/cross-aarch64/templates/launch.hardware.sh" "$BUNDLE/bin/launch.sh"
chmod +x "$BUNDLE/bin/launch.sh"
cat > "$BUNDLE/bin/env.sh" <<'EOF'
#!/usr/bin/env bash
# Stub release environment. The real file sources the robot's ROS and AimDK setup.
EOF
chmod +x "$BUNDLE/bin/env.sh"

# Fake controller: the offline check modes exit immediately (the real controller does too);
# a run mode records its pid and waits for SIGINT, which it turns into exit status 0.
cat > "$BUNDLE/install/lib/x2_rl_deploy_controller/x2_rl_deploy_controller" <<'EOF'
#!/usr/bin/env python3
import os, signal, sys, time

mode = sys.argv[1] if len(sys.argv) > 1 else ""
if mode in ("--check-config", "--list-policies"):
    sys.exit(0)
with open(os.path.join(os.environ["X2_TEST_PID_DIR"], "controller.pid"), "w") as handle:
    handle.write(str(os.getpid()))
signal.signal(signal.SIGINT, lambda *_: sys.exit(0))
# X2_TEST_CONTROLLER_EXIT_AFTER lets a case make the controller exit on its own (no signal),
# so the launcher's own cleanup path is exercised; the status 7 is the value the launcher
# must report.
exit_after = float(os.environ.get("X2_TEST_CONTROLLER_EXIT_AFTER", "0") or "0")
if exit_after > 0.0:
    time.sleep(exit_after)
    sys.exit(7)
for _ in range(200):
    time.sleep(0.1)
sys.exit(3)
EOF
chmod +x "$BUNDLE/install/lib/x2_rl_deploy_controller/x2_rl_deploy_controller"

# Fake estimator: records its pid and argv and waits for SIGINT.
cat > "$BUNDLE/bin/estimator/root_state_kf_node.py" <<'EOF'
#!/usr/bin/env python3
import os, signal, sys, time

with open(os.path.join(os.environ["X2_TEST_PID_DIR"], "estimator.pid"), "w") as handle:
    handle.write(str(os.getpid()))
with open(os.path.join(os.environ["X2_TEST_PID_DIR"], "estimator.argv"), "w") as handle:
    handle.write(" ".join(sys.argv[1:]))
signal.signal(signal.SIGINT, lambda *_: sys.exit(0))
for _ in range(200):
    time.sleep(0.1)
sys.exit(3)
EOF
chmod +x "$BUNDLE/bin/estimator/root_state_kf_node.py"

# Stub ros2: the launcher's QoS-aware publisher probe. It reports the estimator's real profile.
cat > "$TMP/bin-ros2" <<'EOF'
#!/usr/bin/env bash
echo "ros2:$*" >> "$X2_TEST_LOG"
case "$*" in
  "topic info -v /x2_root_state/odometry")
    cat <<'INFO'
Type: nav_msgs/msg/Odometry
Publisher count: 1
Node name: root_state_kf_node
Endpoint type: PUBLISHER
QoS profile:
  Reliability: RELIABLE
  Durability: VOLATILE
Subscription count: 1
INFO
    ;;
esac
exit 0
EOF
mkdir -p "$TMP/bin"
mv "$TMP/bin-ros2" "$TMP/bin/ros2"
chmod +x "$TMP/bin/ros2"

# Stub configs: the estimator variant declares the block, the plain one does not.
cat > "$BUNDLE/config/hardware/x2_standing.yaml" <<'EOF'
robot:
  firmware: stub
EOF
cat > "$BUNDLE/config/hardware/x2_standing_root_state.yaml" <<'EOF'
robot:
  firmware: stub
hardware:
  root_state:
    topic: /x2_root_state/odometry
    diagnostics_topic: /x2_root_state/diagnostics
    max_age_ms: 100
    require_ready: true
EOF
PLAIN_CFG="$BUNDLE/config/hardware/x2_standing.yaml"
ROOT_CFG="$BUNDLE/config/hardware/x2_standing_root_state.yaml"

launch() {
  PATH="$TMP/bin:$PATH" X2_TEST_PID_DIR="$PIDS" X2_TEST_LOG="$LOG" \
    X2_LAUNCH_CONFIG="${1:?config}" "$BUNDLE/bin/launch.sh" "${@:2}"
}

# --- offline modes start nothing ----------------------------------------------------
echo "offline modes start no process"
rm -f "$PIDS"/*.pid
status=0
launch "$ROOT_CFG" --check-config > "$TMP/check.log" 2>&1 || status=$?
check "--check-config with a root-state config exits 0" test "$status" -eq 0
status=0
launch "$ROOT_CFG" --list-policies > "$TMP/list.log" 2>&1 || status=$?
check "--list-policies exits 0" test "$status" -eq 0
check "--check-config started no controller" missing "$PIDS/controller.pid"
check "--check-config started no estimator" missing "$PIDS/estimator.pid"
check "--list-policies started no estimator" missing "$PIDS/estimator.pid"
check "no ros2 probe ran in the offline modes" missing "$LOG"

# --- --observe-only with the root-state config starts both ---------------------------
# The launcher is started directly, never through a helper function: `$!` must be the
# launcher's own pid, which is the pid a signal is sent to.
echo "--observe-only with hardware.root_state starts the estimator and the controller"
rm -f "$PIDS"/*.pid
rm -f "$BUNDLE"/logs/estimator-*.log 2>/dev/null || true
PATH="$TMP/bin:$PATH" X2_TEST_PID_DIR="$PIDS" X2_TEST_LOG="$LOG" X2_LAUNCH_CONFIG="$ROOT_CFG" \
  "$BUNDLE/bin/launch.sh" --observe-only > "$TMP/observe.log" 2>&1 &
launcher_pid=$!
track "$launcher_pid"
check "the controller started" wait_for_pid controller
check "the estimator started" wait_for_pid estimator
check "the estimator argv was recorded" wait_for_file "$PIDS/estimator.argv"
check "the launcher passes the reconciled 300 s initial grace" \
  contains "$PIDS/estimator.argv" "--no-subscriber-grace 300"
check "the launcher does not pass the stale 600 s grace" \
  bash -c '! grep -q -- "--no-subscriber-grace 600" "$1"' _ "$PIDS/estimator.argv"
controller_pid="$(pid_of controller)"
estimator_pid="$(pid_of estimator)"
[ -n "$controller_pid" ] && TRACKED_PIDS+=("$controller_pid")
[ -n "$estimator_pid" ] && TRACKED_PIDS+=("$estimator_pid")
check "the controller pid was read" alive "$controller_pid"
check "the estimator pid was read" alive "$estimator_pid"
check "the launcher waited for the root-state topic with the QoS-aware ros2 probe" \
  contains "$LOG" "topic info -v /x2_root_state/odometry"
check "the estimator log lives in the bundle's logs/ directory" \
  bash -c 'ls "$1"/logs/estimator-*.log >/dev/null 2>&1' _ "$BUNDLE"
check "both child pids are distinct" test "$controller_pid" != "$estimator_pid"

# Ctrl+C equivalent for a launcher that is alone in its process group: the launcher must
# forward the interrupt and stop the estimator itself.
kill -INT "$launcher_pid" 2>/dev/null || true
check "the launcher exits after SIGINT" wait_gone "$launcher_pid" 20
launcher_status=0
wait "$launcher_pid" || launcher_status=$?
check "the controller is gone after SIGINT" gone "$controller_pid"
check "the estimator is gone after SIGINT" gone "$estimator_pid"
# The stub controller exits 0 on SIGINT, so 0 is the status this launcher must report; bash
# may instead report 130 when the shell itself was interrupted by the trapped signal.
if [ "$launcher_status" != "0" ] && [ "$launcher_status" != "130" ]; then
  check "the launcher reports the controller's exit status (got $launcher_status)" false
else
  check "the launcher reports the controller's exit status ($launcher_status)" true
fi

# --- --hardware refuses to start without a usable terminal ---------------------------
# The controller latches terminal_lost on stdin EOF, so --hardware must not start without a
# terminal unless X2_ALLOW_NO_TERMINAL=1.  This test host has no controlling terminal, so the
# default run must refuse before it queries or migrates any robot state.
echo "--hardware without a usable terminal refuses before touching robot state"
rm -f "$PIDS"/*.pid "$LOG"
status=0
launch "$ROOT_CFG" --hardware > "$TMP/no-tty.log" 2>&1 || status=$?
check "--hardware without a terminal exits 2" test "$status" -eq 2
check "the refusal names the terminal reason" contains "$TMP/no-tty.log" "no usable /dev/tty"
check "the refusal names the override" contains "$TMP/no-tty.log" "X2_ALLOW_NO_TERMINAL=1"
check "the refusal started no controller" missing "$PIDS/controller.pid"
check "the refusal started no estimator" missing "$PIDS/estimator.pid"
check "the refusal ran no ros2 probe" missing "$LOG"

# --- --hardware with the root-state config starts both ------------------------------
# This host has no controlling terminal, so the override stands in for the operator's
# terminal.  Terminal attachment itself is asserted on the robot, not here.
echo "--hardware (mode check skipped, no-terminal override) with hardware.root_state starts both"
rm -f "$PIDS"/*.pid
PATH="$TMP/bin:$PATH" X2_TEST_PID_DIR="$PIDS" X2_TEST_LOG="$LOG" X2_LAUNCH_CONFIG="$ROOT_CFG" \
  X2_SKIP_MODE_CHECK=1 X2_ALLOW_NO_TERMINAL=1 "$BUNDLE/bin/launch.sh" --hardware > "$TMP/hardware.log" 2>&1 &
launcher_pid=$!
track "$launcher_pid"
check "the estimator started in --hardware" wait_for_pid estimator
check "the controller started in --hardware" wait_for_pid controller
controller_pid="$(pid_of controller)"
estimator_pid="$(pid_of estimator)"
[ -n "$controller_pid" ] && TRACKED_PIDS+=("$controller_pid")
[ -n "$estimator_pid" ] && TRACKED_PIDS+=("$estimator_pid")
kill -INT "$launcher_pid" 2>/dev/null || true
check "the launcher exits after SIGINT in --hardware" wait_gone "$launcher_pid" 20
wait "$launcher_pid" 2>/dev/null || true
check "the controller is gone after --hardware SIGINT" gone "$controller_pid"
check "the estimator is gone after --hardware SIGINT" gone "$estimator_pid"

# --- a config without the block starts no estimator ----------------------------------
echo "a config without hardware.root_state starts no estimator"
rm -f "$PIDS"/*.pid
PATH="$TMP/bin:$PATH" X2_TEST_PID_DIR="$PIDS" X2_TEST_LOG="$LOG" X2_LAUNCH_CONFIG="$PLAIN_CFG" \
  "$BUNDLE/bin/launch.sh" --observe-only > "$TMP/plain.log" 2>&1 &
launcher_pid=$!
track "$launcher_pid"
check "the controller started" wait_for_pid controller
sleep 1
check "no estimator was started" missing "$PIDS/estimator.pid"
controller_pid="$(pid_of controller)"
[ -n "$controller_pid" ] && TRACKED_PIDS+=("$controller_pid")
kill -INT "$launcher_pid" 2>/dev/null || true
check "the launcher exits after SIGINT" wait_gone "$launcher_pid" 20
wait "$launcher_pid" 2>/dev/null || true
check "the controller is gone" gone "$controller_pid"

# --- X2_SKIP_ROOT_STATE_ESTIMATOR=1 starts no estimator ------------------------------
echo "X2_SKIP_ROOT_STATE_ESTIMATOR=1 starts no estimator"
rm -f "$PIDS"/*.pid
PATH="$TMP/bin:$PATH" X2_TEST_PID_DIR="$PIDS" X2_TEST_LOG="$LOG" X2_LAUNCH_CONFIG="$ROOT_CFG" \
  X2_SKIP_ROOT_STATE_ESTIMATOR=1 "$BUNDLE/bin/launch.sh" --observe-only > "$TMP/skip.log" 2>&1 &
launcher_pid=$!
track "$launcher_pid"
check "the controller started" wait_for_pid controller
sleep 1
check "no estimator was started" missing "$PIDS/estimator.pid"
check "the skip was reported" contains "$TMP/skip.log" "X2_SKIP_ROOT_STATE_ESTIMATOR=1"
controller_pid="$(pid_of controller)"
[ -n "$controller_pid" ] && TRACKED_PIDS+=("$controller_pid")
kill -INT "$launcher_pid" 2>/dev/null || true
check "the launcher exits after SIGINT" wait_gone "$launcher_pid" 20
wait "$launcher_pid" 2>/dev/null || true
check "the controller is gone" gone "$controller_pid"

# --- a controller that exits on its own stops the estimator too ----------------------
echo "a controller exit stops the estimator and is reported"
rm -f "$PIDS"/*.pid
PATH="$TMP/bin:$PATH" X2_TEST_PID_DIR="$PIDS" X2_TEST_LOG="$LOG" X2_LAUNCH_CONFIG="$ROOT_CFG" \
  X2_TEST_CONTROLLER_EXIT_AFTER=0.5 "$BUNDLE/bin/launch.sh" --observe-only > "$TMP/selfexit.log" 2>&1 &
launcher_pid=$!
track "$launcher_pid"
check "the estimator started before the controller exited" wait_for_pid estimator
estimator_pid="$(pid_of estimator)"
[ -n "$estimator_pid" ] && TRACKED_PIDS+=("$estimator_pid")
check "the launcher exits when the controller exits on its own" wait_gone "$launcher_pid" 20
launcher_status=0
wait "$launcher_pid" || launcher_status=$?
check "the launcher reports the controller's exit status (got $launcher_status)" test "$launcher_status" -eq 7
check "the estimator is gone after the controller exits" gone "$estimator_pid"
check "no controller pid is left behind" gone "$(pid_of controller)"

# --- no leftover process from any case ------------------------------------------------
echo "no leftover process"
leftovers=0
for pid in ${TRACKED_PIDS[@]+"${TRACKED_PIDS[@]}"}; do
  [ -n "$pid" ] || continue
  if kill -0 "$pid" 2>/dev/null; then
    echo "  leftover pid $pid" >&2
    leftovers=$((leftovers + 1))
  fi
done
check "every recorded child pid has exited" test "$leftovers" -eq 0

if [ "$FAILURES" -eq 0 ]; then
  echo "root-state launcher test: all $CHECKS checks passed"
  exit 0
fi
echo "root-state launcher test: $FAILURES of $CHECKS checks failed" >&2
exit 1
