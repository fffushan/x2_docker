#!/usr/bin/env bash
# Mocked harness test for analysis/root_state_estimator/run_node_test.sh.
#
# It tests the command's STATUS PROPAGATION and nothing else: no ROS, no estimator filter, no
# replay.  `docker` is mocked so the real container command runs on this host, and `python3` is
# mocked so each of the three phases ends with a chosen exit code.  The ROS-only lines of the
# container command (source the ROS setup, cd to the estimator) are neutralised by the mock,
# because they cannot exist on a bare host; nothing else in the script under test is edited.
#
#   bash analysis/tests/tooling/test_root_state_node_test.sh
#
# The defect this guards: run_node_test.sh used to write the quoted shell expressions
#   '$RC' '$(kill -0 $NODE_PID ... && echo node-alive || echo node-gone)'
# into $OUTDIR/container_rc, so the file recorded no status at all and a non-zero command exit
# could not be attributed.  The container now writes an always-present record
# `exit=<code> stage=<phase> checker_rc=<code|unset> node=<node-alive|node-gone>`.
set -uo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"
SCRIPT="$ROOT/analysis/root_state_estimator/run_node_test.sh"
CHECKS=0
FAILURES=0

# check <0|1> <text>: 0 is a pass, like a test command's status.
check() {
  local condition="$1" what="$2"
  CHECKS=$((CHECKS + 1))
  if [ "$condition" = "0" ]; then
    printf '  [PASS] %s\n' "$what"
  else
    printf '  [FAIL] %s\n' "$what"
    FAILURES=$((FAILURES + 1))
  fi
}

check_eq() {
  local actual="$1" expected="$2" what="$3"
  CHECKS=$((CHECKS + 1))
  if [ "$actual" = "$expected" ]; then
    printf '  [PASS] %s\n' "$what"
  else
    printf '  [FAIL] %s (got "%s", expected "%s")\n' "$what" "$actual" "$expected"
    FAILURES=$((FAILURES + 1))
  fi
}

[ -f "$SCRIPT" ] || { echo "missing script under test: $SCRIPT" >&2; exit 1; }

# The script under test refuses paths outside ~/projects, because that is what the container
# mounts, so the scratch tree lives there too.
PROJECTS="$HOME/projects"
[ -d "$PROJECTS" ] || { echo "this test needs $PROJECTS (the container mount point)" >&2; exit 1; }
TMP="$(mktemp -d "$PROJECTS/.x2-node-test-XXXXXX")"
cleanup() { rm -rf "$TMP"; }
trap cleanup EXIT

mkdir -p "$TMP/bin"
STREAMS="$TMP/streams.npz"
: > "$STREAMS"

# --- mock docker: log the argv, then run the container command on this host --------------------
cat > "$TMP/bin/docker" <<'MOCK_DOCKER'
#!/usr/bin/env bash
# Mock docker.  Records the exact argv, then executes the container command (the last argument)
# with two host adaptations: the ROS-only lines are neutralised, because a bare host has no
# /opt/ros/humble, and the container mount point /work is mapped onto the host mount source, which
# is the same directory the container would see.  Nothing else in the command is edited.
printf '%s\n' "$*" >> "$MOCK_DOCKER_LOG"
inner="${*: -1}"
filtered="$(printf '%s\n' "$inner" | sed \
  -e 's#^[[:space:]]*source /opt/ros/humble/setup\.bash[[:space:]]*$##' \
  -e 's#^[[:space:]]*cd /work/x2_docker/analysis/root_state_estimator[[:space:]]*$##' \
  -e 's#/work#'"$HOME"'/projects#g')"
bash -c "$filtered"
exit $?
MOCK_DOCKER
chmod +x "$TMP/bin/docker"

# --- mock python3: one behaviour per phase, with the exit code from the environment -------------
cat > "$TMP/bin/python3" <<'MOCK_PYTHON'
#!/usr/bin/env bash
name="${1:-}"
case "$name" in
  *root_state_kf_node.py)
    # The node: long enough that the container still has to stop it.  It records the signals it
    # receives, so the test can prove the stop sequence ran.  SIGINT cannot be trapped here,
    # because a non-interactive shell starts a background child with SIGINT ignored; SIGTERM can.
    trap 'printf "TERM\n" >> "$MOCK_NODE_SIGNALS"; exit 0' TERM
    for _ in $(seq 1 600); do sleep 0.05; done
    exit 0
    ;;
  *check_kf_node.py)
    printf '[check] PASS\n'
    exit "${MOCK_CHECKER_RC:-0}"
    ;;
  *replay_capture.py)
    printf '[replay] sent {"imu": 1, "chest": 1, "uwb": 1}\n'
    exit "${MOCK_REPLAY_RC:-0}"
    ;;
esac
exit 0
MOCK_PYTHON
chmod +x "$TMP/bin/python3"

run_case() {
  # run_case <name> <checker_rc> <replay_rc>  ->  sets CASE_OUT, CASE_RC, CASE_STATUS
  local name="$1" checker_rc="$2" replay_rc="$3"
  CASE_OUT="$TMP/out-$name"
  export MOCK_DOCKER_LOG="$TMP/docker-$name.log"
  export MOCK_NODE_SIGNALS="$TMP/node-signals-$name.log"
  : > "$MOCK_DOCKER_LOG"
  : > "$MOCK_NODE_SIGNALS"
  MOCK_CHECKER_RC="$checker_rc" MOCK_REPLAY_RC="$replay_rc" \
    PATH="$TMP/bin:$PATH" bash "$SCRIPT" "$STREAMS" "$CASE_OUT" > "$TMP/host-$name.log" 2>&1
  CASE_RC=$?
  CASE_STATUS="$(cat "$CASE_OUT/container_rc" 2>/dev/null || echo '<missing>')"
  # The container exits right after it signals the node, so the mocked node records the signal a
  # moment later.  Wait for it, bounded, before the assertions read the record.
  local waited=0
  while [ ! -s "$MOCK_NODE_SIGNALS" ] && [ "$waited" -lt 100 ]; do
    sleep 0.02
    waited=$((waited + 1))
  done
}

echo "status propagation: a passing checker propagates exit 0 and records every phase"
run_case pass 0 0
check_eq "$CASE_RC" "0" "checker 0: the command exits 0"
check_eq "$(printf '%s' "$CASE_STATUS" | awk '{print $1}')" "exit=0" "status records the container exit 0"
check_eq "$(printf '%s' "$CASE_STATUS" | awk '{print $3}')" "checker_rc=0" "status records the checker exit 0"
check_eq "$(printf '%s' "$CASE_STATUS" | awk '{print $2}')" "stage=done" "status records the phase that ran last"
# The probe is an observation at exit time, so either value is valid; what must hold is that the
# field is an EVALUATED value (never the quoted literal) and that the stop sequence really ran.
case "$CASE_STATUS" in
  *node=node-alive|*node=node-gone) check 0 "the status records an evaluated node liveness value" ;;
  *) check 1 "the status records an evaluated node liveness value (got: $CASE_STATUS)" ;;
esac
if grep -q "TERM" "$MOCK_NODE_SIGNALS"; then
  check 0 "the stop sequence signalled the node"
else
  check 1 "the stop sequence signalled the node"
fi
case "$CASE_STATUS" in
  *'$('*|*'$RC'*) check 1 "status contains no quoted shell literal" ;;
  *) check 0 "status contains no quoted shell literal" ;;
esac
grep -q -- "--name x2-kf-node-test" "$MOCK_DOCKER_LOG" && check 0 "the signal-managed container name is unchanged" || check 1 "the signal-managed container name is unchanged"
grep -q -- "bash -c" "$MOCK_DOCKER_LOG" && check 0 "the container uses one non-login bash shell" || check 1 "the container uses one non-login bash shell"
if grep -q -- "bash -lc" "$MOCK_DOCKER_LOG"; then
  check 1 "the container avoids the image's failing login-shell logout script"
else
  check 0 "the container avoids the image's failing login-shell logout script"
fi

echo "status propagation: a failing checker is named, not hidden"
run_case checker_fail 1 0
check_eq "$CASE_RC" "1" "checker 1: the command exits 1 (the checker's status is propagated)"
check_eq "$(printf '%s' "$CASE_STATUS" | awk '{print $3}')" "checker_rc=1" "status names the checker as the failing component"
check_eq "$(printf '%s' "$CASE_STATUS" | awk '{print $2}')" "stage=done" "status shows that all phases completed"
case "$CASE_STATUS" in
  *'$('*|*'$RC'*) check 1 "the failing case also records no quoted shell literal" ;;
  *) check 0 "the failing case also records no quoted shell literal" ;;
esac

echo "status propagation: an early abort still writes a status file"
run_case replay_fail 0 3
check_eq "$CASE_RC" "3" "replay 3: the command exits 3"
check_eq "$(printf '%s' "$CASE_STATUS" | awk '{print $1}')" "exit=3" "status records the aborting exit code"
check_eq "$(printf '%s' "$CASE_STATUS" | awk '{print $2}')" "stage=replay" "status names the aborting phase"
check_eq "$(printf '%s' "$CASE_STATUS" | awk '{print $3}')" "checker_rc=unset" "status shows that the checker was never waited for"
case "$CASE_STATUS" in
  *'$('*|*'$RC'*) check 1 "the abort case also records no quoted shell literal" ;;
  *) check 0 "the abort case also records no quoted shell literal" ;;
esac

echo
if [ "$FAILURES" -eq 0 ]; then
  echo "root-state node-test harness: all $CHECKS checks passed"
  exit 0
fi
echo "root-state node-test harness: $FAILURES of $CHECKS checks failed"
exit 1
