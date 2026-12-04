#!/usr/bin/env bash
# Run the root-state KF node against a replayed capture inside the x2-humble
# container, and check its output.  Needs no robot.
#
#   analysis/root_state_estimator/run_node_test.sh <streams.npz> <output-dir>
#
# The container sees only ~/projects, so both paths must live under it.
set -euo pipefail

STREAMS="${1:?usage: run_node_test.sh <streams.npz> <output-dir>}"
OUTDIR="${2:?usage: run_node_test.sh <streams.npz> <output-dir>}"
SPEED="${SPEED:-1.0}"   # 1.0 = real time, the timing the robot has
mkdir -p "$OUTDIR"
STREAMS_ABS="$(realpath "$STREAMS")"
OUTDIR_ABS="$(realpath "$OUTDIR")"

# The container mounts ~/projects at /work, so translate host paths.
HOST_PREFIX="$HOME/projects"
container_path() {
  case "$1" in
    "$HOST_PREFIX"/*) echo "/work/${1#"$HOST_PREFIX"/}" ;;
    *) echo "error: $1 is not under $HOST_PREFIX, which is what the container mounts" >&2; exit 1 ;;
  esac
}
STREAMS_C="$(container_path "$STREAMS_ABS")"
OUTDIR_C="$(container_path "$OUTDIR_ABS")"

# Use a non-login shell. The image's .bash_logout calls clear_console without a terminal;
# with set -e that can change an otherwise successful checker exit from 0 to 1.
set +e
docker run --rm --name x2-kf-node-test \
  -e ROS_DOMAIN_ID=61 \
  -v "$HOME/projects":/work \
  "${X2_KF_TEST_IMAGE:-x2-humble:latest}" bash -c "
    set -e
    # Status propagation.  The container records how it ended in one always-written file, so a
    # non-zero command exit can always be attributed.  The fields are: exit, the container's own
    # exit code; stage, the phase that was running; checker_rc, the checker's exit code (unset
    # until the checker has been waited for); node, the node's liveness at that moment.
    # The EXIT trap fires on every path, including an early abort under set -e, so the file is
    # never missing.  The former version wrote quoted shell literals there and recorded nothing.
    STAGE=start
    final_status() {
      local rc=\$?
      local node=node-gone
      if [ -n \"\${NODE_PID:-}\" ] && kill -0 \"\$NODE_PID\" 2>/dev/null; then node=node-alive; fi
      printf 'exit=%s stage=%s checker_rc=%s node=%s\n' \"\$rc\" \"\${STAGE:-unset}\" \
        \"\${RC:-unset}\" \"\$node\" > '${OUTDIR_C}/container_rc' || true
      exit \"\$rc\"
    }
    trap final_status EXIT
    source /opt/ros/humble/setup.bash
    cd /work/x2_docker/analysis/root_state_estimator
    STAGE=node_start
    python3 root_state_kf_node.py --duration $((30 * 60)) > '${OUTDIR_C}/node.log' 2>&1 &
    NODE_PID=\$!
    sleep 3
    STAGE=checker_start
    python3 check_kf_node.py --streams '${STREAMS_C}' \
      --timeout \$((90 + 180 / ${SPEED%%.*})) \
      --tol-pos '${TOL_POS:-0.05}' --tol-vel '${TOL_VEL:-0.02}' \
      > '${OUTDIR_C}/check.log' 2>&1 &
    CHECK_PID=\$!
    STAGE=replay
    python3 replay_capture.py --streams '${STREAMS_C}' --speed ${SPEED} > '${OUTDIR_C}/replay.log' 2>&1
    STAGE=wait_checker
    set +e
    wait \$CHECK_PID
    RC=\$?
    set -e
    STAGE=stop_node
    kill -INT \$NODE_PID 2>/dev/null || true
    sleep 2
    kill -TERM \$NODE_PID 2>/dev/null || true
    STAGE=done
    exit \$RC
  "
RC=$?
echo "[run_node_test] container exit $RC"
# The container's own status record: exit code, the phase that was running, the checker's exit
# code and the node's liveness.  Always present, because the container writes it from an EXIT trap.
cat "$OUTDIR_ABS/container_rc" 2>/dev/null || echo "[run_node_test] container_rc missing"
cat "$OUTDIR_ABS/check.log" 2>/dev/null || true
echo "--- node summary ---"
tail -3 "$OUTDIR_ABS/node.log" 2>/dev/null || true
exit $RC
