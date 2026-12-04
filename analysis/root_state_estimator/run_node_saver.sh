#!/usr/bin/env bash
# Run the KF node against a replayed capture while saving its published state, so
# the node's own output can be analysed (not only compared).
#
#   analysis/root_state_estimator/run_node_saver.sh <streams.npz> <output-dir>
#
# Reuses the container contract of run_node_test.sh: paths must live under ~/projects.
set -euo pipefail

STREAMS="${1:?usage: run_node_saver.sh <streams.npz> <output-dir>}"
OUTDIR="${2:?usage: run_node_saver.sh <streams.npz> <output-dir>}"
mkdir -p "$OUTDIR"
rm -f "$OUTDIR/state.csv" "$OUTDIR/node.log" "$OUTDIR/replay.log"
STREAMS_ABS="$(realpath "$STREAMS")"
OUTDIR_ABS="$(realpath "$OUTDIR")"

HOST_PREFIX="$HOME/projects"
container_path() {
  case "$1" in
    "$HOST_PREFIX"/*) echo "/work/${1#"$HOST_PREFIX"/}" ;;
    *) echo "error: $1 is not under $HOST_PREFIX, which is what the container mounts" >&2; exit 1 ;;
  esac
}
STREAMS_C="$(container_path "$STREAMS_ABS")"
OUTDIR_C="$(container_path "$OUTDIR_ABS")"

set +e
docker run --rm --name x2-kf-saver \
  -e ROS_DOMAIN_ID=66 \
  -v "$HOME/projects":/work \
  "${X2_KF_TEST_IMAGE:-x2-humble:latest}" bash -lc "
    set +u
    source /opt/ros/humble/setup.bash
    set -u
    cd /work/x2_docker/analysis/root_state_estimator
    python3 root_state_kf_node.py > '${OUTDIR_C}/node.log' 2>&1 &
    NODE_PID=\$!
    sleep 3
    python3 save_node_output.py --seconds 200 --out '${OUTDIR_C}/state.csv' > '${OUTDIR_C}/saver.log' 2>&1 &
    SAVER_PID=\$!
    python3 replay_capture.py --streams '${STREAMS_C}' --speed 1.0 > '${OUTDIR_C}/replay.log' 2>&1
    wait \$SAVER_PID
    kill -INT \$NODE_PID 2>/dev/null || true
    sleep 2
    kill -TERM \$NODE_PID 2>/dev/null || true
    exit 0
  " 2>&1 | tail -3
RC=${PIPESTATUS[0]}
echo "[run_node_saver] container exit $RC"
tail -2 "$OUTDIR_ABS/node.log" 2>/dev/null || true
tail -1 "$OUTDIR_ABS/saver.log" 2>/dev/null || true
exit $RC
