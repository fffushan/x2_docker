#!/usr/bin/env bash
# Verify the KF node's consumer watchdog inside the x2-humble container.
#
#   analysis/root_state_estimator/run_watchdog_test.sh <streams.npz> <output-dir>
#
# Case A: no consumer ever appears        -> stop after --no-subscriber-grace
# Case B: a consumer appears, then leaves -> keep running while it is present,
#                                            stop after --no-subscriber-timeout
# The diagnostics JSON must carry the consumer count.
set -euo pipefail

STREAMS="${1:?usage: run_watchdog_test.sh <streams.npz> <output-dir>}"
OUTDIR="${2:?usage: run_watchdog_test.sh <streams.npz> <output-dir>}"
mkdir -p "$OUTDIR"
# Never let a previous run satisfy the checks.
rm -f "$OUTDIR"/case-a.log "$OUTDIR"/case-b.log "$OUTDIR"/consumer.log \
      "$OUTDIR"/watchdog.log "$OUTDIR"/replay.log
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
docker run --rm --name x2-kf-watchdog-test \
  -e ROS_DOMAIN_ID=62 \
  -v "$HOME/projects":/work \
  "${X2_KF_TEST_IMAGE:-x2-humble:latest}" bash -lc "
    set +u
    source /opt/ros/humble/setup.bash
    set -u
    cd /work/x2_docker/analysis/root_state_estimator
    python3 replay_capture.py --streams '${STREAMS_C}' --speed 4 > '${OUTDIR_C}/replay.log' 2>&1 &
    RP=\$!
    sleep 2

    echo 'CASE_A_START'
    python3 root_state_kf_node.py --no-subscriber-grace 3 --no-subscriber-timeout 2 \
      > '${OUTDIR_C}/case-a.log' 2>&1
    echo \"CASE_A exit=\$?\"

    echo 'CASE_B_START'
    python3 root_state_kf_node.py --no-subscriber-grace 60 --no-subscriber-timeout 3 \
      > '${OUTDIR_C}/case-b.log' 2>&1 &
    NP=\$!
    sleep 4
    kill -0 \$NP 2>/dev/null && echo 'CASE_B before_first_consumer=alive' || echo 'CASE_B before_first_consumer=EXITED'

    python3 /work/x2_docker/analysis/root_state_estimator/watchdog_consumer.py --seconds 6 \
      > '${OUTDIR_C}/consumer.log' 2>&1 &
    CP=\$!
    sleep 3
    kill -0 \$NP 2>/dev/null && echo 'CASE_B with_consumer=alive' || echo 'CASE_B with_consumer=EXITED'
    wait \$CP
    echo 'CASE_B consumer_left'
    wait \$NP
    echo \"CASE_B exit=\$?\"

    kill -INT \$RP 2>/dev/null || true
    exit 0
  " 2>&1 | tee "$OUTDIR_ABS/watchdog.log"
RC=${PIPESTATUS[0]}
echo "[run_watchdog_test] container exit $RC"

python3 - "$OUTDIR_ABS" "$RC" <<'PY'
import json, pathlib, re, sys
d = pathlib.Path(sys.argv[1])
container_rc = int(sys.argv[2])
log = (d / "watchdog.log").read_text()
ok = True
def check(name, cond, detail=""):
    global ok
    print(f"{'PASS' if cond else 'FAIL'}  {name}{('  ' + detail) if detail else ''}")
    ok = ok and cond

a = (d / "case-a.log").read_text()
b = (d / "case-b.log").read_text()
check("container exit code 0", container_rc == 0, f"rc={container_rc}")
check("case A stopped on the grace limit", "no subscriber since start" in a, a.strip().splitlines()[-2][:80] if len(a.strip().splitlines()) > 1 else "")
check("case A still published a summary", "published" in a)
check("case B did not stop before its first consumer", "CASE_B before_first_consumer=alive" in log)
check("case B stayed alive with a consumer", "CASE_B with_consumer=alive" in log)
check("case B stopped on the lost-consumer limit", "no subscriber for" in b)
check("case B exit code 0", "CASE_B exit=0" in log, re.search(r"CASE_B exit=\d+", log).group(0) if re.search(r"CASE_B exit=\d+", log) else "")
cons = (d / "consumer.log").read_text()
diags = [json.loads(l[5:]) for l in cons.splitlines() if l.startswith("DIAG ")]
check("diagnostics carried consumers>0", bool(diags) and all(dg.get("consumers", 0) > 0 for dg in diags),
      f"{len(diags)} diagnostics, consumers={[dg.get('consumers') for dg in diags][:3]}")
seen = re.search(r"odom seen=(\d+)", cons)
check("consumer received odometry while it was subscribed", bool(seen) and int(seen.group(1)) > 0, seen.group(0) if seen else "")
print("OK" if ok else "FAILED")
sys.exit(0 if ok else 1)
PY
