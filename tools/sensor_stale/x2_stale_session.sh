#!/bin/bash
# ONE session of the canonical stale test (runs inside the container).
# Arg: output directory.  Exit: 0 = observed sensor_stale, 1 = tilt_exceeded,
# 2 = timeout with no latch, 3 = harness error (including missing current-run evidence).
set -uo pipefail

# receive_debug.cc prints this exact line to the controller console:
#   receive debug: <path> (1 Hz plus bounded stall transitions; 16 MiB/3600 snapshots maximum)
# Only <path> is the log; the parenthetical is a description.  Keep the suffix exact so a
# changed or older console format fails as a harness error instead of selecting a wrong path.
RECEIVE_DEBUG_SUFFIX=" (1 Hz plus bounded stall transitions; 16 MiB/3600 snapshots maximum)"
parse_receive_debug_path() {
  local line
  line=$(sed -n 's/^receive debug: //p' "$1" | tail -n 1)
  case "$line" in
    *"$RECEIVE_DEBUG_SUFFIX") printf '%s\n' "${line%"$RECEIVE_DEBUG_SUFFIX"}" ;;
    *) : ;;
  esac
}

# Fallback cleanup for probes that an earlier session left behind.  PIDS covers the probes
# this session started; this pattern also finds orphans.  The [x] keeps the grep that
# evaluates the pattern from matching its own command line, and each alternative names a
# probe script: `pause_probe` and `udp_probe` carry an underscore before `probe`, while
# `simprobe` and `schedprobe` do not.
PROBE_KILL_RE='[x]2_(pause_probe|udp_probe|simprobe|schedprobe)|[x]2_hook_probe|[x]2_witness[.]py'
probe_pids() {
  grep -E "$PROBE_KILL_RE" | awk '{print $1}'
}

# Host-side self-test of the console-line parser and the cleanup pattern.  It needs no
# container, ROS, or controller.
if [ "${1:-}" = "--selftest" ]; then
  SCRIPT_DIR=$(cd "$(dirname "$0")" && pwd)
  fixture="$SCRIPT_DIR/fixtures/receive_debug_console.txt"
  expected="logs/hardware_runs/receive-debug-4242-123456789.log"
  got=$(parse_receive_debug_path "$fixture")
  if [ "$got" != "$expected" ]; then
    echo "selftest FAIL: receive-debug path '$got' != '$expected'" >&2
    exit 1
  fi
  # A line without the exact controller suffix is not this format; it must not be
  # accepted with the description still attached.
  got=$(parse_receive_debug_path <(printf 'receive debug: %s\n' "$expected"))
  if [ -n "$got" ]; then
    echo "selftest FAIL: accepted receive-debug line without the controller suffix: '$got'" >&2
    exit 1
  fi
  # The fallback pattern must select all six probe scripts and neither the session shell
  # nor the grep process whose command line holds the pattern text.
  ps_listing=$(printf '%s\n' \
    " 4101 python3 /work/x2_docker/tools/sensor_stale/x2_pause_probe.py A" \
    " 4102 python3 /work/x2_docker/tools/sensor_stale/x2_udp_probe.py --interval-ms 10 /tmp/one/udp.log" \
    " 4103 python3 /work/x2_docker/tools/sensor_stale/x2_schedprobe.py" \
    " 4104 python3 /work/x2_docker/tools/sensor_stale/x2_simprobe.py" \
    " 4105 python3 /work/x2_docker/tools/sensor_stale/x2_hook_probe.py" \
    " 4106 python3 /work/x2_docker/tools/sensor_stale/x2_witness.py" \
    " 4107 /bin/bash /work/x2_docker/tools/sensor_stale/x2_stale_session.sh /tmp/one" \
    " 4108 grep -E [x]2_(pause_probe|udp_probe|simprobe|schedprobe)|[x]2_hook_probe|[x]2_witness[.]py")
  got=$(printf '%s\n' "$ps_listing" | probe_pids | tr '\n' ' ')
  if [ "$got" != "4101 4102 4103 4104 4105 4106 " ]; then
    echo "selftest FAIL: probe cleanup pattern selected '$got'" >&2
    exit 1
  fi
  echo "selftest PASS: receive-debug path '$expected' and probe cleanup pattern"
  exit 0
fi

OUT=${1:?outdir}
OBS=${OBS:-60}
mkdir -p "$OUT"
# A reused output directory must not keep a previous attempt's evidence copy: a failed
# selection would otherwise leave a readable file that looks like this session's result.
# x2_udp_probe.py and x2_hook_probe.py create their logs with O_EXCL, so a stale file also
# stops the probe.
if ! rm -f "$OUT/evidence.jsonl" "$OUT/receive-debug.log" "$OUT/latch.txt" "$OUT/session_start.txt" "$OUT/udp.log" "$OUT/udp_probe.err" "$OUT/hook.log" "$OUT/dds.txt"; then
  echo "harness: cannot remove previous session files in $OUT" >&2
  exit 3
fi
export X2_PROBE_DIR="$OUT"
# The driver forwards one CycloneDDS configuration, so the controller and every probe read the
# same interface; the SIMULATION default is loopback because the host Wi-Fi egress blocks the
# publisher's sends (docs/reports/REPORT-sensor-stale.md section 10).  CycloneDDS falls back to
# its default all-interface configuration when a file:// URI does not exist, so a missing file
# is a harness error here and never a silent default.
if [ -n "${CYCLONEDDS_URI:-}" ]; then
  export CYCLONEDDS_URI
  case "$CYCLONEDDS_URI" in
    file://*)
      [ -f "${CYCLONEDDS_URI#file://}" ] \
        || { echo "harness: CYCLONEDDS_URI file is missing: ${CYCLONEDDS_URI#file://}" >&2; exit 3; }
      ;;
  esac
fi
if ! printf '%s\n' "${CYCLONEDDS_URI:-unset}" > "$OUT/dds.txt"; then
  echo "harness: cannot record the DDS interface in $OUT/dds.txt" >&2
  exit 3
fi
echo "harness: CYCLONEDDS_URI=${CYCLONEDDS_URI:-unset}"
# turn on the receive-debug logger that is already built into the controller
# (receive_debug.cc); the controller prints the log path to its console.
export X2_RECEIVE_DEBUG=1
set +u; . /opt/ros/humble/setup.bash; set -u
AK=/home/dev/union_aimdk_msgs/prebuilt_x86_64
export AMENT_PREFIX_PATH=$AK:${AMENT_PREFIX_PATH:-} CMAKE_PREFIX_PATH=$AK:/usr/local
export LD_LIBRARY_PATH=$AK/lib:${LD_LIBRARY_PATH:-} PYTHONPATH=$AK/local/lib/python3.10/dist-packages:${PYTHONPATH:-}
export X2_WORKSPACE_SETUP=/tmp/final-install/setup.bash
cd /work/x2_docker || exit 3
CONTROLLER_DIR=/work/x2_docker/x2_controller/x2_rl_deploy_controller
D="$CONTROLLER_DIR/logs/hardware_runs"

# The controller writes events_<run_id>.jsonl only in EvidenceLog::Finalize, i.e. on
# shutdown.  The first record is its startup event, whose "t" is a wall-clock epoch.  The
# session start epoch recorded below is therefore the authority for "this session": a file
# left by an earlier run can be newer than nothing at all, so mtime alone is not enough.
first_event_epoch() {
  sed -n '1s/.*"t": *\([0-9][0-9]*\(\.[0-9][0-9]*\)\?\).*/\1/p' "$1"
}
epoch_is_current() {
  local t="$1"
  [ -n "$t" ] || return 1
  awk -v t="$t" -v start="$SESSION_START" 'BEGIN { exit !(t + 0 >= start + 0) }'
}
evidence_is_current() { epoch_is_current "$(first_event_epoch "$1")"; }

PIDS=""
cleanup() {
  for p in $PIDS; do kill -KILL "$p" 2>/dev/null; done
  for p in $(ps -eo pid,args --no-headers | probe_pids); do kill -KILL "$p" 2>/dev/null; done
  for p in $(ps -eo pid,args --no-headers | grep '[x]2_rl_deploy_controller --config' | awk '{print $1}'); do kill -INT "$p" 2>/dev/null; done
  sleep 3
  for p in $(ps -eo pid,args --no-headers | grep '[x]2_rl_deploy_controller --config' | awk '{print $1}'); do kill -KILL "$p" 2>/dev/null; done
}
trap cleanup EXIT
cleanup; sleep 1
# The probe samples the controller's UDP sockets every 10 ms: the 100 ms default cannot
# resolve the ~100 ms queue excursion this test targets.  stale-test.sh reads the RXQ token,
# which this mode keeps unchanged.  stderr is kept in udp_probe.err: it holds the probe's
# refusal message (exit 2) and any traceback, which the session must not discard.
python3 /work/x2_docker/tools/sensor_stale/x2_udp_probe.py --interval-ms 10 "$OUT/udp.log" >/dev/null 2>"$OUT/udp_probe.err" & PIDS="$PIDS $!"
python3 /work/x2_docker/tools/sensor_stale/x2_schedprobe.py >/dev/null 2>&1 & PIDS="$PIDS $!"
python3 /work/x2_docker/tools/sensor_stale/x2_simprobe.py >/dev/null 2>&1 & PIDS="$PIDS $!"
python3 /work/x2_docker/tools/sensor_stale/x2_witness.py >/dev/null 2>&1 & PIDS="$PIDS $!"
python3 /work/x2_docker/tools/sensor_stale/x2_pause_probe.py A >/dev/null 2>&1 & PIDS="$PIDS $!"
python3 /work/x2_docker/tools/sensor_stale/x2_hook_probe.py >/dev/null 2>&1 & PIDS="$PIDS $!"
sleep 3
rm -f "$OUT/keys"; mkfifo "$OUT/keys"; exec 9<>"$OUT/keys"
SESSION_START=$(date +%s.%N)
printf '%s\n' "$SESSION_START" > "$OUT/session_start.txt"
./start_controller.sh --config x2_sim_harness.yaml < "$OUT/keys" > "$OUT/controller.log" 2>&1 &
L="$OUT/controller.log"
for i in $(seq 1 60); do grep -qa "a then 3" "$L" && break; grep -qa "refusing to launch" "$L" && exit 3; sleep 1; done
grep -qa "a then 3" "$L" || { echo "SESSION_RESULT rc=3 controller never reached its menu"; exit 3; }
printf '2' >&9; sleep 7
printf 'a' >&9; sleep 0.6; printf '3' >&9; sleep 0.8
printf 'a' >&9; sleep 0.6; printf '6' >&9
for _ in $(seq 1 $((OBS * 5))); do grep -qa LATCH "$L" && break; sleep 0.2; done
grep -a LATCH "$L" > "$OUT/latch.txt" 2>/dev/null

# Stop the controller before touching the evidence directory: only Finalize writes the
# current run's events file, so a copy taken while the controller is alive selects the
# PREVIOUS run's file.  Keep the existing cleanup exactly as it is, then disarm the trap so
# a later exit cannot signal an already-finished session.
cleanup
trap - EXIT

rc=2
if grep -qa "LATCH: sensor_stale" "$L"; then rc=0; elif grep -qa "LATCH:" "$L"; then rc=1; fi
harness_ok=1

# receive-debug log: exact path printed by the controller, never a directory scan.
debug_path=$(parse_receive_debug_path "$L")
if [ -z "$debug_path" ]; then
  echo "harness: controller did not report a receive-debug log path (X2_RECEIVE_DEBUG=1)"
  harness_ok=0
else
  case "$debug_path" in
    /*) ;;
    *) debug_path="$CONTROLLER_DIR/$debug_path" ;;  # evidence.dir is relative to the controller directory
  esac
  if [ ! -s "$debug_path" ]; then
    echo "harness: receive-debug log is missing or empty: $debug_path"
    harness_ok=0
  elif ! cp -- "$debug_path" "$OUT/receive-debug.log"; then
    echo "harness: cannot copy receive-debug log: $debug_path"
    harness_ok=0
  else
    debug_start_us=$(sed -n '1s/.*start_system_us=\([0-9][0-9]*\).*/\1/p' "$OUT/receive-debug.log")
    if [ -z "$debug_start_us" ] || \
       ! awk -v us="$debug_start_us" -v start="$SESSION_START" 'BEGIN { exit !(us / 1000000 >= start + 0) }'; then
      echo "harness: receive-debug log is not from this session (start_system_us=${debug_start_us:-unreadable}, session_start=$SESSION_START)"
      harness_ok=0
    else
      echo "harness: receive-debug=$(basename "$debug_path") bytes=$(stat -c %s "$OUT/receive-debug.log") start_system_us=$debug_start_us"
    fi
  fi
fi

# events file: consider only files modified after the session-start marker, and accept one
# only when its first event epoch is not earlier than the recorded session start.
current_events=""
current_first_t=""
for candidate in "$D"/events_*.jsonl; do
  [ -f "$candidate" ] || continue
  [ "$candidate" -nt "$OUT/session_start.txt" ] || continue
  first_t=$(first_event_epoch "$candidate")
  if ! epoch_is_current "$first_t"; then
    echo "harness: ignored events file from an earlier session: $(basename "$candidate") first_event_t=${first_t:-unreadable}"
    continue
  fi
  if [ -z "$current_events" ] || \
     awk -v a="$first_t" -v b="$current_first_t" 'BEGIN { exit !(a + 0 > b + 0) }'; then
    current_events="$candidate"
    current_first_t="$first_t"
  fi
done
if [ -z "$current_events" ]; then
  echo "harness: no events_*.jsonl from this session in $D (session_start=$SESSION_START)"
  harness_ok=0
elif ! cp -- "$current_events" "$OUT/evidence.jsonl"; then
  echo "harness: cannot copy current events file: $current_events"
  harness_ok=0
elif ! evidence_is_current "$OUT/evidence.jsonl"; then
  rm -f "$OUT/evidence.jsonl"
  echo "harness: copied events file is not from this session: $current_events"
  harness_ok=0
else
  echo "harness: evidence=$(basename "$current_events") first_event_t=$current_first_t bytes=$(stat -c %s "$OUT/evidence.jsonl")"
fi

# Simulator-shim heartbeat: informational only.  /tmp/x2_hook_state is written by the
# bandhook shim in the simulator's mj_step path; it is not a publisher measurement.  The
# block never sets harness_ok and never changes rc: a missing or gapped hook.log means
# "heartbeat not measured", not a harness fault.
if [ -s "$OUT/hook.log" ]; then
  echo "harness: hook.log heartbeat=$(grep -ac ' HEARTBEAT ' "$OUT/hook.log") stale=$(grep -ac ' STALE ' "$OUT/hook.log") missing=$(grep -ac ' MISSING ' "$OUT/hook.log")"
else
  echo "harness: hook.log missing; simulator-shim heartbeat not measured"
fi

# UDP probe stderr: kept as evidence, never a verdict.  A refused interval or a probe failure
# writes here, and the log then holds no session maximum for rxq.
if [ -s "$OUT/udp_probe.err" ]; then
  echo "harness: udp_probe.err bytes=$(stat -c %s "$OUT/udp_probe.err") first=$(head -1 "$OUT/udp_probe.err" | cut -c1-140)"
else
  echo "harness: udp_probe.err empty; udp probe wrote no stderr"
fi

[ "$harness_ok" -eq 1 ] || rc=3
exec 9>&-
rm -f "$OUT/keys"
echo "SESSION_RESULT rc=$rc latch=$(head -1 "$OUT/latch.txt" 2>/dev/null | sed 's/.*LATCH: //' | cut -c1-52)"
exit $rc
