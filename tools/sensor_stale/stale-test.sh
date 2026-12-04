#!/bin/bash
# Canonical stale test: repeated sessions, fresh simulator each time, fixed instrument set,
# evidence preserved, verdict fixed in advance.
#   PASS    = at least one session produced LATCH: sensor_stale, even when the same session
#             also hit a harness error
#   FAIL    = no sensor_stale in N sessions with no harness error
#   INVALID = no sensor_stale, but at least one session hit a harness error (not a result)
# Usage: N=6 OBS=60 ./stale-test.sh
#
# DDS interface (simulation diagnostic only): this run pins CycloneDDS to lo by default,
# because the host Wi-Fi egress blocks the publisher's sends and fakes sensor_stale
# (docs/reports/REPORT-sensor-stale.md section 10).  Limits of the default:
#   X2_DDS_IFACE=host            explicit opt-out: no pin, the host network
#   X2_DDS_IFACE=<iface>         pin that one interface instead of lo
#   X2_DDS_URI_ACCEPT=1          accept an inherited CYCLONEDDS_URI in the host opt-out
# A conflicting inherited CYCLONEDDS_URI is refused, never ignored.  The simulator must carry
# the same pin as the controller and the probes; sim.sh forwards it, and this driver verifies
# the running simulator's environment before it starts a session.
set -uo pipefail
N=${N:-6}; OBS=${OBS:-60}
REPO=$(cd "$(dirname "$0")/../.." && pwd)
CONTAINER="${X2_CONTAINER:-x2-humble}"
. "$REPO/tools/sensor_stale/dds_iface.sh"

hits=0; tilts=0; timeouts=0; result_errors=0; harness_errors=0; udp_unusable=0

reset_counts() {
  hits=0; tilts=0; timeouts=0; result_errors=0; harness_errors=0; udp_unusable=0
}

# Read the RXQ maximum of one session's udp.log.  UDP_RXQ is the largest `max` token in bytes,
# or "-" when the log does not support a session maximum.  UDP_INST names why, so a missing
# measurement is never presented as a measured zero:
#   ok        the log holds RXQ tokens from at least one mapped controller socket, and no
#             probe cap or probe crash ended it
#   truncated the probe wrote STOP reason=record_limit|byte_limit: it ended before the session,
#             so its maxima are partial and are not reported
#   fatal     the probe wrote FATAL: it raised, so its log ended early and its maxima are partial
#   no_socket every RXQ record reports sockets=0: the probe mapped no controller UDP socket,
#             so its total=0 max=0 is not a measurement
#   no_rxq    the log exists but holds no RXQ token (probe never had a target to sample)
#   missing   no udp.log at all
udp_status() {
  local log="$1" rxq
  UDP_INST=missing; UDP_RXQ=-
  [ -s "$log" ] || return 0
  if grep -qaE " STOP reason=(record_limit|byte_limit)" "$log"; then
    UDP_INST=truncated
    return 0
  fi
  # The probe writes FATAL in its exception path and then closes without a STOP record, so
  # the log ends early.  Check this before parsing RXQ: a readable RXQ inside a crashed log
  # is still a partial maximum.
  if grep -qaE "^[0-9.]+ mono=[0-9.]+ utc8=[^[:space:]]+ FATAL([[:space:]]|$)" "$log"; then
    UDP_INST=fatal
    return 0
  fi
  # sockets=0 means the probe had no controller UDP socket to read, so its zero is not a
  # measurement.  A record with sockets>=1 is a measurement, so only a log whose every
  # tokenised RXQ record has sockets=0 is no_socket.  A log without the token keeps the
  # previous rule.
  rxq=$(grep -aoE "RXQ total=[0-9]+ max=[0-9]+.*sockets=[0-9]+" "$log")
  if [ -n "$rxq" ] && ! printf '%s\n' "$rxq" | \
     awk '{for (i = 1; i <= NF; i++)
             if ($i ~ /^sockets=[0-9]+$/ && substr($i, 9) + 0 > 0) mapped = 1}
           END {exit !mapped}'; then
    UDP_INST=no_socket
    return 0
  fi
  UDP_RXQ=$(grep -aoE "RXQ total=[0-9]+ max=[0-9]+" "$log" 2>/dev/null | \
    awk '{print $3}' | cut -d= -f2 | sort -n | tail -1)
  if [ -n "$UDP_RXQ" ]; then UDP_INST=ok; else UDP_RXQ=-; UDP_INST=no_rxq; fi
}

expect_udp_status() {
  local name="$1" log="$2" want_inst="$3" want_rxq="$4"
  udp_status "$log"
  if [ "$UDP_INST" = "$want_inst" ] && [ "$UDP_RXQ" = "$want_rxq" ]; then
    echo "selftest PASS: $name"
    return 0
  fi
  echo "selftest FAIL: $name (inst=$UDP_INST rxq=$UDP_RXQ)" >&2
  return 1
}

# Classify one session from its exit code and controller log.  A real sensor_stale latch is
# a hit even when an unrelated evidence-copy failure also sets rc=3.  RES is the single
# result category; harness_errors counts rc=3 independently, so result counts still sum to N.
classify_session() {
  local rc="$1" log="$2" stale=0
  if grep -qa "LATCH: sensor_stale" "$log" 2>/dev/null; then stale=1; fi
  if [ "$rc" -eq 3 ]; then harness_errors=$((harness_errors + 1)); fi
  if [ "$stale" -eq 1 ]; then
    hits=$((hits + 1)); RES=STALE
  elif [ "$rc" -eq 1 ]; then
    tilts=$((tilts + 1)); RES=tilt
  elif [ "$rc" -eq 2 ]; then
    timeouts=$((timeouts + 1)); RES=timeout
  else
    result_errors=$((result_errors + 1)); RES=error
  fi
}

expect_classification() {
  local name="$1" rc="$2" log_text="$3" want_res="$4"
  local want_hits="$5" want_tilts="$6" want_timeouts="$7"
  local want_errors="$8" want_harness="$9"
  printf '%s\n' "$log_text" > "$SELFTEST_LOG"
  reset_counts
  classify_session "$rc" "$SELFTEST_LOG"
  if [ "$RES" = "$want_res" ] && [ "$hits" -eq "$want_hits" ] && \
     [ "$tilts" -eq "$want_tilts" ] && [ "$timeouts" -eq "$want_timeouts" ] && \
     [ "$result_errors" -eq "$want_errors" ] && [ "$harness_errors" -eq "$want_harness" ]; then
    echo "selftest PASS: $name"
    return 0
  fi
  echo "selftest FAIL: $name (res=$RES hits=$hits tilts=$tilts timeouts=$timeouts result_errors=$result_errors harness_errors=$harness_errors)" >&2
  return 1
}

# ---- DDS interface evidence (simulation only) -------------------------------------------
# The simulator is started by sim.sh, which forwards an inherited CYCLONEDDS_URI to the
# simulator process and to its own ROS probes.  The publisher must carry the same pin as the
# reader: a reader-only pin leaves the publisher on the host network, and that egress is the
# confirmed cause of the false latch.
sim_pid() {
  docker exec --user dev "$CONTAINER" bash -c 'ps -eo pid,args --no-headers' 2>/dev/null \
    | awk '$2 ~ /aima-sim-app$/ {print $1; exit}'
}

sim_dds_uri() {  # $1 simulator pid; prints its CYCLONEDDS_URI, nothing when it is unset
  docker exec -i --user dev "$CONTAINER" python3 - "$1" 2>/dev/null <<'PYSIMURI'
import sys
raw = open("/proc/%s/environ" % sys.argv[1], "rb").read().decode("utf-8", "replace")
for item in raw.split("\0"):
    if item.startswith("CYCLONEDDS_URI="):
        print(item.split("=", 1)[1])
        break
PYSIMURI
}

refuse_sim_pin() {  # $1 observed value, $2 value this run forwards
  echo "ERROR: refusing this run: the simulator's CYCLONEDDS_URI is '${1:-unset}', this run forwards '${2:-unset}'." >&2
  echo "       The pin must cover the publisher.  A reader-only pin leaves the publisher on the host" >&2
  echo "       network, where the egress blocks its sends and fakes sensor_stale." >&2
  if [ "$DDS_MODE" = pinned ]; then
    echo "       A run that really needs the host network opts out: X2_DDS_IFACE=host $0" >&2
  else
    echo "       Unset CYCLONEDDS_URI (and X2_DDS_URI_ACCEPT) and retry." >&2
  fi
}

# The session precondition, split out so the self-test can drive the refusal without a
# simulator.  $1 observed simulator URI, $2 the URI this run forwards.
verify_sim_pin() {
  [ "$1" = "$2" ] && return 0
  refuse_sim_pin "$1" "$2"
  return 2
}

# Resolution rules of the shared DDS resolver, and inertness of the sim.sh change.  Needs no
# container: the sim.sh check runs that script with a stub docker that prints its argv.
selftest_dds() {
  local failures=0
  expect_dds() {  # $1 name, $2 rc, $3 mode, $4 iface, $5 restriction, $6 forward, $7 source,
                  # $8 refusal fragment (empty: no refusal expected).  "*" skips a field,
                  # because a refusal happens before every field is meaningful.
    local name="$1" want_rc="$2" mode="$3" iface="$4" restriction="$5" forward="$6"
    local source="$7" msg="$8" rc=0
    field_ok() { [ "$1" = "*" ] || [ "$1" = "$2" ]; }
    dds_resolve || rc=1
    if [ "$rc" = "$want_rc" ] && field_ok "$mode" "$DDS_MODE" && field_ok "$iface" "$DDS_IFACE" && \
       field_ok "$restriction" "$DDS_RESTRICTION" && field_ok "$forward" "$DDS_FORWARD_URI" && \
       field_ok "$source" "$DDS_IFACE_SOURCE" && \
       { [ -z "$msg" ] || printf '%s' "$DDS_REFUSAL" | grep -qF -- "$msg"; }; then
      echo "selftest PASS: $name"
      return 0
    fi
    echo "selftest FAIL: $name (rc=$rc mode=$DDS_MODE iface=$DDS_IFACE restriction=$DDS_RESTRICTION forward=${DDS_FORWARD_URI:-} source=$DDS_IFACE_SOURCE refusal=${DDS_REFUSAL:-})" >&2
    return 1
  }
  ( unset X2_DDS_IFACE CYCLONEDDS_URI X2_DDS_URI_ACCEPT
    expect_dds "with no environment the interface defaults to lo" 0 pinned lo enabled "" default "" ) \
    || failures=1
  ( export X2_DDS_IFACE=wlan0; unset CYCLONEDDS_URI X2_DDS_URI_ACCEPT
    expect_dds "an explicit interface is pinned" 0 pinned wlan0 enabled "" X2_DDS_IFACE "" ) \
    || failures=1
  ( export X2_DDS_IFACE=host; unset CYCLONEDDS_URI X2_DDS_URI_ACCEPT
    expect_dds "X2_DDS_IFACE=host opts out of the pin" 0 host "" disabled "" X2_DDS_IFACE "" ) \
    || failures=1
  ( export X2_DDS_IFACE=host CYCLONEDDS_URI=file:///caller.xml; unset X2_DDS_URI_ACCEPT
    expect_dds "host with an inherited URI is refused" 1 "*" "*" "*" "*" "*" \
      "still restricts the DDS interface" ) || failures=1
  ( export X2_DDS_IFACE=host CYCLONEDDS_URI=file:///caller.xml X2_DDS_URI_ACCEPT=1
    expect_dds "X2_DDS_URI_ACCEPT=1 accepts the inherited URI in the host opt-out" 0 host "" \
      inherited file:///caller.xml X2_DDS_IFACE "" ) || failures=1
  ( unset X2_DDS_IFACE X2_DDS_URI_ACCEPT; export CYCLONEDDS_URI=file:///caller.xml
    expect_dds "a pinned interface refuses a conflicting inherited URI" 1 "*" "*" "*" "*" "*" \
      "X2_DDS_IFACE=host X2_DDS_URI_ACCEPT=1" ) || failures=1
  ( unset X2_DDS_IFACE CYCLONEDDS_URI; export X2_DDS_URI_ACCEPT=1
    expect_dds "X2_DDS_URI_ACCEPT=1 without an inherited URI is refused" 1 "*" "*" "*" "*" "*" \
      "no value to accept" ) || failures=1
  ( unset X2_DDS_IFACE CYCLONEDDS_URI; export X2_DDS_URI_ACCEPT=yes
    expect_dds "a non-boolean X2_DDS_URI_ACCEPT is refused" 1 "*" "*" "*" "*" "*" \
      "must be 0 or 1" ) || failures=1
  # A simulator that does not carry this run's pin is refused by the same function the run
  # uses, and the message names the opt-out.  No simulator is involved.
  if ( DDS_MODE=pinned
       out=$(verify_sim_pin "" "file:///work/x2_docker/stale-test/t/dds_cyclonedds.xml" 2>&1)
       rc=$?
       [ "$rc" = 2 ] && printf '%s' "$out" | grep -qF 'X2_DDS_IFACE=host' ) >/dev/null 2>&1; then
    echo "selftest PASS: a simulator without this run's pin is refused and names the opt-out"
  else
    echo "selftest FAIL: a simulator without this run's pin was not refused with the opt-out" >&2
    failures=1
  fi
  if ( DDS_MODE=pinned; verify_sim_pin "file:///same.xml" "file:///same.xml" ) >/dev/null 2>&1; then
    echo "selftest PASS: a simulator carrying this run's pin is accepted"
  else
    echo "selftest FAIL: a simulator carrying this run's pin was refused" >&2
    failures=1
  fi

  # sim.sh: the added forwarding is inert when CYCLONEDDS_URI is unset.  A stub docker puts
  # the exact composed argv of every docker call in a log; `robots` covers in_container and
  # `start` covers the launch line.
  local tmp
  tmp=$(mktemp -d) || { echo "selftest FAIL: mktemp -d" >&2; return 1; }
  mkdir -p "$tmp/stub"
  cat > "$tmp/stub/docker" <<'STUB'
#!/bin/bash
printf '%s\n' "$*" >> "$DOCKER_STUB_LOG"
case " $* " in
  *inspect*) echo true ;;
  *pgrep*X*vfb*) echo 4242 ;;
esac
exit 0
STUB
  chmod +x "$tmp/stub/docker"
  local uri="file:///tmp/dds_selftest.xml"
  sim_argv() {  # $1 sim.sh path, $2 subcommand, $3 set|unset; prints the composed argv lines
    local script="$1" sub="$2" mode="$3" log="$tmp/argv.log"
    : > "$log"
    if [ "$mode" = set ]; then
      env CYCLONEDDS_URI="$uri" X2_MODE_FILE="$tmp/last-mode" DOCKER_STUB_LOG="$log" \
        PATH="$tmp/stub:$PATH" bash "$script" "$sub" >/dev/null 2>&1
    else
      env -u CYCLONEDDS_URI X2_MODE_FILE="$tmp/last-mode" DOCKER_STUB_LOG="$log" \
        PATH="$tmp/stub:$PATH" bash "$script" "$sub" >/dev/null 2>&1
    fi
    cat "$log"
  }
  local robots_unset robots_set robots_norm start_unset start_set
  robots_unset=$(sim_argv "$REPO/sim.sh" robots unset)
  robots_set=$(sim_argv "$REPO/sim.sh" robots set)
  robots_norm=$(printf '%s\n' "$robots_set" | sed "s#-e CYCLONEDDS_URI=[^ ]* ##")
  if [ -n "$robots_unset" ] && [ "$robots_norm" = "$robots_unset" ] && \
     [ "$(printf '%s\n' "$robots_set" | grep -c -- "-e CYCLONEDDS_URI=$uri")" = 1 ]; then
    echo "selftest PASS: sim.sh in_container adds only the -e when the URI is set"
  else
    echo "selftest FAIL: sim.sh in_container composed argv changed beyond the added -e" >&2
    failures=1
  fi
  start_unset=$(sim_argv "$REPO/sim.sh" start unset | grep -- ' -d ')
  start_set=$(sim_argv "$REPO/sim.sh" start set | grep -- ' -d ')
  start_norm=$(printf '%s\n' "$start_set" | sed "s#-e CYCLONEDDS_URI=[^ ]* ##")
  if [ -n "$start_unset" ] && [ "$start_norm" = "$start_unset" ] && \
     [ "$(printf '%s\n' "$start_set" | grep -c -- "-e CYCLONEDDS_URI=$uri")" = 1 ]; then
    echo "selftest PASS: sim.sh launch adds only the -e when the URI is set"
  else
    echo "selftest FAIL: sim.sh launch composed argv changed beyond the added -e" >&2
    failures=1
  fi
  if git -C "$REPO" show HEAD:sim.sh > "$tmp/sim_head.sh" 2>/dev/null; then
    if [ "$(sim_argv "$tmp/sim_head.sh" robots unset)" = "$robots_unset" ] && \
       [ "$(sim_argv "$tmp/sim_head.sh" start unset | grep -- ' -d ')" = "$start_unset" ]; then
      echo "selftest PASS: sim.sh composes the same argv as HEAD when the URI is unset"
    else
      echo "selftest FAIL: sim.sh composes a different argv than HEAD when the URI is unset" >&2
      failures=1
    fi
  else
    echo "selftest SKIP: cannot read HEAD:sim.sh (no git history)"
  fi
  rm -rf "$tmp"
  return "$failures"
}

# Host-side self-test: the mixed latch/error case and the plain result categories.
selftest() {
  local failures=0
  SELFTEST_LOG=$(mktemp) || { echo "selftest FAIL: mktemp" >&2; return 1; }
  expect_classification "sensor_stale with evidence-copy error" 3 \
    "LATCH: sensor_stale (leg silent for 102 ms (limit 100 ms))" STALE 1 0 0 0 1 || failures=1
  expect_classification "evidence-copy error only" 3 "" error 0 0 0 1 1 || failures=1
  expect_classification "sensor_stale" 0 \
    "LATCH: sensor_stale (leg silent for 102 ms (limit 100 ms))" STALE 1 0 0 0 0 || failures=1
  expect_classification "tilt" 1 "LATCH: tilt_exceeded (12.3 deg)" tilt 0 1 0 0 0 || failures=1
  expect_classification "timeout" 2 "" timeout 0 0 1 0 0 || failures=1
  rm -f "$SELFTEST_LOG"
  # UDP log status: a cap-stopped probe is truncated, not a session maximum.
  UDP_DIR=$(mktemp -d) || { echo "selftest FAIL: mktemp -d" >&2; return 1; }
  printf '%s\n' \
    "1758000000.000 mono=1.000 utc8=2026-10-18T11:46:40.000+08:00 RXQ total=4096 max=4096 unit=socket_memory_bytes scope=controller_sockets sockets=4 max_inode=1 max_lport=1" \
    "1758000001.000 mono=2.000 utc8=2026-10-18T11:46:41.000+08:00 STOP reason=signal_15 pid=1 records=2 bytes=300 truncated=0" \
    > "$UDP_DIR/complete.log"
  printf '%s\n' \
    "1758000000.000 mono=1.000 utc8=2026-10-18T11:46:40.000+08:00 RXQ total=4096 max=4096 unit=socket_memory_bytes scope=controller_sockets sockets=4 max_inode=1 max_lport=1" \
    "1758000001.000 mono=2.000 utc8=2026-10-18T11:46:41.000+08:00 STOP reason=record_limit pid=1 records=400000 bytes=60000000 truncated=1" \
    > "$UDP_DIR/truncated.log"
  printf '%s\n' \
    "1758000001.000 mono=2.000 utc8=2026-10-18T11:46:41.000+08:00 STOP reason=byte_limit pid=1 records=9000 bytes=100663296 truncated=1" \
    > "$UDP_DIR/byte_limit.log"
  expect_udp_status "complete udp.log reports its RXQ maximum" \
    "$UDP_DIR/complete.log" ok 4096 || failures=1
  expect_udp_status "record-limit truncation reports no session maximum" \
    "$UDP_DIR/truncated.log" truncated - || failures=1
  expect_udp_status "byte-limit truncation reports no session maximum" \
    "$UDP_DIR/byte_limit.log" truncated - || failures=1
  expect_udp_status "absent udp.log reports no measurement" \
    "$UDP_DIR/absent.log" missing - || failures=1
  # Committed fixtures keep the two remaining classification defects deterministic: a FATAL
  # record next to a readable RXQ, and an RXQ record emitted with no mapped controller socket.
  FIXTURES=$(cd "$(dirname "$0")" && pwd)/fixtures
  expect_udp_status "FATAL record outranks its readable RXQ" \
    "$FIXTURES/udp_fatal_rxq.txt" fatal - || failures=1
  expect_udp_status "zero-socket RXQ is not a measured zero" \
    "$FIXTURES/udp_zero_socket_rxq.txt" no_socket - || failures=1
  # A zero-socket heartbeat before the controller's sockets appear must not hide a later
  # mapped-socket measurement of zero.
  printf '%s\n' \
    "1792295200.000 mono=1.000 utc8=2026-10-18T11:46:40.000+08:00 RXQ total=0 max=0 unit=socket_memory_bytes scope=controller_sockets sockets=0 max_inode=- max_lport=-" \
    "1792295201.000 mono=2.000 utc8=2026-10-18T11:46:41.000+08:00 RXQ total=0 max=0 unit=socket_memory_bytes scope=controller_sockets sockets=4 max_inode=1 max_lport=51136" \
    > "$UDP_DIR/zero_then_mapped.log"
  expect_udp_status "a later mapped-socket RXQ restores the measured zero" \
    "$UDP_DIR/zero_then_mapped.log" ok 0 || failures=1
  rm -rf "$UDP_DIR"
  selftest_dds || failures=1
  [ "$failures" -eq 0 ] && echo "selftest PASS: session classification, udp.log status and DDS interface"
  return "$failures"
}

if [ "${1:-}" = "--selftest" ]; then
  selftest
  exit $?
fi

# The pin is resolved before anything starts, so a refusal leaves no run directory.
if ! dds_resolve; then
  echo "ERROR: $DDS_REFUSAL" >&2
  exit 2
fi
# The generated XML pins one ROS domain, and sim.sh runs the simulator on the domain it
# derives from these same variables.  Any other domain would silently fall back to the
# default middleware configuration, i.e. to every interface.
if [ -n "${ROS_DOMAIN_ID:-}" ]; then
  ROS_DOMAIN_ID_SOURCE=ROS_DOMAIN_ID
elif [ -n "${X2_ROS_DOMAIN_ID:-}" ]; then
  ROS_DOMAIN_ID="$X2_ROS_DOMAIN_ID"
  ROS_DOMAIN_ID_SOURCE=X2_ROS_DOMAIN_ID
else
  ROS_DOMAIN_ID=0
  ROS_DOMAIN_ID_SOURCE=default
fi
case "$ROS_DOMAIN_ID" in
  ''|*[!0-9]*) echo "ERROR: ROS domain id must be a non-negative integer (got '$ROS_DOMAIN_ID')" >&2; exit 2 ;;
esac
export ROS_DOMAIN_ID
DDS_IFACE_LIST=""
if [ "$DDS_MODE" = pinned ]; then
  DDS_IFACE_LIST=$(docker exec --user dev "$CONTAINER" bash -c 'ls /sys/class/net' 2>/dev/null | tr '\n' ' ')
  [ -n "$DDS_IFACE_LIST" ] \
    || { echo "ERROR: cannot list network interfaces in container '$CONTAINER' (is it running?)" >&2; exit 2; }
  case " $DDS_IFACE_LIST " in
    *" $DDS_IFACE "*) ;;
    *) echo "ERROR: X2_DDS_IFACE='$DDS_IFACE' is not a network interface in $CONTAINER (available: $DDS_IFACE_LIST)" >&2; exit 2 ;;
  esac
fi
if [ "$DDS_MODE" = pinned ]; then DDS_LABEL="$DDS_IFACE"
elif [ -n "$DDS_FORWARD_URI" ]; then DDS_LABEL=host+inherited
else DDS_LABEL=host; fi

TS=$(date +%Y%m%d-%H%M%S)
OUT=$REPO/stale-test/$TS
DDS_CONFIG_HOST=""; DDS_CONFIG_SHA=""; DDS_CONFIG_CONT=""
if [ "$DDS_MODE" = pinned ]; then
  DDS_CONFIG_HOST="$OUT/dds_cyclonedds.xml"
  DDS_CONFIG_CONT="/work/x2_docker/stale-test/$TS/dds_cyclonedds.xml"
  DDS_FORWARD_URI="file://$DDS_CONFIG_CONT"
  # sim.sh forwards only an inherited CYCLONEDDS_URI, so the driver must export it before it
  # starts the simulator; every session child then receives the same value explicitly.
  export CYCLONEDDS_URI="$DDS_FORWARD_URI"
fi
mkdir -p "$OUT"
echo "run dir: $OUT"
echo "dds: iface=$DDS_LABEL restriction=$DDS_RESTRICTION source=$DDS_IFACE_SOURCE domain=$ROS_DOMAIN_ID (from $ROS_DOMAIN_ID_SOURCE) uri=${DDS_FORWARD_URI:-none}$( [ "$DDS_IFACE_SOURCE" = default ] && printf ' [default; X2_DDS_IFACE=host opts out]')"
if [ "$DDS_MODE" = pinned ]; then
  dds_out=$(python3 "$REPO/tools/sensor_stale/dds_config.py" \
      --iface "$DDS_IFACE" --domain "$ROS_DOMAIN_ID" --out "$DDS_CONFIG_HOST" 2>&1) \
    || { echo "ERROR: cannot generate the CycloneDDS config for X2_DDS_IFACE='$DDS_IFACE': $dds_out" >&2; exit 2; }
  DDS_CONFIG_SHA=$(printf '%s' "$dds_out" | python3 -c 'import json,sys; print(json.load(sys.stdin)["sha256"])') \
    || { echo "ERROR: cannot read the CycloneDDS config hash" >&2; exit 2; }
fi
python3 - "$OUT/dds.json" "$DDS_MODE" "$DDS_LABEL" "$DDS_RESTRICTION" "$DDS_IFACE_SOURCE" \
  "$ROS_DOMAIN_ID" "$DDS_FORWARD_URI" "$DDS_CONFIG_HOST" "$DDS_CONFIG_SHA" <<'PYDDSJSON' || exit 2
import json, sys
path, mode, iface, restriction, source, domain, uri, config, sha = sys.argv[1:10]
json.dump({"mode": mode, "iface": iface, "restriction": restriction,
           "iface_source": source, "ros_domain_id": int(domain),
           "cyclonedds_uri": uri or None, "config_path": config or None,
           "config_sha256": sha or None}, open(path, "w"), indent=2, sort_keys=True)
PYDDSJSON
printf 'session,result,latch,gap_max_us,rxq_max_bytes,witness_worst_ms,probe_held,hook_gap_max_ms,udp_inst,dds_iface\n' > "$OUT/summary.csv"
for i in $(seq 1 "$N"); do
  S="$OUT/s$i"; mkdir -p "$S"
  "$REPO/sim.sh" stop  >/dev/null 2>&1
  "$REPO/sim.sh" start --robot x2_suspended >/dev/null 2>&1
  sleep 12
  # Verify the publisher carries this run's pin before starting the reader.  A session on a
  # mismatched interface cannot receive data, and its result would describe the mismatch,
  # not the controller.
  spid=$(sim_pid)
  if [ -z "$spid" ]; then
    echo "ERROR: refusing session $i: no aima-sim-app in container '$CONTAINER' after sim.sh start" >&2
    "$REPO/sim.sh" stop >/dev/null 2>&1
    exit 2
  fi
  sim_uri=$(sim_dds_uri "$spid")
  if ! verify_sim_pin "$sim_uri" "$DDS_FORWARD_URI"; then
    "$REPO/sim.sh" stop >/dev/null 2>&1
    exit 2
  fi
  printf '%s\n' "${sim_uri:-unset}" > "$S/sim_dds.txt"
  SESSION_ENV=(--env OBS="$OBS" --env ROS_DOMAIN_ID="$ROS_DOMAIN_ID")
  if [ -n "$DDS_FORWARD_URI" ]; then SESSION_ENV+=(--env "CYCLONEDDS_URI=$DDS_FORWARD_URI"); fi
  docker exec --user dev "${SESSION_ENV[@]}" "$CONTAINER" bash /work/x2_docker/tools/sensor_stale/x2_stale_session.sh "/work/x2_docker/stale-test/$TS/s$i" > "$S/session.out" 2>&1
  rc=$?
  # The latch column shows the sensor_stale line when there is one, so it agrees with
  # the result class even if another latch line came first in latch.txt.
  latch=-
  if grep -qa "LATCH: sensor_stale" "$S/controller.log" 2>/dev/null; then
    latch=$(grep -a "LATCH: sensor_stale" "$S/controller.log" | head -1 | sed 's/.*LATCH: //' | cut -c1-60)
  elif [ -s "$S/latch.txt" ]; then
    latch=$(head -1 "$S/latch.txt" | sed 's/.*LATCH: //' | cut -c1-60)
  fi
  # gap_us: read the current session's evidence file.  The console carries receive_diagnostics
  # only when a latch occurs, so a console-derived maximum is 0 for a clean session and says
  # nothing about the stall.  No evidence means no measurement; do not invent one.
  gap=-
  if [ -s "$S/evidence.jsonl" ]; then
    gap=$(grep -aoE "gap_us=[0-9]+/[0-9]+" "$S/evidence.jsonl" 2>/dev/null | \
      awk -F/ '{if ($2 > m) m = $2} END {if (NR) print m}')
    [ -n "$gap" ] || gap=-
  fi
  # rxq is socket receive-queue memory in bytes, as x2_udp_probe.py reports it.  A log the
  # probe cap truncated holds partial maxima, so it reports "-" and an explicit status.
  udp_status "$S/udp.log"
  rxq=$UDP_RXQ
  inst=$UDP_INST
  case "$inst" in
    ok) ;;
    truncated)
      echo "WARNING: session $i udp.log was truncated by the probe cap ($(grep -aoE 'STOP reason=[a-z_]+' "$S/udp.log" | tail -1)); rxq_max_bytes is not a session maximum"
      udp_unusable=$((udp_unusable + 1)) ;;
    *)
      echo "WARNING: session $i udp.log status=$inst; rxq_max_bytes not measured"
      udp_unusable=$((udp_unusable + 1)) ;;
  esac
  wit=-
  if [ -s "$S/wit.log" ]; then
    wit=$(grep -aoE "worst=[0-9.]+ms" "$S/wit.log" 2>/dev/null | \
      cut -d= -f2 | tr -d 'ms' | sort -n | tail -1)
    [ -n "$wit" ] || wit=-
  fi
  # pause evidence: a non-empty pause log proves the probe ran; 0 HELD lines is then a
  # measured zero.  No log, or an empty one, is missing evidence and stays "-".
  held=-
  for pause_log in "$S"/pause_*.log; do
    [ -s "$pause_log" ] || continue
    if [ "$held" = "-" ]; then held=0; fi
    held=$((held + $(grep -ac HELD "$pause_log")))
  done
  classify_session "$rc" "$S/controller.log"
  res=$RES
  # hook: simulator-shim heartbeat, written by the bandhook shim in the simulator's mj_step
  # path.  Informational only: it never changes the result class.  The value is the largest
  # measured gap between heartbeat updates (a completed interval or an open silence); "-"
  # means no hook log or no measured gap, i.e. not measured.
  hook=-
  if [ -s "$S/hook.log" ]; then
    hook=$(grep -aoE "(interval|silent)_ms=[0-9.]+" "$S/hook.log" 2>/dev/null | \
      cut -d= -f2 | sort -n | tail -1)
    [ -n "$hook" ] || hook=-
  fi
  printf '%s,%s,%s,%s,%s,%s,%s,%s,%s,%s\n' "$i" "$res" "${latch:--}" "$gap" "$rxq" "$wit" "$held" "$hook" "$inst" "$DDS_LABEL" >> "$OUT/summary.csv"
  gap_display=$gap; [ "$gap" = "-" ] || gap_display="${gap}us"
  wit_display=$wit; [ "$wit" = "-" ] || wit_display="${wit}ms"
  hook_display=$hook; [ "$hook" = "-" ] || hook_display="${hook}ms"
  echo "session $i: $res  gap_max=${gap_display}  rxq_max_bytes=${rxq} (udp=${inst})  witness=${wit_display}  held=${held}  hook_gap=${hook_display}"
done
echo
echo "===== SUMMARY ($N sessions) ====="
cat "$OUT/summary.csv"
echo "stale=$hits tilt=$tilts timeout=$timeouts error=$result_errors"
echo "harness_errors=$harness_errors (rc=3; counted separately from result categories)"
if [ "$udp_unusable" -gt 0 ]; then
  echo "INSTRUMENTATION: udp rxq_max_bytes unusable in $udp_unusable of $N sessions (see udp_inst in summary.csv; truncated = probe cap, fatal = probe raised, no_socket = no mapped controller socket)"
fi
if [ "$hits" -gt 0 ]; then
  echo "VERDICT: PASS - the test observes sensor_stale"
elif [ "$harness_errors" -gt 0 ] || [ "$result_errors" -gt 0 ]; then
  echo "VERDICT: INVALID - harness_errors=$harness_errors result_errors=$result_errors; a negative result is not established"
else
  echo "VERDICT: FAIL - no sensor_stale observed in $N sessions"
fi
