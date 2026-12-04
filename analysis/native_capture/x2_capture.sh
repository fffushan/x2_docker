#!/usr/bin/env bash
#
# x2_capture.sh — Stage A capture of the X2 native controller, for the hardware
# controller plan (see HARDWARE_CONTROLLER_DESIGN.md §6).
#
# Runs ON the robot's development computer (PC2), never on the motion-control computer.
# It is read-only with respect to robot motion: it subscribes to HAL/MC topics and
# publishes only on our own /x2_capture/* channels.
#
#   ./x2_capture.sh check                       # preflight: types, topics, disk, mode
#   ./x2_capture.sh start --label standing      # start a capture session
#   ./x2_capture.sh mark "native:damping"       # mark an event (from any shell)
#   ./x2_capture.sh damping|standing|move-start|move-stop
#   ./x2_capture.sh stop [--dir DIR]            # finalize bag + manifest
#   ./x2_capture.sh info [DIR]                  # summarize a capture
#   ./x2_capture.sh list                        # list captures
#
# Options: --label L --out DIR --dir DIR --duration S --with-optional --compress
#          --no-poller --force --allow-partial
#
# `--with-optional` adds the system-identification topics in topics_optional.txt (leg odometry,
# commanded locomotion velocity, power state, the fusion UWB pose, the planner velocity).  The D5
# estimator output `/x2_root_state/odometry` and `/x2_root_state/diagnostics` is NOT optional any
# more: it is in topics.txt and every capture records it whenever the estimator is running.
#
# The UWB position source `/aima/hal/sensor/uwb/pose` now runs at 50 Hz (measured 48.1-48.5 Hz on
# 2026-10-21), not 1 Hz.  topics.txt holds that rate and the list of sibling UWB topics this tooling
# cannot record; see the block at the top of that file before adding one.
#
# Why the environment dance: `ros2 bag record` cannot subscribe to a topic whose
# typesupport is unavailable, and the robot's login environment does not expose
# aimdk_msgs. The vendor prebuilt package supplies that typesupport, so this script
# prepends it instead of building the message package inside the shared SDK tree.
set -euo pipefail

SELF_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SELF="$SELF_DIR/$(basename "${BASH_SOURCE[0]}")"
TOPICS_FILE="${X2_CAPTURE_TOPICS:-$SELF_DIR/topics.txt}"
OPTIONAL_TOPICS_FILE="${X2_CAPTURE_OPTIONAL_TOPICS:-$SELF_DIR/topics_optional.txt}"
POLLER="$SELF_DIR/system_state_poller.py"
MARKER_TOPIC="/x2_capture/event"
CAPTURE_ROOT="${X2_CAPTURE_ROOT:-$HOME/x2_capture}"
DEFAULT_PREBUILT="/home/agi/aimdk/src/aimdk_msgs/prebuilt_aarch64"

info() { printf '\033[1;32m[capture]\033[0m %s\n' "$*"; }
warn() { printf '\033[1;33m[capture]\033[0m %s\n' "$*" >&2; }
die()  { printf '\033[1;31m[capture] error:\033[0m %s\n' "$*" >&2; exit 1; }

# Fast DDS logs every participant match/unmatch to stderr and buries our own output, so external
# commands send their stderr here instead. Set X2_CAPTURE_QUIET_LOG to keep it around.
QUIET_LOG="${X2_CAPTURE_QUIET_LOG:-/tmp/x2_capture_noise.log}"
quiet() { "$@" >/dev/null 2>>"$QUIET_LOG"; }

# Topics this tool publishes itself; they cannot exist before a capture starts.
SELF_TOPICS="/x2_capture/event /x2_capture/system_state"
is_self_topic() {
  case " $SELF_TOPICS " in *" $1 "*) return 0 ;; esac
  return 1
}

usage() {
  sed -n '3,22p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'
}

# --- environment -------------------------------------------------------------

source_ros() {
  # ROS's generated setup.bash is not nounset-safe, so relax it around the source.
  if [ "${ROS_DISTRO:-}" != "humble" ]; then
    [ -f /opt/ros/humble/setup.bash ] || die "ROS 2 Humble not found at /opt/ros/humble"
    set +u
    # shellcheck disable=SC1091
    source /opt/ros/humble/setup.bash
    set -u
  fi
}

setup_env() {
  source_ros
  PREBUILT="${X2_AIMDK_PREBUILT:-$DEFAULT_PREBUILT}"
  [ -d "$PREBUILT" ] || die "AimDK prebuilt package not found: $PREBUILT
  Set X2_AIMDK_PREBUILT to the prebuilt_aarch64 directory of the AimDK message package."
  export AMENT_PREFIX_PATH="$PREBUILT:${AMENT_PREFIX_PATH:-}"
  export LD_LIBRARY_PATH="$PREBUILT/lib:${LD_LIBRARY_PATH:-}"
  export PYTHONPATH="$PREBUILT/local/lib/python3.10/dist-packages:${PYTHONPATH:-}"
  command -v ros2 >/dev/null 2>&1 || die "ros2 not on PATH after sourcing ROS Humble"
}

# --- topic list --------------------------------------------------------------

# Print "<topic> <type> <rate>" for every non-comment line of a topics file.
topic_rows() {
  local file="$1"
  [ -f "$file" ] || return 0
  awk '!/^[[:space:]]*#/ && NF>0 {rate=($3=="" ? "-" : $3); print $1, $2, rate}' "$file"
}

all_topic_rows() {
  topic_rows "$TOPICS_FILE"
  if [ "${WITH_OPTIONAL:-no}" = "yes" ]; then
    topic_rows "$OPTIONAL_TOPICS_FILE"
  fi
}

# --- preflight ---------------------------------------------------------------

check_types() {
  local topic type _rate failures=0
  while read -r topic type _rate; do
    [ -n "$topic" ] || continue
    if ! type_is_usable "$type"; then
      warn "type not usable: $type  (topic $topic) — cannot be recorded or decoded"
      failures=$((failures + 1))
    fi
  done < <(all_topic_rows)
  return "$failures"
}

# A type is usable when the package's rosidl interface index lists it and its python class
# imports. `ros2 interface show` is deliberately not used: it fails for messages whose IDL
# references types this prebuilt snapshot does not carry (McCommonState is one), even though
# rosbag2 can record it and the analyzer can decode it.
type_is_usable() {
  local type="$1" pkg kind name prefix index
  pkg="${type%%/*}"
  kind="$(printf '%s' "$type" | cut -d/ -f2)"
  name="${type##*/}"
  prefix="$(ros2 pkg prefix "$pkg" 2>>"$QUIET_LOG" || true)"
  [ -n "$prefix" ] || return 1
  index="$prefix/share/ament_index/resource_index/rosidl_interfaces/$pkg"
  [ -f "$index" ] || return 1
  grep -qE "^${kind}/${name}\.(msg|srv)$" "$index" || return 1
  python3 - "$pkg" "$kind" "$name" <<'PY' 2>>"$QUIET_LOG"
import importlib
import sys

pkg, kind, name = sys.argv[1], sys.argv[2], sys.argv[3]
try:
    module = importlib.import_module(f"{pkg}.{kind}")
except Exception:
    sys.exit(1)
sys.exit(0 if hasattr(module, name) else 1)
PY
}

check_topics() {
  local topic type _rate live failures=0
  local -A live_topic=()
  while read -r live; do live_topic["$live"]=1; done < <(ros2 topic list 2>>"$QUIET_LOG")
  while read -r topic type _rate; do
    [ -n "$topic" ] || continue
    if is_self_topic "$topic"; then
      continue
    fi
    if [ -z "${live_topic[$topic]:-}" ]; then
      warn "topic not currently published: $topic"
      failures=$((failures + 1))
      continue
    fi
    live="$(ros2 topic type "$topic" 2>>"$QUIET_LOG" || true)"
    if [ -n "$live" ] && [ "$live" != "$type" ]; then
      warn "type mismatch for $topic: expected $type, firmware reports $live"
      failures=$((failures + 1))
    fi
  done < <(all_topic_rows)
  return "$failures"
}

cmd_check() {
  setup_env
  [ -f "$TOPICS_FILE" ] || die "topic list not found: $TOPICS_FILE"

  info "environment"
  echo "  ROS distro     : ${ROS_DISTRO:-unknown}"
  echo "  RMW            : ${RMW_IMPLEMENTATION:-<default>}"
  echo "  AimDK prebuilt : ${X2_AIMDK_PREBUILT:-$DEFAULT_PREBUILT}"
  echo "  capture root   : $CAPTURE_ROOT"
  echo "  topics file    : $TOPICS_FILE"
  echo "  optional topics: ${WITH_OPTIONAL:-no}"

  echo
  info "message types"
  local type_failures=0
  check_types || type_failures=$?
  [ "$type_failures" -eq 0 ] && echo "  all listed types are usable (index entry + python class)"

  echo
  info "topics"
  local topic_failures=0
  check_topics || topic_failures=$?
  [ "$topic_failures" -eq 0 ] && echo "  all external topics are present with the expected type"
  echo "  (our own topics are created when the capture starts: $SELF_TOPICS)"

  echo
  info "disk"
  df -h "$CAPTURE_ROOT" 2>/dev/null | tail -1 || df -h "$HOME" | tail -1
  echo "  roughly: uncompressed ~5-8 MiB/s (~1 GB per 3 minutes); --compress zstd shrinks it ~3-4x"

  echo
  info "current system mode"
  if [ -f "$POLLER" ]; then
    timeout 15 python3 "$POLLER" --once 2>>"$QUIET_LOG" || echo "  unavailable (not fatal: these services are known to be slow)"
  else
    warn "poller not found: $POLLER"
  fi

  echo
  info "running capture"
  if running_capture_dir >/dev/null; then
    echo "  in progress: $(running_capture_dir)"
  else
    echo "  none"
  fi

  if [ "$type_failures" -ne 0 ] || [ "$topic_failures" -ne 0 ]; then
    warn "preflight found $type_failures type and $topic_failures topic problems"
    [ "${ALLOW_PARTIAL:-no}" = "yes" ] || return 1
  else
    info "preflight clean"
  fi
  return 0
}

# --- capture lifecycle -------------------------------------------------------

running_capture_dir() {
  local d pid
  for d in "$CAPTURE_ROOT"/*/; do
    [ -f "${d}record.pid" ] || continue
    pid="$(cat "${d}record.pid" 2>/dev/null || true)"
    [ -n "$pid" ] || continue
    if kill -0 "$pid" 2>/dev/null; then
      printf '%s' "${d%/}"
      return 0
    fi
  done
  # Fallback: the registry below survives a capture directory that was moved or deleted, which
  # otherwise leaves a recorder publishing into a path nobody can name.
  d="$(registry_field dir || true)"
  pid="$(registry_field record_pid || true)"
  if [ -n "$d" ] && [ -n "$pid" ] && kill -0 "$pid" 2>/dev/null; then
    printf '%s' "$d"
    return 0
  fi
  return 1
}

# One-line-per-field registry for the current capture, kept outside the capture directory.
REGISTRY="$CAPTURE_ROOT/.running"

registry_write() {
  mkdir -p "$CAPTURE_ROOT" 2>/dev/null || true
  printf 'dir=%s\nrecord_pid=%s\npoller_pid=%s\nstarted_at_utc=%s\n' \
    "$1" "${2:-}" "${3:-}" "$(date -u +%Y-%m-%dT%H:%M:%SZ)" >"$REGISTRY" 2>/dev/null || true
}

registry_field() {
  [ -f "$REGISTRY" ] || return 1
  sed -n "s/^$1=//p" "$REGISTRY" | head -1
}

write_manifest() {
  export CAP_PHASE="$1"
  python3 - <<'PY'
import json
import os
import time

path = os.path.join(os.environ["CAP_DIR"], "manifest.json")
try:
    with open(path) as fh:
        manifest = json.load(fh)
except (FileNotFoundError, json.JSONDecodeError):
    manifest = {}
manifest.update(
    {
        "schema": "x2_capture/1",
        "phase": os.environ.get("CAP_PHASE", ""),
        "label": os.environ.get("CAP_LABEL", ""),
        "host": os.environ.get("CAP_HOST", ""),
        "arch": os.environ.get("CAP_ARCH", ""),
        "ros_distro": os.environ.get("CAP_ROS", ""),
        "rmw": os.environ.get("CAP_RMW", ""),
        "aimdk_prebuilt": os.environ.get("CAP_PREBUILT", ""),
        "firmware": os.environ.get("CAP_FIRMWARE", ""),
        "aimdk_version": os.environ.get("CAP_AIMDK_VERSION", ""),
        "marker_topic": os.environ.get("CAP_MARKER_TOPIC", ""),
        "compressed": os.environ.get("CAP_COMPRESSED", ""),
        "topics": [t for t in os.environ.get("CAP_TOPICS_CSV", "").split(";") if t],
        "started_at_utc": os.environ.get("CAP_STARTED_UTC", ""),
        "updated_at_utc": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
    }
)
with open(path, "w") as fh:
    json.dump(manifest, fh, indent=2, sort_keys=True)
PY
}

finalize_manifest() {
  python3 - <<'PY'
import hashlib
import json
import os
import subprocess
import time

cap = os.environ["CAP_DIR"]
path = os.path.join(cap, "manifest.json")
with open(path) as fh:
    manifest = json.load(fh)

bag_dir = os.path.join(cap, "bag")
files = {}
if os.path.isdir(bag_dir):
    for root, _dirs, names in os.walk(bag_dir):
        for name in sorted(names):
            full = os.path.join(root, name)
            digest = hashlib.sha256()
            with open(full, "rb") as fh:
                for chunk in iter(lambda: fh.read(1 << 20), b""):
                    digest.update(chunk)
            files[os.path.relpath(full, cap)] = {
                "sha256": digest.hexdigest(),
                "bytes": os.path.getsize(full),
            }
manifest["bag_files"] = files
manifest["bag_bytes"] = sum(v["bytes"] for v in files.values())
manifest["stopped_at_utc"] = time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime())
manifest["phase"] = "finalized"
with open(path, "w") as fh:
    json.dump(manifest, fh, indent=2, sort_keys=True)

if os.path.isdir(bag_dir):
    with open(os.path.join(cap, "bag_info.txt"), "w") as fh:
        subprocess.run(["ros2", "bag", "info", bag_dir], stdout=fh, stderr=subprocess.STDOUT)
print(f"  bag: {manifest['bag_bytes'] / 1e6:.1f} MB in {len(files)} file(s)")
PY
}

cmd_start() {
  setup_env

  if running_capture_dir >/dev/null; then
    die "a capture is already running: $(running_capture_dir) (stop it first)"
  fi

  local stamp out
  stamp="$(date -u +%Y%m%dT%H%M%SZ)"
  out="${OUT_DIR:-$CAPTURE_ROOT/${stamp}${LABEL:+_$LABEL}}"
  if [ -e "$out" ] && [ "${FORCE:-no}" != "yes" ]; then
    die "capture directory already exists: $out (use --force)"
  fi
  # Only logs/ is created here: rosbag2 refuses to write into an existing output folder.
  mkdir -p "$out/logs"
  export CAP_DIR="$out"

  CAP_LABEL="${LABEL:-}"
  CAP_STARTED_UTC="$(date -u +%Y-%m-%dT%H:%M:%SZ)"
  CAP_HOST="$(hostname)"
  CAP_ARCH="$(uname -m)"
  CAP_ROS="${ROS_DISTRO:-}"
  CAP_RMW="${RMW_IMPLEMENTATION:-}"
  CAP_PREBUILT="${X2_AIMDK_PREBUILT:-$DEFAULT_PREBUILT}"
  CAP_FIRMWARE="$(cat /agibot/software/firmware_version 2>/dev/null || echo '')"
  CAP_AIMDK_VERSION="$(cat "$HOME/aimdk/version" 2>/dev/null || echo '')"
  CAP_MARKER_TOPIC="$MARKER_TOPIC"
  CAP_COMPRESSED="$COMPRESS"
  CAP_TOPICS_CSV="$(all_topic_rows | awk '{print $1}' | paste -sd';' -)"
  export CAP_LABEL CAP_STARTED_UTC CAP_HOST CAP_ARCH CAP_ROS CAP_RMW CAP_PREBUILT
  export CAP_FIRMWARE CAP_AIMDK_VERSION CAP_MARKER_TOPIC CAP_COMPRESSED CAP_TOPICS_CSV
  write_manifest starting

  if [ "${POLLER_ENABLED:-yes}" = "yes" ] && [ -f "$POLLER" ]; then
    nohup python3 "$POLLER" >"$out/logs/poller.log" 2>&1 &
    POLLER_PID=$!
    echo "$POLLER_PID" >"$out/poller.pid"
    info "system-state poller started (log: $out/logs/poller.log)"
  fi

  # If anything below fails, do not leave a poller (or a half-started recorder) running on the
  # shared robot. START_OK is cleared only after the capture is actually up.
  START_OK="no"
  trap 'if [ "$START_OK" != "yes" ]; then
          [ -n "${POLLER_PID:-}" ] && kill -KILL "$POLLER_PID" 2>/dev/null || true
          [ -n "${RECORD_PID:-}" ] && kill -INT "${RECORD_PID}" 2>/dev/null || true
          rm -f "$REGISTRY" 2>/dev/null || true
        fi' EXIT

  # rosbag2 resolves a topic's type from the graph, so both of our own topics must be visible
  # before recording starts: the poller advertises them and then publishes the state timeline.
  # Each `ros2 topic list` is a daemon round trip that costs 1-3 s here, so this asks once and
  # retries at most twice rather than polling eight times (that loop alone cost ~7 s).
  local self_topic missing_self=1 attempt live_now
  for attempt in 1 2 3; do
    live_now="$(ros2 topic list 2>>"$QUIET_LOG")"
    missing_self=0
    for self_topic in $SELF_TOPICS; do
      printf '%s\n' "$live_now" | grep -qx "$self_topic" || missing_self=1
    done
    [ "$missing_self" -eq 0 ] && break
    [ "$attempt" -lt 3 ] && sleep 1
  done
  if [ "$missing_self" -eq 1 ]; then
    warn "self topic(s) not in the graph yet: $SELF_TOPICS"
    warn "  rosbag2 may refuse them; continuing so the capture is not lost"
  fi

  local -a topics=()
  while read -r topic _type _rate; do
    [ -n "$topic" ] && topics+=("$topic")
  done < <(all_topic_rows)
  [ "${#topics[@]}" -gt 0 ] || die "no topics to record"

  local -a cmd=(bag record --storage sqlite3 -o "$out/bag")
  if [ "${COMPRESS:-no}" = "yes" ]; then
    cmd+=(--compression-mode file --compression-format zstd)
  fi

  info "recording ${#topics[@]} topics -> $out/bag"
  printf '  %s\n' "${topics[@]}"
  ros2 "${cmd[@]}" "${topics[@]}" >"$out/logs/record.log" 2>&1 &
  RECORD_PID=$!
  echo "$RECORD_PID" >"$out/record.pid"

  # Catch an immediate recorder death without blocking the operator's shell. rosbag2 fails within
  # a second when it cannot start, so poll for 1.5 s instead of sleeping a fixed three seconds.
  local alive=0
  while [ "$alive" -lt 15 ]; do
    sleep 0.1
    if ! kill -0 "$RECORD_PID" 2>/dev/null; then
      warn "recording process exited immediately; log tail:"
      tail -20 "$out/logs/record.log" >&2 || true
      die "capture failed to start"
    fi
    alive=$((alive + 1))
  done

  # The start marker is the bag's first event, but the CLI waits for a matching subscription and
  # costs ~4 s here. Publish it in the background so `start` returns at once; a failure lands in
  # its own log instead of a warning the operator never sees because the shell is blocked.
  ( if ! timeout 8 ros2 topic pub --once "$MARKER_TOPIC" std_msgs/msg/String '{data: "capture:start"}' \
        >/dev/null 2>>"$QUIET_LOG"; then
      echo "start marker not delivered at $(date -u +%Y-%m-%dT%H:%M:%SZ)" \
        >>"$out/logs/start_marker.log" 2>/dev/null || true
    fi ) &

  START_OK="yes"
  registry_write "$out" "$RECORD_PID" "${POLLER_PID:-}"

  if [ -n "${DURATION:-}" ]; then
    info "auto-stop after ${DURATION}s"
    setsid bash -c "sleep $DURATION; '$SELF' stop --dir '$out' --quiet" >/dev/null 2>&1 &
  fi

  cat <<EOF

capture running: $out

  mark events (any shell):
    $SELF mark "native:damping"
    $SELF damping | standing | move-start | move-stop

  stop and finalize:
    $SELF stop --dir $out

  start marker: published in the background (log: $out/logs/start_marker.log)

EOF
}

cmd_stop() {
  local dir="${DIR:-}"
  if [ -z "$dir" ]; then
    dir="$(running_capture_dir || true)"
    [ -n "$dir" ] || die "no running capture found; pass --dir DIR"
  fi

  # The directory can be gone (moved, deleted, or on a cleaned tmpfs) while the recorder is still
  # running; stop it from the registry rather than leaving an orphan on the shared robot.
  if [ ! -d "$dir" ]; then
    warn "capture directory is missing: $dir — stopping the recorded pids from the registry"
    local orphan_record orphan_poller
    orphan_record="$(registry_field record_pid || true)"
    orphan_poller="$(registry_field poller_pid || true)"
    [ -n "$orphan_record" ] && kill -INT "$orphan_record" 2>/dev/null || true
    sleep 2
    [ -n "$orphan_record" ] && kill -KILL "$orphan_record" 2>/dev/null || true
    [ -n "$orphan_poller" ] && kill -KILL "$orphan_poller" 2>/dev/null || true
    rm -f "$REGISTRY"
    info "stopped orphaned capture processes"
    return 0
  fi

  setup_env
  export CAP_DIR="$dir"

  if [ -f "$dir/record.pid" ]; then
    local pid i
    pid="$(cat "$dir/record.pid")"
    if kill -0 "$pid" 2>/dev/null; then
      info "stopping recording (SIGINT so rosbag2 finalizes cleanly)"
      kill -INT "$pid" 2>/dev/null || true
      for i in $(seq 1 60); do
        kill -0 "$pid" 2>/dev/null || break
        sleep 0.5
      done
      if kill -0 "$pid" 2>/dev/null; then
        warn "recording did not stop within 30s; escalating (the bag may be truncated)"
        kill -TERM "$pid" 2>/dev/null || true
        sleep 2
        kill -KILL "$pid" 2>/dev/null || true
      fi
    else
      warn "recording process was not running"
    fi
  else
    warn "no record.pid in $dir"
  fi

  if [ -f "$dir/poller.pid" ]; then
    local ppid_
    ppid_="$(cat "$dir/poller.pid")"
    kill -INT "$ppid_" 2>/dev/null || true
    sleep 1
    kill -KILL "$ppid_" 2>/dev/null || true
  fi

  info "finalizing manifest and hashes"
  finalize_manifest
  rm -f "$REGISTRY"
  info "capture finalized: $dir"

  if [ "${QUIET:-no}" != "yes" ]; then
    echo
    echo "next: analyze the bag (see analysis/native_capture/README.md)"
    echo "  python3 $SELF_DIR/analyze_bag.py '$dir'"
    echo "  or copy the bag back and analyze it in the x2-humble container"
  fi
}

cmd_mark() {
  setup_env
  local text="${1:-}"
  [ -n "$text" ] || die "mark needs a label, e.g. mark \"native:damping\""
  text="${text//\"/\'}"
  if ! timeout 8 ros2 topic pub --once "$MARKER_TOPIC" std_msgs/msg/String "{data: \"$text\"}" \
      >/dev/null 2>>"$QUIET_LOG"; then
    warn "marker '$text' not delivered — is a capture running (the recorder is the subscriber)?"
    return 1
  fi
  info "marked: $text"
}

cmd_info() {
  local dir="${1:-}"
  if [ -z "$dir" ]; then
    dir="$(ls -dt "$CAPTURE_ROOT"/*/ 2>/dev/null | head -1 || true)"
    [ -n "$dir" ] || die "no captures under $CAPTURE_ROOT"
  fi
  [ -d "$dir" ] || die "not a directory: $dir"
  echo "=== $dir"
  [ -f "$dir/manifest.json" ] && cat "$dir/manifest.json"
  if [ -f "$dir/bag_info.txt" ]; then
    echo
    echo "=== bag_info.txt"
    cat "$dir/bag_info.txt"
  fi
}

cmd_list() {
  [ -d "$CAPTURE_ROOT" ] || { echo "no captures yet ($CAPTURE_ROOT)"; return 0; }
  local d size label phase
  for d in "$CAPTURE_ROOT"/*/; do
    [ -d "$d" ] || continue
    size="$(du -sh "$d" 2>/dev/null | cut -f1)"
    label="$(python3 -c "import json;print(json.load(open('$d/manifest.json')).get('label',''))" 2>/dev/null || echo '?')"
    phase="$(python3 -c "import json;print(json.load(open('$d/manifest.json')).get('phase',''))" 2>/dev/null || echo '?')"
    printf '%8s  %-11s %-20s %s\n' "$size" "$phase" "$label" "${d%/}"
  done
}

# --- argument handling -------------------------------------------------------

CMD="${1:-help}"
shift || true

# `mark` takes free text, so it bypasses option parsing.
if [ "$CMD" = "mark" ]; then
  cmd_mark "${1:-}"
  exit $?
fi

case "$CMD" in
  damping) cmd_mark "native:damping"; exit $? ;;
  standing) cmd_mark "native:standing"; exit $? ;;
  move-start) cmd_mark "native:move:start"; exit $? ;;
  move-stop) cmd_mark "native:move:stop"; exit $? ;;
esac

LABEL=""
OUT_DIR=""
DIR=""
DURATION=""
WITH_OPTIONAL="no"
COMPRESS="no"
POLLER_ENABLED="yes"
FORCE="no"
ALLOW_PARTIAL="no"
QUIET="no"

while [ $# -gt 0 ]; do
  case "$1" in
    --label) LABEL="${2:-}"; shift 2 ;;
    --out) OUT_DIR="${2:-}"; shift 2 ;;
    --dir) DIR="${2:-}"; shift 2 ;;
    --duration) DURATION="${2:-}"; shift 2 ;;
    --with-optional) WITH_OPTIONAL="yes"; shift ;;
    --compress) COMPRESS="yes"; shift ;;
    --no-poller) POLLER_ENABLED="no"; shift ;;
    --force) FORCE="yes"; shift ;;
    --allow-partial) ALLOW_PARTIAL="yes"; shift ;;
    --quiet) QUIET="yes"; shift ;;
    -h|--help) usage; exit 0 ;;
    *) die "unknown option: $1 (see --help)" ;;
  esac
done

case "$CMD" in
  check) cmd_check ;;
  start) cmd_start ;;
  stop) cmd_stop ;;
  info) cmd_info "$DIR" ;;
  list) cmd_list ;;
  help|-h|--help) usage ;;
  *) usage; die "unknown command: $CMD" ;;
esac
