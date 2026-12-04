#!/usr/bin/env bash
# record_run_162.sh - one bag with everything a tennis run needs, plus the run's own notes.
#
# The reason this wrapper exists: the joint topics carry aimdk_msgs/JointStateArray, whose type
# support on this robot is a prebuilt library that bin/env.sh puts on the search path.  ros2 bag
# record started from a plain "source /opt/ros/humble/setup.bash" shell cannot resolve that type
# and silently records nothing for /aima/hal/joint/*/state.  So the env must be sourced first,
# in this shell, before rosbag2 starts.
#
# What is NOT in the bag, because it is not published on any topic: the controller's own
# per-tick record (actions, emitted targets, applied ctrl, ball history slots, gains, ball age).
# That is written by the controller into bin/logs/hardware_runs/.  A complete run record is
# this directory plus that one.
#
# Usage:
#   ./record_run_162.sh                       # everything, new directory under ~/xyfff/records/
#   ./record_run_162.sh /path/to/out          # explicit directory
#   ./record_run_162.sh --no-images ...       # skip the two stereo camera streams (about 1.7 MB/s)
#   ./record_run_162.sh --with-disparity ...  # add /ken/ess/disparity (about 24 MB/s, usually not)
#
#   ./record_run_162.sh --list                # print the topic catalogue with group names, exit
#   ./record_run_162.sh --only joint,joint_cmd,ball
#                                             # record only these groups (selects from the FULL
#                                             # catalogue, so it overrides --no-images and
#                                             # --with-disparity)
#   ./record_run_162.sh --topics /a/state,/b  # record exactly these topics, nothing else
#   ./record_run_162.sh --exclude camera,disparity,/optitrack/metadata
#                                             # drop groups or topics from whatever was selected
#   ./record_run_162.sh --only joint,joint_cmd --dry-run
#                                             # print the final topic list, record nothing
#
# Groups: joint joint_cmd hand imu mocap ball camera camera_info disparity
# Default set: every group above except disparity and hand (add them with --only/--topics).
# Stop with Ctrl+C; the bag is finalised and RUN.md is written.

set -uo pipefail

# Release: honour $X2_RELEASE, else the newest bundle under releases/ that actually has bin/env.sh.
# Do not hardcode a build hash: every rebuild gets a new name and the old one is renamed away.
REL="${X2_RELEASE:-}"
if [ -z "$REL" ]; then
  for cand in $(ls -1dt "$HOME"/xyfff/x2_policy_deploy/releases/*/ 2>/dev/null); do
    if [ -f "${cand}bin/env.sh" ]; then REL="${cand%/}"; break; fi
  done
fi
CONTROLLER_LOGS="${REL:-$HOME/xyfff/x2_policy_deploy}/bin/logs/hardware_runs"

IMAGES=1
DISPARITY=0
OUT=""
ONLY_CSV=""
TOPICS_CSV=""
EXCLUDE_CSV=""
DRY=0
LIST=0
while [ $# -gt 0 ]; do
  case "$1" in
    --no-images)        IMAGES=0 ;;
    --with-disparity)   DISPARITY=1 ;;
    --only)             ONLY_CSV="${2:-}" ;;
    --only=*)           ONLY_CSV="${1#--only=}" ;;
    --topics)           TOPICS_CSV="${2:-}" ;;
    --topics=*)         TOPICS_CSV="${1#--topics=}" ;;
    --exclude)          EXCLUDE_CSV="${2:-}" ;;
    --exclude=*)        EXCLUDE_CSV="${1#--exclude=}" ;;
    --list)             LIST=1 ;;
    --dry-run)          DRY=1 ;;
    -*)                 echo "unknown option: $1" >&2; exit 2 ;;
    *)                  OUT="$1" ;;
  esac
  case "$1" in
    --only|--topics|--exclude)
      case "${2:-}" in
        ""|-*) echo "$1 needs a value, for example: $1 joint,ball" >&2; exit 2 ;;
      esac
      shift ;;
  esac
  shift
done

# name|group.  Keep this list the single source of truth for both recording and --list.
CATALOGUE=(
  "/aima/hal/joint/leg/state|joint"
  "/aima/hal/joint/arm/state|joint"
  "/aima/hal/joint/waist/state|joint"
  "/aima/hal/joint/head/state|joint"
  "/aima/hal/joint/leg/command|joint_cmd"
  "/aima/hal/joint/arm/command|joint_cmd"
  "/aima/hal/joint/waist/command|joint_cmd"
  "/aima/hal/joint/head/command|joint_cmd"
  "/aima/hal/joint/hand/state|hand"
  "/aima/hal/joint/hand/command|hand"
  "/aima/hal/imu/torso/state|imu"
  "/aima/hal/imu/chest/state|imu"
  "/aima/hal/sensor/stereo_head_front/imu|imu"
  "/aima/hal/sensor/rgbd_head_front/imu|imu"
  "/optitrack/frames|mocap"
  "/optitrack/metadata|mocap"
  "/optitrack/status|mocap"
  "/x2/tennis/ball_camera|ball"
  "/x2/tennis/ball_diagnostics|ball"
  "/aima/hal/sensor/stereo_head_front_left/rgb_image/compressed|camera"
  "/aima/hal/sensor/stereo_head_front_right/rgb_image/compressed|camera"
  "/aima/hal/sensor/stereo_head_front_left/camera_info|camera_info"
  "/aima/hal/sensor/stereo_head_front_right/camera_info|camera_info"
  "/ken/ess/disparity|disparity"
)
ALL_GROUPS="$(printf '%s\n' "${CATALOGUE[@]}" | cut -d'|' -f2 | sort -u | tr '\n' ' ')"
ALL_GROUPS="${ALL_GROUPS% }"

if [ "$LIST" = 1 ]; then
  printf '%-62s %s\n' "topic" "group"
  for entry in "${CATALOGUE[@]}"; do
    printf '%-62s %s\n' "${entry%|*}" "${entry#*|}"
  done
  echo
  echo "groups: $ALL_GROUPS"
  echo "default (no flags): all groups except disparity and hand"
  exit 0
fi

# Split a comma or space separated list into the caller's array name.
split_list() {
  local csv="$1" out="$2"
  local -a parts=()
  read -r -a parts <<< "${csv//,/ }"
  eval "$out=()"
  local p
  for p in "${parts[@]}"; do
    [ -n "$p" ] && eval "$out+=(\"\$p\")"
  done
}

# 1) explicit --topics wins outright.
TOPICS=()
if [ -n "$TOPICS_CSV" ]; then
  split_list "$TOPICS_CSV" TOPICS
  if [ "${#TOPICS[@]}" -eq 0 ]; then echo "--topics resolved to nothing" >&2; exit 2; fi
else
  # 2) base set: the whole catalogue when --only is used, else the flag-driven default.
  ONLY=()
  if [ -n "$ONLY_CSV" ]; then split_list "$ONLY_CSV" ONLY; fi
  for entry in "${CATALOGUE[@]}"; do
    name="${entry%|*}"; group="${entry#*|}"
    if [ "${#ONLY[@]}" -gt 0 ]; then
      keep=0
      for g in "${ONLY[@]}"; do [ "$g" = "$group" ] && keep=1; done
      [ "$keep" = 1 ] || continue
    else
      case "$group" in
        camera)     [ "$IMAGES" = 1 ] || continue ;;
        camera_info) [ "$IMAGES" = 1 ] || continue ;;
        disparity)  [ "$DISPARITY" = 1 ] || continue ;;
        hand)       continue ;;  # only when asked for: --only hand
      esac
    fi
    TOPICS+=("$name")
  done
  if [ "${#ONLY[@]}" -gt 0 ] && [ "${#TOPICS[@]}" -eq 0 ]; then
    echo "--only matched no group; known groups: $ALL_GROUPS" >&2
    exit 2
  fi
fi

# 3) --exclude: a group name drops its topics, anything else is a topic glob.
if [ -n "$EXCLUDE_CSV" ]; then
  split_list "$EXCLUDE_CSV" EXCL
  KEPT=()
  for name in "${TOPICS[@]}"; do
    group=""
    for entry in "${CATALOGUE[@]}"; do
      [ "${entry%|*}" = "$name" ] && group="${entry#*|}"
    done
    drop=0
    for x in "${EXCL[@]}"; do
      if [ -n "$group" ] && [ "$x" = "$group" ]; then drop=1; break; fi
      # shellcheck disable=SC2254
      case "$name" in $x) drop=1; break ;; esac
    done
    [ "$drop" = 1 ] || KEPT+=("$name")
  done
  TOPICS=("${KEPT[@]}")
fi

if [ "${#TOPICS[@]}" -eq 0 ]; then echo "no topics left to record" >&2; exit 2; fi

# Warn about names that are not in the catalogue: recorded anyway, but probably a typo.
for name in "${TOPICS[@]}"; do
  known=0
  for entry in "${CATALOGUE[@]}"; do [ "${entry%|*}" = "$name" ] && known=1; done
  [ "$known" = 1 ] || echo "note: $name is not in the catalogue; recording it anyway" >&2
done

OUT="${OUT:-$HOME/xyfff/records/$(date +%Y%m%dT%H%M%S)}"

if [ "$DRY" = 1 ]; then
  echo "dry run: would record ${#TOPICS[@]} topics into $OUT/bag"
  printf '  %s\n' "${TOPICS[@]}"
  exit 0
fi

mkdir -p "$OUT" || exit 1

# env.sh brings ROS, the vendor aimdk_msgs typesupport, and leaves RMW at the bundle default
# (Fast DDS).  Do not override the RMW here: the controller reads the same environment.
# shellcheck disable=SC1090
source "$REL/bin/env.sh" >/dev/null 2>&1 || { echo "cannot source $REL/bin/env.sh" >&2; exit 1; }

if ! ros2 pkg prefix aimdk_msgs >/dev/null 2>&1; then
  echo "aimdk_msgs does not resolve: the joint topics would be dropped from the bag." >&2
  echo "Check that $REL/bin/env.sh is the right one for this robot." >&2
  exit 3
fi

if [ -z "${REL:-}" ] || [ ! -f "$REL/bin/env.sh" ]; then
  echo "no release with bin/env.sh under $HOME/xyfff/x2_policy_deploy/releases/" >&2
  echo "set X2_RELEASE=/path/to/release and run again." >&2
  exit 1
fi
POLICY_SHA="$(sha256sum "$REL/config/rl_model/x2_velocity_tennis.onnx" 2>/dev/null | cut -d' ' -f1)"
POLICY_SHA="${POLICY_SHA:-unknown}"

echo "release:  $REL"
echo "out:      $OUT"
echo "rmw:      ${RMW_IMPLEMENTATION:-unset (Fast DDS)}"
echo "policy:   $POLICY_SHA"
echo "topics:   ${#TOPICS[@]}"
[ -n "$ONLY_CSV" ]    && echo "only:     $ONLY_CSV"
[ -n "$EXCLUDE_CSV" ] && echo "exclude:  $EXCLUDE_CSV"
echo "started:  $(date -Is)  (Ctrl+C to stop)"

RUNNING_CTRL="$(pgrep -af 'x2_rl_deploy_controller *--config' 2>/dev/null | head -1)"
STARTED="$(date -Is)"
# Ctrl+C goes to the foreground group, so rosbag2 finalises its own bag; the script then only
# writes the notes.  No trap is installed on purpose: an INT trap here would race rosbag2's own.
ros2 bag record -s mcap -o "$OUT/bag" "${TOPICS[@]}" 2>&1 | tee "$OUT/bag.log"
STOPPED="$(date -Is)"

{
  echo "# Run record"
  echo
  echo "| item | value |"
  echo "| --- | --- |"
  echo "| host | $(hostname) |"
  echo "| started (local) | $STARTED |"
  echo "| stopped (local) | $STOPPED |"
  echo "| release | \`$REL\` |"
  echo "| active tennis ONNX sha256 | \`$POLICY_SHA\` |"
  echo "| RMW | ${RMW_IMPLEMENTATION:-unset (Fast DDS)} |"
  echo "| selection | only=\`${ONLY_CSV:-none}\` exclude=\`${EXCLUDE_CSV:-none}\` topics=\`${TOPICS_CSV:-none}\` |"
  echo "| bag | \`$OUT/bag\` |"
  echo "| controller process at start | \`${RUNNING_CTRL:-none}\` |"
  echo
  echo "## Topics requested"
  echo '```'
  printf '%s\n' "${TOPICS[@]}"
  echo '```'
  echo
  echo "## Bag contents"
  echo '```'
  ros2 bag info "$OUT/bag" 2>/dev/null | sed -n '1,40p'
  echo '```'
  echo
  echo "## Controller record"
  echo
  newest="$(ls -1dt "$CONTROLLER_LOGS"/* 2>/dev/null | head -1)"
  echo "Newest entry under \`$CONTROLLER_LOGS\` at stop time: \`${newest:-none}\`."
  echo "The per-tick record (actions, targets, applied ctrl, ball history, gains) lives there,"
  echo "not in the bag: the controller does not publish it."
} > "$OUT/RUN.md"

echo
echo "bag finalised; notes at $OUT/RUN.md"
ros2 bag info "$OUT/bag" 2>/dev/null | sed -n '1,12p'
