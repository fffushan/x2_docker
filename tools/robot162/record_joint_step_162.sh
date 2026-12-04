#!/bin/bash
# Record every HAL joint command and state topic for a step test on `.162`.
#
#   ./record_joint_step_162.sh              -> ~/xyfff/records/jointstep_<stamp>/
#   ./record_joint_step_162.sh OUTDIR
#
# Why this exists: `ros2 bag record` must run in a shell that has sourced the
# release's bin/env.sh.  Without it `aimdk_msgs` typesupport does not resolve and
# the joint topics are recorded as nothing, with no error.  This wrapper refuses
# to start unless the type is findable.
#
# It records commands AND states.  The command stream carries the publish stamp of
# each target change, so a delay can be measured against the state stream with no
# cross-process clock assumption.  No images, no mocap: a few MB per minute.
#
# Stop with a single Ctrl+C.  That finalises the MCAP and writes metadata.yaml.
set -u -o pipefail

REL="${REL:-$HOME/xyfff/x2_policy_deploy/releases/x2-policy-x2-policy-20261123-robot162-spaced}"
OUT="${1:-$HOME/xyfff/records/jointstep_$(date +%Y%m%dT%H%M%S)}"

source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
# shellcheck disable=SC1090
source "$REL/bin/env.sh"

if ! ros2 pkg prefix aimdk_msgs >/dev/null 2>&1; then
  echo "ERROR: aimdk_msgs typesupport does not resolve; source $REL/bin/env.sh first." >&2
  exit 1
fi

mkdir -p "$OUT" || exit 1
TOPICS=(
  /aima/hal/joint/leg/state    /aima/hal/joint/leg/command
  /aima/hal/joint/waist/state  /aima/hal/joint/waist/command
  /aima/hal/joint/arm/state    /aima/hal/joint/arm/command
  /aima/hal/joint/head/state   /aima/hal/joint/head/command
)

echo "recording ${#TOPICS[@]} topics into $OUT/bag"
echo "release: $REL"
ros2 bag record -s mcap -o "$OUT/bag" "${TOPICS[@]}" 2>&1 | tee "$OUT/bag.log"

if [ -f "$OUT/bag/metadata.yaml" ]; then
  echo "bag finalised: $OUT/bag"
else
  echo "WARNING: no metadata.yaml; the bag was not closed cleanly" >&2
fi
