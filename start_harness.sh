#!/usr/bin/env bash
# Launch the GUI simulator with the X2 suspended in its shoulder harness, plus the simulated
# sensors the measured-state mode needs.  Run on the host.
#
# Started here, always, unless X2_HARNESS_SENSORS=0:
#   * a fake UWB on /aima/hal/sensor/uwb/pose, built from the simulator's own ground truth plus
#     noise at the level measured on the real device (sim_fake_uwb.py);
#   * the root-state estimator, the same node the robot runs, reading that fake UWB and the HAL
#     IMUs and publishing /x2_root_state/odometry at 50 Hz.
#
# Both are inert unless the controller asks for them: a configuration that reads the simulator
# packet (sim.diffusion.snapshot) ignores /x2_root_state entirely, and a configuration with
# `sim.measured_state: estimator` reads it instead of the packet.  So the choice stays in the
# controller's configuration, and this script never needs to know which one you will run.
#
# Usage:
#   ./start_harness.sh                 # simulator + simulated sensors
#   ./start_harness.sh --tennis        # tennis rehearsal: band + racket + ball, held, plus the
#                                      # ball publisher; add --no-sensors for a minimal run
#   ./start_harness.sh --tennis --ball-gap-mm 20
#                                      # same, with the ball starting 20 mm above the string bed
#                                      # instead of the model's baked gap
#   ./start_harness.sh --no-sensors    # simulator only, nothing else starts
#   X2_HARNESS_ROBOT=x2_suspended ./start_harness.sh
#
# The tennis ball gap.  `--ball-gap-mm N` (or X2_BALL_GAP_MM=N) is the distance from the ball's
# lowest point to the top of the string bed, measured along the bed normal at the pose the harness
# settles into.  The bed is tilted about 16 deg there, so 1 mm of gap is 0.96 mm of vertical travel.
# A positive number drops the ball onto the plate; 0 rests it on the plate; a negative number starts
# it inside the plate.  The default is whatever `sim_model/build_overlay.py` baked (currently 0, the
# ball resting on the bed), and the flag re-bakes a private copy under
# `sim_model/x2tennis_launch/`, so the committed model is never edited by a launch.
#
# Environment:
#   X2_CONTAINER            container name (default x2-humble)
#   X2_HARNESS_ROBOT        robot variant (default x2_suspended_chest_imu, which publishes a real
#                           chest IMU; x2_suspended lacks it and the estimator's lever-attitude
#                           input would be the broken vendor fallback)
#   X2_HARNESS_SENSORS      =0 skips the fake UWB and the estimator
#   X2_HARNESS_FRAME_YAW    fake UWB frame offset in degrees (default 30; the estimator must
#                           discover it, so do not set it to zero)
#   X2_HARNESS_SIGMA_POS    estimator position noise (default 0.05, the pair deployed on the robot)
#   X2_HARNESS_SIGMA_ACC    estimator acceleration noise (default 0.2, likewise)
#
# The sensors keep running after this script exits.  Stop them with:
#   kill $(cat log/sim_fake_uwb.pid) $(cat log/sim_estimator.pid)
# and the simulator with ./sim.sh stop.
set -euo pipefail

HERE="$(cd "$(dirname "$0")" && pwd)"
CONTAINER="${X2_CONTAINER:-x2-humble}"
REPO_IN_CONTAINER="${X2_REPO_IN_CONTAINER:-/work/x2_docker}"
SHIM="$HERE/shim/libbandhook.so"
STATE=/tmp/x2_hook_state
LOGDIR="$HERE/log"
CLOG="$REPO_IN_CONTAINER/log"

SENSORS=1
TENNIS=0
TENNIS_MODEL=0
BALL_GAP_MM="${X2_BALL_GAP_MM:-}"
FRAME_YAW="${X2_HARNESS_FRAME_YAW:-30}"
SIGMA_POS="${X2_HARNESS_SIGMA_POS:-0.05}"
SIGMA_ACC="${X2_HARNESS_SIGMA_ACC:-0.2}"
[ "${X2_HARNESS_SENSORS:-1}" = "1" ] || SENSORS=0

while [ $# -gt 0 ]; do
  case "$1" in
    --no-sensors) SENSORS=0 ;;
    --tennis) TENNIS=1; TENNIS_MODEL=1 ;;
    --no-tennis) TENNIS=0 ;;
    --ball-gap-mm) [ $# -ge 2 ] || { echo "usage: --ball-gap-mm needs a number, e.g. --ball-gap-mm 20" >&2; exit 2; }; BALL_GAP_MM="$2"; shift ;;
    --ball-gap-mm=*) BALL_GAP_MM="${1#*=}" ;;
    -h|--help) sed -n '2,42p' "$0"; exit 0 ;;
    *) echo "usage: $0 [--tennis] [--no-sensors] [--no-tennis] [--ball-gap-mm MM]" >&2; exit 2 ;;
  esac
  shift
done
if [ -n "$BALL_GAP_MM" ]; then
  case "$BALL_GAP_MM" in
    ''|*[!0-9.+-]*) echo "error: --ball-gap-mm '$BALL_GAP_MM' is not a number" >&2; exit 2 ;;
  esac
fi
[ "$SENSORS" = 1 ] || echo "sensors disabled (--no-sensors): neither the fake UWB nor the estimator will start"

# The tennis rehearsal model: the vendor suspended harness with the racket, the string bed and the
# ball added, as an overlay outside the vendor tree.  --tennis selects it; an explicit
# X2_HARNESS_ROBOT always wins, so a pinned model directory is never silently overridden.
ROBOT="${X2_HARNESS_ROBOT:-x2_suspended_chest_imu}"
if [ "$TENNIS_MODEL" = 1 ] && [ -z "${X2_HARNESS_ROBOT:-}" ]; then
  ROBOT="/work/x2_docker/sim_model/x2tennis_suspended/robot/x2tennis_suspended"
  echo "tennis rehearsal: model is the suspended harness with the racket and ball"
fi

# A launch-time ball height: re-bake a private copy of the overlay and point the simulator at it.
# The committed model keeps its own gap, so two launches with different values do not fight over a
# tracked file.  Needs the tennis model; any other robot directory has no ball to move.
if [ -n "$BALL_GAP_MM" ]; then
  if [ "$TENNIS_MODEL" != 1 ] && [ "${ROBOT##*/}" != "x2tennis_suspended" ]; then
    echo "error: --ball-gap-mm needs the tennis model (add --tennis)" >&2
    exit 2
  fi
  BALL_GAP_HELPER="$HERE/sim_model/ball_gap_launch.py"
  [ -f "$BALL_GAP_HELPER" ] || { echo "error: missing $BALL_GAP_HELPER" >&2; exit 1; }
  python3 "$BALL_GAP_HELPER" --gap-mm "$BALL_GAP_MM"
  ROBOT="$(python3 "$BALL_GAP_HELPER" --gap-mm "$BALL_GAP_MM" --print-path-only)"
  echo "ball height: this launch uses $ROBOT"
fi

[ -f "$SHIM" ] || {
  echo "error: missing $SHIM; build it first with ./shim/build.sh" >&2
  exit 1
}

"$HERE/sim.sh" stop
"$HERE/sim.sh" start --gui --robot "$ROBOT"

for _ in $(seq 1 50); do
  if docker exec "$CONTAINER" bash -lc \
    "test -f '$STATE' && [ \$(( \$(date +%s) - \$(stat -c %Y '$STATE') )) -lt 2 ] && grep -q 'mode=hold ready=1' '$STATE'" \
    2>/dev/null; then
    ready=1
    break
  fi
  sleep 0.1
done
[ "${ready:-0}" = 1 ] || {
  echo "error: simulator started, but the harness shim did not report a ready hold state" >&2
  exit 1
}

if [ "$SENSORS" = 1 ]; then
  mkdir -p "$LOGDIR"
  ROSENV='source /opt/ros/humble/setup.bash; source $HOME/ws/install/setup.bash; export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp'

  # A live sensor from an earlier harness or a trial driver is reused, never duplicated: two
  # publishers on the same topic would offer the estimator two different streams.
  sensor_running() {
    docker exec "$CONTAINER" bash -lc \
      "p=\$(cat $CLOG/$1 2>/dev/null); [ -n \"\$p\" ] && kill -0 \$p 2>/dev/null" >/dev/null 2>&1
  }

  if sensor_running sim_fake_uwb.pid; then
    echo "fake UWB: already running, reusing it"
  else
    docker exec -d "$CONTAINER" bash -lc "$ROSENV; python3 \
      $REPO_IN_CONTAINER/analysis/root_state_estimator/sim_fake_uwb.py \
      --frame-yaw-deg $FRAME_YAW --log-csv $CLOG/sim_fake_uwb.csv \
      > $CLOG/sim_fake_uwb.log 2>&1 & echo \$! > $CLOG/sim_fake_uwb.pid; wait"
    echo "fake UWB: started, 1 Hz on /aima/hal/sensor/uwb/pose, frame yaw ${FRAME_YAW} deg,"
    echo "          noise from the measured level (0.021, 0.053) m; log $LOGDIR/sim_fake_uwb.log"
  fi

  if sensor_running sim_estimator.pid; then
    echo "estimator: already running, reusing it"
  else
    # The node will not publish before it has seen a consumer, and the consumer is the controller
    # you start next, so the grace is effectively unlimited.  A subscriber appears and it starts.
    docker exec -d "$CONTAINER" bash -lc "$ROSENV; python3 \
      $REPO_IN_CONTAINER/analysis/root_state_estimator/root_state_kf_node.py \
      --no-subscriber-grace 86400 --sigma-pos $SIGMA_POS --sigma-acc $SIGMA_ACC \
      > $CLOG/sim_estimator.log 2>&1 & echo \$! > $CLOG/sim_estimator.pid; wait"
    echo "estimator: started, sigma-pos $SIGMA_POS sigma-acc $SIGMA_ACC (the pair deployed on the"
    echo "           robot); it publishes once a subscriber exists; log $LOGDIR/sim_estimator.log"
  fi

  echo
  echo "check them:  docker exec $CONTAINER tail -2 $CLOG/sim_fake_uwb.log"
  echo "             docker exec $CONTAINER tail -c 300 $CLOG/sim_estimator.log"
  echo "stop them:   kill \$(cat $LOGDIR/sim_fake_uwb.pid) \$(cat $LOGDIR/sim_estimator.pid)"
  echo "a configuration that reads the simulator packet ignores both."
fi

# The tennis ball publisher.  It is not a sensor: the tennis controller refuses a+t until this
# topic carries an estimate, so it starts with the harness and the four-step rehearsal needs no
# separate command.  The ball stays at its spawn until the shim reports release, so it drops at
# the same instant the band lets go.  --no-tennis leaves it out.
if [ "$TENNIS" = 1 ]; then
  case "$ROBOT" in
    /*) DEFAULT_TENNIS_SCENE="${ROBOT}/model_info/scene.xml" ;;
    *)  DEFAULT_TENNIS_SCENE="/work/x2_docker/sim_model/x2tennis_suspended/robot/x2tennis_suspended/model_info/scene.xml" ;;
  esac
  TENNIS_SCENE="${X2_HARNESS_TENNIS_SCENE:-$DEFAULT_TENNIS_SCENE}"
  # The publisher reads the simulator's own ball packet (shim/bandhook.c, X2_BALL_SNAPSHOT, written
  # at every mj_step by sim.sh) and runs no physics.  One robot, one racket, one ball: the ball the
  # policy sees is the ball in the scene, so a latch can no longer be open in one copy and closed in
  # the other.
  # The packet path the shipped config names.  Only a pre-flight hint: the node reads whatever
  # `ball_state` says in the file, and prints the path it actually opened.
  BALL_STATE_BIN="/tmp/x2_ball_state.bin"
  if ! docker exec "$CONTAINER" bash -lc "test -s $BALL_STATE_BIN" 2>/dev/null; then
    echo "tennis ball publisher: WARNING no ball packet at $BALL_STATE_BIN - the simulator is not"
    echo "                       publishing; the publisher will wait for it (shim + sim.sh)"
  fi
  # Nothing is reused.  A parameter change is a CONFIG change, and a launcher that adopts whatever
  # node happens to be running turns a config edit into a no-op: a node from four hours earlier
  # once kept publishing the measured ball after a different source was requested, and nothing in
  # the output said so.  So every --tennis launch stops the old publisher first, then starts one
  # that reads the whole measurement model from BALL_PUBLISHER_CONFIG.
  #
  # The stop is exact: a pid is stopped only when its own /proc/<pid>/cmdline names this script.
  # A pidfile can outlive its node and the kernel reuses pids, so a bare pidfile sometimes points
  # at a stranger; a pattern match sometimes matches this very launcher.  Neither is used.
  stopped=$(docker exec -e CLOG="$CLOG" "$CONTAINER" bash -lc '
    node=/work/x2_docker/tools/tennis_shadow/tennis_shadow_node.py
    pids=""
    for proc in /proc/[0-9]*; do
      [ -r "$proc/cmdline" ] || continue
      # argv[0] must be a python interpreter and some later argument must be the node script.
      # Matching the cmdline as TEXT would also match this scanner: its own shell script and its
      # grep carry the path, so a "stop the old publisher" step would stop itself.
      first=""
      hit=0
      while IFS= read -r -d "" arg; do
        if [ -z "$first" ]; then
          first=$arg
          case "$first" in
            *python*) ;;
            *) break ;;
          esac
        elif [ "$arg" = "$node" ]; then
          hit=1
          break
        fi
      done < "$proc/cmdline" 2>/dev/null
      [ "$hit" = 1 ] || continue
      pids="$pids ${proc#/proc/}"
    done
    for pid in $pids; do kill "$pid" 2>/dev/null; done
    [ -z "$pids" ] || sleep 1
    for pid in $pids; do kill -9 "$pid" 2>/dev/null; done
    rm -f "$CLOG/tennis_shadow.pid"
    [ -z "$pids" ] || printf "stopped pid%s\n" "$pids"
  ' 2>/dev/null || true)
  if [ -n "$stopped" ]; then
    echo "tennis ball publisher: $stopped"
  else
    echo "tennis ball publisher: no earlier publisher was running"
  fi

  # Every parameter of the measurement model comes from this one file.  The launcher used to build
  # the argument list itself, which made the model a shell string: half of it in env vars with
  # defaults and half of it in the node, so what a run actually measured was written down nowhere.
  BALL_PUBLISHER_CONFIG="${BALL_PUBLISHER_CONFIG:-$REPO_IN_CONTAINER/tools/tennis_shadow/publisher.json}"
  if ! docker exec "$CONTAINER" bash -lc "test -s $BALL_PUBLISHER_CONFIG" 2>/dev/null; then
    echo "  ERROR: the ball publisher config is missing or empty: $BALL_PUBLISHER_CONFIG" >&2
    echo "  every publisher parameter is read from that file; see tools/tennis_shadow/README.md" >&2
    exit 1
  fi
  # These were the pre-file knobs.  An override that is silently ignored is worse than a refusal:
  # an operator who types `BALL_FIXED=world ./start_harness.sh --tennis` would get a measured ball,
  # because the node reads the file and nothing else.
  if [ -n "${BALL_FIXED:-}${BALL_MOTION_NOISE_GAIN:-}${BALL_MOTION_DEPTH_GAIN:-}${BALL_FIXED_JSON:-}" ]; then
    echo "  WARNING: BALL_FIXED / BALL_MOTION_NOISE_GAIN / BALL_MOTION_DEPTH_GAIN / BALL_FIXED_JSON" >&2
    echo "           are no longer read.  Set the matching keys in $BALL_PUBLISHER_CONFIG:" >&2
    echo "           fixed_ball, motion_noise_gain, motion_depth_noise_gain, fixed_geometry." >&2
  fi
  docker exec -d "$CONTAINER" bash -lc \
    "source /opt/ros/humble/setup.bash; source \$HOME/ws/install/setup.bash; \
     export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp; \
     python3 $REPO_IN_CONTAINER/tools/tennis_shadow/tennis_shadow_node.py \
       --config $BALL_PUBLISHER_CONFIG \
       > $CLOG/tennis_shadow.log 2>&1 & echo \$! > $CLOG/tennis_shadow.pid; wait"
  echo "tennis ball publisher: started with --config $BALL_PUBLISHER_CONFIG"
  echo "                       log $LOGDIR/tennis_shadow.log"
  echo "                       check: docker exec $CONTAINER tail -3 $CLOG/tennis_shadow.log"

  # Verify that it actually publishes.  A node that dies on import is indistinguishable from one
  # that was never started until a+t refuses three steps later, so fail loudly and here.  The
  # pattern needs a NONZERO publish count: the node writes "0 publishes in 5.0 s (0.0 Hz)" when it
  # reads a packet but the simulator is not stepping, and "tennis ball: waiting for the simulator"
  # when there is no packet at all.  Neither is a publisher, and both are what a stale shim file
  # leaves behind - the old pattern, bare "tennis ball:", passed on either one.
  published=0
  for _ in $(seq 1 12); do
    sleep 1
    if docker exec "$CONTAINER" bash -lc \
        "grep -qaE 'tennis ball: [1-9][0-9]* publishes' $CLOG/tennis_shadow.log 2>/dev/null"; then
      published=1
      break
    fi
    node_pid=$(docker exec "$CONTAINER" bash -lc "cat $CLOG/tennis_shadow.pid 2>/dev/null" 2>/dev/null | tr -d '\r' || true)
    if [ -n "$node_pid" ] && ! docker exec "$CONTAINER" bash -lc \
        "grep -qa tennis_shadow_node /proc/$node_pid/cmdline 2>/dev/null"; then
      break
    fi
  done
  if [ "$published" = 1 ]; then
    echo "                       verified: it is publishing"
    # The node prints the model it actually runs, so the log - not this script - is the record.
    docker exec -e CLOG="$CLOG" "$CONTAINER" bash -lc \
      "grep -am1 'publish /' \$CLOG/tennis_shadow.log | sed 's/^.*publish /                       publish /'" \
      2>/dev/null | tr -d '\r' || true
  else
    echo "  ERROR: the tennis ball publisher is not publishing.  a+t will refuse." >&2
    echo "  last log lines ($LOGDIR/tennis_shadow.log):" >&2
    docker exec "$CONTAINER" bash -lc "tail -12 $CLOG/tennis_shadow.log 2>/dev/null" >&2 || true
  fi
fi
