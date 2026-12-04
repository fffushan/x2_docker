#!/usr/bin/env bash
#
# trial.sh — run one headless policy trial and report what the robot actually did.
#
# Why: comparing simulator changes by eye is hopeless, and comparing them by "when did it fall"
# alone is nearly as bad - the fall time moves by several seconds between identical runs. So one
# trial records three things and keeps the raw evidence in a directory:
#
#   * fall time      : first sample after the release with pelvis z < 0.35 m, and how far the
#                      robot got (pelvis x), read from the shim's state file
#   * clip progress  : the same fall time expressed relative to the motion's length
#   * tracking error : |torso - reference anchor| in the world frame over the clip, from the
#                      controller's own observation dump (columns torso_x/y/z and
#                      ref_anchor_x/y/z). That is the term which says whether the policy is
#                      following the motion instead of merely staying upright: mjlab's evaluation
#                      of the same checkpoint reports 0.025 m for the torso.
#
# Usage:
#   analysis/tools/trial.sh [--button N] [--run SECONDS] [--label NAME] [--keep-sim]
#   analysis/tools/trial.sh --analyze-only --label NAME        # re-report an existing trial directory
#
#   --button  RL mode to enter (default 3 = RL_DEFAULT); 4 = RL_ALT_DEFAULT
#   --run     how long to record after entering the mode (default 70 s; the clip is 45.7 s)
#   --label   directory name under /tmp/x2_trials (default: date + button)
#   --keep-sim  leave the sim running afterwards (for inspecting in the GUI)
#
# Every trial restarts both the simulator and the controller: the controller releases the harness
# once per process, so a second entry into RL in the same process would leave the robot hanging.
#
# Clock note: the shim's state lines are stamped by the watcher with CLOCK_MONOTONIC seconds
# (/proc/uptime), the same clock the controller stamps its observation rows with, so the two can
# be aligned without guessing.
#
set -euo pipefail

CONTAINER="${X2_CONTAINER:-x2-humble}"
ROBOT="${X2_ROBOT:-x2_suspended}"
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
CLIP_S="${X2_CLIP_S:-45.72}"   # length of the qianghuo reference at 50 Hz
SETTLE_S="${X2_SETTLE_S:-1.0}" # controller's post-release reference hold (release_harness.settle_s)
BUTTON=3
RUN=70
LABEL=""
KEEP_SIM=0
ANALYZE_ONLY=0

while [ "$#" -gt 0 ]; do
  case "$1" in
    --button)       BUTTON="${2:?}"; shift 2 ;;
    --run)          RUN="${2:?}"; shift 2 ;;
    --label)        LABEL="${2:?}"; shift 2 ;;
    --keep-sim)     KEEP_SIM=1; shift ;;
    --analyze-only) ANALYZE_ONLY=1; shift ;;
    -h|--help)      sed -n '2,30p' "$0" | sed 's/^# \{0,1\}//'; exit 0 ;;
    *) echo "unknown argument: $1" >&2; exit 1 ;;
  esac
done
LABEL="${LABEL:-$(date +%Y%m%d-%H%M%S)-button$BUTTON}"
OUT="/tmp/x2_trials/$LABEL"

in_container() { docker exec "$CONTAINER" bash -lc "$1"; }
ros() { in_container "source /opt/ros/humble/setup.bash; source \$HOME/ws/install/setup.bash; export ROS_DISABLE_DAEMON=1; $1"; }
now_mono() { in_container "cut -d' ' -f1 /proc/uptime"; }

if [ "$ANALYZE_ONLY" = 0 ]; then
  echo "=== trial $LABEL (button $BUTTON, ${RUN}s, robot $ROBOT)"
  mkdir -p "$OUT"
  in_container "pkill -f rl_deploy_controller" 2>/dev/null || true
  "$HERE/sim.sh" stop >/dev/null 2>&1 || true
  "$HERE/sim.sh" start --robot "$ROBOT" >/dev/null
  in_container "mkdir -p $OUT; rm -f /tmp/x2_hook_ctrl /tmp/x2_hook_state /tmp/x2_trial_ctl.log /tmp/x2_trial_watch.log; wc -l < /tmp/x2_obs.csv 2>/dev/null || echo 0" > "$OUT/obs_lines_before"
  now_mono > "$OUT/started_mono"

  # Record the harness state at 10 Hz for the whole trial (monotonic clock + the shim's state
  # line): this is the only place the pelvis height and the band force are visible.
  docker exec -i "$CONTAINER" bash -c 'cat > /tmp/x2_trial_watch.sh' <<'EOS'
while :; do
  printf '%s ' "$(cut -d' ' -f1 /proc/uptime)"
  cat /tmp/x2_hook_state 2>/dev/null
  sleep 0.1
done
EOS
  in_container "nohup bash /tmp/x2_trial_watch.sh > /tmp/x2_trial_watch.log 2>&1 & echo \$! > /tmp/x2_trial_watch.pid"
  docker exec -d "$CONTAINER" bash -lc "cd /work/x2_docker && ./start_controller.sh --config x2_sim_harness.yaml > /tmp/x2_trial_ctl.log 2>&1"

  # Wait for the controller's own startup line rather than sleeping a fixed amount.
  for _ in $(seq 1 30); do
    in_container "grep -q 'harness release on the first RL command' /tmp/x2_trial_ctl.log" 2>/dev/null && break
    sleep 1
  done

  # Warm the ROS graph with a harmless mode first (the harness is still holding the robot), then
  # enter the mode under test. --once can race discovery, which is why the first publish exists.
  ros "ros2 topic pub --once /joy sensor_msgs/msg/Joy '{buttons: [1,0,0,0]}'" >/dev/null 2>&1 || true
  sleep 2
  ros "ros2 topic pub --once /joy sensor_msgs/msg/Joy '{buttons: [$(for i in 0 1 2 3 4; do [ "$i" = "$BUTTON" ] && echo 1 || echo 0; done | paste -sd, -)]}'" >/dev/null 2>&1

  echo "=== recording for ${RUN}s"
  sleep "$RUN"

  BEFORE="$(cat "$OUT/obs_lines_before")"
  in_container "kill \$(cat /tmp/x2_trial_watch.pid) 2>/dev/null; \
    cp /tmp/x2_trial_watch.log $OUT/hook_watch.log; \
    cp /tmp/x2_hook_state $OUT/hook_state.txt 2>/dev/null; \
    cp /tmp/x2_trial_ctl.log $OUT/controller.log; \
    tail -n +$((BEFORE + 1)) /tmp/x2_obs.csv > $OUT/obs.csv"
  docker cp "$CONTAINER:$OUT/." "$OUT/"

  in_container "pkill -f rl_deploy_controller" 2>/dev/null || true
  [ "$KEEP_SIM" = 1 ] || "$HERE/sim.sh" stop >/dev/null 2>&1 || true
fi

python3 - "$OUT" "$CLIP_S" "$SETTLE_S" <<'PY'
import math, os, re, sys

out, clip_s, settle_s = sys.argv[1], float(sys.argv[2]), float(sys.argv[3])

def read(path):
    return open(path, errors="replace").read() if os.path.exists(path) else ""

# --- harness state: release time, pelvis trajectory ------------------------------------------
rows = []
for line in read(f"{out}/hook_watch.log").splitlines():
    m = re.match(r'^([\d.]+)\s+time=([\d.]+).*?mode=(\w+).*?pelvis=(-?[\d.]+),(-?[\d.]+),(-?[\d.]+)', line)
    if m:
        rows.append((float(m.group(1)), float(m.group(2)), m.group(3),
                     float(m.group(4)), float(m.group(5)), float(m.group(6))))
started = read(f"{out}/started_mono").strip()

print(f"  watch samples {len(rows)}")
if rows and started and rows[0][0] < float(started) - 1.0:
    print(f"  STALE EVIDENCE: first sample at {rows[0][0]:.1f} predates this trial (started {started}) - rerun")
t_rel = next((r[0] for r in rows if r[2] == 'release'), None)
if t_rel is None:
    print("  NO RELEASE SEEN - the mode was never entered (see controller.log)")
    t_end = rows[-1][0] if rows else 0.0
else:
    after = [r for r in rows if r[0] >= t_rel]
    t_end = after[-1][0]
    fall = next((r for r in after if r[5] < 0.35), None)
    print(f"  released at sim t={next(r[1] for r in rows if r[2] == 'release'):.2f}s, "
          f"recorded until +{t_end - t_rel:.2f}s")
    if fall:
        print(f"  FELL {fall[0] - t_rel:.2f}s after entry = {fall[0] - t_rel - settle_s:.2f}s into "
              f"the {clip_s:.2f}s clip, at x={fall[3]:.3f}m")
    else:
        print(f"  DID NOT FALL: pelvis z >= 0.35 for {t_end - t_rel:.2f}s after entry "
              f"(settle + clip is {settle_s + clip_s:.2f}s)")
    print(f"  max |pelvis x| {max(abs(r[3]) for r in after):.3f}m, "
          f"pelvis z {min(r[5] for r in after):.3f}..{max(r[5] for r in after):.3f}m")

# --- tracking error: torso vs reference anchor, over the clip ---------------------------------
# The CSV is t,obs0..obsN-1,<fixed 21-column debug tail>. The obs count follows the active
# policy's observation dim (170 SE / 164 NSE) and the file is append-only across trials, so
# locate the torso/ref columns from the right edge: lin_vel(3) ang_vel(3) anchor_pos(3)
# anchor_ori(6) torso(3) ref_anchor(3).
obs = [l.split(',') for l in read(f"{out}/obs.csv").splitlines() if l.strip() and l[0].isdigit()]
n_cols = len(obs[0]) if obs else 0
if n_cols < 21:
    print(f"  UNEXPECTED obs rows ({n_cols} columns) - layout changed, not analysing")
elif not obs:
    print("  no observation rows recorded")
else:
    i_torso = n_cols - 6
    i_ref = n_cols - 3
    t = [float(r[0]) for r in obs]
    rate = (len(t) - 1) / (t[-1] - t[0]) if len(t) > 1 and t[-1] > t[0] else 0.0
    err = [math.dist([float(r[i_torso]), float(r[i_torso+1]), float(r[i_torso+2])],
                     [float(r[i_ref]), float(r[i_ref+1]), float(r[i_ref+2])]) for r in obs]
    print(f"  obs rows {len(t)} spanning {t[-1]-t[0]:.1f}s at {rate:.1f} Hz")
    wind = [e for tt, e in zip(t, err) if t_rel is not None and t_rel + settle_s <= tt <= t_rel + settle_s + clip_s]
    if not wind:
        print("  no rows inside the clip window - reporting the whole recording instead")
        wind = err
    w = sorted(wind)
    print(f"  |torso - reference| over the clip ({len(wind)} samples = {len(wind)/max(rate, 1e-9):.1f}s): "
          f"mean {sum(wind)/len(wind):.3f}m, median {w[len(w)//2]:.3f}m, max {max(wind):.3f}m, "
          f"<0.10m {100*sum(1 for e in wind if e < 0.10)/len(wind):.0f}%, "
          f"<0.30m {100*sum(1 for e in wind if e < 0.30)/len(wind):.0f}%")
    print("  (mjlab's evaluation of this checkpoint reports 0.025m for the torso)")

# --- mode transitions, straight from the controller's log -------------------------------------
log = read(f"{out}/controller.log")
for pat in ("Switch to", "settle finished", "harness released", "WARN", "ERROR"):
    hits = [l.split(']: ', 1)[-1] for l in log.splitlines() if pat in l]
    if hits:
        print(f"  {pat}: {hits[:3]}" + (f" ... ({len(hits)} total)" if len(hits) > 3 else ""))
PY
echo "=== evidence in $OUT (hook_watch.log, obs.csv, controller.log)"
