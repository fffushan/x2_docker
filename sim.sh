#!/usr/bin/env bash
#
# sim.sh — start/stop/status the AimDK simulator (x2_rl_deploy_mujoco) in the container.
#
# Why this exists (all of these bit us):
#   * start_sim.sh keeps a `pgrep -f start_sim.sh` running-instance guard. That pattern also
#     matches *zombie* launchers, and the container's PID 1 (`sleep infinity`) never reaps
#     orphans — so after one unclean kill the vendor script refuses to start forever. This
#     script runs aima-sim-app directly with the same environment instead.
#   * headless runs need a live X server. A stale /tmp/.X11-unix socket survives a container
#     restart, and a zombie Xvfb stays in pgrep, so "socket exists" and "process exists" are
#     both insufficient; we check for a *live* Xvfb and probe the display for real.
#   * `ros2 topic list` can report a stale graph from the ROS daemon, so readiness is verified
#     by actually receiving a message.
#
# Usage (host side; the current shell must have Docker access):
#   ./sim.sh start [--gui] [--robot NAME] [--no-shim]     # default: headless, robot from the cache
#   ./sim.sh mode                             # how the last (running) sim was started
#   ./sim.sh stop | status | log [-f] | robots
#   ./sim.sh --help
#
#   --gui uses the host display (DISPLAY from $X2_DISPLAY, default :1) instead of Xvfb.
#   --no-shim starts without the bandhook shim (LD_PRELOAD), i.e. today's exact behavior.
#
# Environment:
#   X2_ROS_DOMAIN_ID   ROS 2 domain for the simulator and its ROS probes (default 0,
#                      the ROS default, so plain `ros2` commands in a shell keep working).
#                      Set a distinct value (1, 2, ...) to run in parallel with a teammate.
#                      An existing ROS_DOMAIN_ID is respected and wins.
#
#   start refuses when a simulator already runs in this container or on this domain.
#
set -euo pipefail

# One ROS 2 domain per run.  Without an explicit domain two runs share
# /aima/hal/joint/*/state and /aima/hal/joint/*/command.  An existing ROS_DOMAIN_ID always wins;
# otherwise X2_ROS_DOMAIN_ID selects the domain; otherwise the ROS default (0) applies.  Keeping
# the default at 0 matters: manual tooling such as `ros2 topic hz` runs on domain 0 unless it is
# told otherwise, so a non-zero default would silently hide the running simulator from the shell.
DEFAULT_ROS_DOMAIN_ID=0
if [ -n "${ROS_DOMAIN_ID:-}" ]; then
  ROS_DOMAIN_ID_SOURCE="ROS_DOMAIN_ID"
elif [ -n "${X2_ROS_DOMAIN_ID:-}" ]; then
  ROS_DOMAIN_ID="$X2_ROS_DOMAIN_ID"
  ROS_DOMAIN_ID_SOURCE="X2_ROS_DOMAIN_ID"
else
  ROS_DOMAIN_ID="$DEFAULT_ROS_DOMAIN_ID"
  ROS_DOMAIN_ID_SOURCE="default"
fi
case "$ROS_DOMAIN_ID" in
  ''|*[!0-9]*) echo "error: ROS domain id must be a non-negative integer (got '$ROS_DOMAIN_ID')" >&2; exit 2 ;;
esac
export ROS_DOMAIN_ID

CONTAINER="${X2_CONTAINER:-x2-humble}"
SIM_DIR="${X2_SIM_DIR:-/work/x2_references/aimdk-aarch64-artifacts/extra/x2_rl_deploy/x2_rl_deploy_mujoco}"
HEADLESS_DISPLAY="${X2_HEADLESS_DISPLAY:-:99}"
# How the last start ran, used by status output.
MODE_FILE="${X2_MODE_FILE:-$HOME/.cache/x2_docker/last-sim-mode}"
LOG=/tmp/x2-sim.log
ROS="source /opt/ros/humble/setup.bash; source \$HOME/ws/install/setup.bash; export ROS_DISABLE_DAEMON=1"

die() { echo "error: $*" >&2; exit 1; }
in_container() {
  # An inherited CYCLONEDDS_URI is forwarded so a pinned interface also reaches the ROS
  # probes here; unset means the docker exec line is unchanged.  Never defaulted here.
  local dds_env=()
  if [ -n "${CYCLONEDDS_URI:-}" ]; then dds_env=(-e "CYCLONEDDS_URI=$CYCLONEDDS_URI"); fi
  docker exec -e ROS_DOMAIN_ID="$ROS_DOMAIN_ID" "${dds_env[@]}" "$CONTAINER" bash -lc "$1"
}
usage() {
  awk 'NR > 1 && /^#/ { sub(/^# ?/, ""); print; next } NR > 1 { exit }' "$0"
  printf '\nEffective ROS domain: %s (from %s)\n' "$ROS_DOMAIN_ID" "$ROS_DOMAIN_ID_SOURCE"
}

preflight() {
  local running
  running="$(docker inspect -f '{{.State.Running}}' "$CONTAINER" 2>/dev/null || echo missing)"
  [ "$running" = "true" ] || die "container '$CONTAINER' is not running (start it with ./x2-dev.sh)"
  in_container "test -x $SIM_DIR/bin/aima-sim-app" || die "aima-sim-app not found in $SIM_DIR/bin"
}

# A process that is genuinely alive (not a zombie, which pgrep still reports).
# NB: aima-sim-app renames its own process to 'soc_sim', so pgrep -x never matches it;
# match the command line instead, with a bracket to keep the pattern from matching this
# shell's own command line.
live_pid() { in_container "for p in \$(pgrep -f '$1'); do [ \"\$(ps -o stat= -p \$p)\" != Z* ] && echo \$p; done | head -1"; }

# A simulator in another container on this domain collides just as one in this container does.
# Print "<container> <pid>" for the first such simulator, or nothing.  The other process is only
# inspected, never signalled.
other_container_sim_on_domain() {
  local name pid domain
  while IFS= read -r name; do
    [ -n "$name" ] || continue
    [ "$name" = "$CONTAINER" ] && continue
    pid="$(timeout 5 docker exec "$name" bash -c "for p in \$(pgrep -f '[a]ima-sim-app'); do [ \"\$(ps -o stat= -p \$p)\" != Z* ] && echo \$p; done | head -1" 2>/dev/null || true)"
    [ -n "$pid" ] || continue
    domain="$(timeout 5 docker exec "$name" bash -c "tr '\\0' '\\n' < /proc/$pid/environ | sed -n 's/^ROS_DOMAIN_ID=//p' | head -1" 2>/dev/null || true)"
    # An unset ROS_DOMAIN_ID is the ROS default, domain 0.
    [ -n "$domain" ] || domain=0
    if [ "$domain" = "$ROS_DOMAIN_ID" ]; then
      printf '%s %s\n' "$name" "$pid"
      return 0
    fi
  done < <(timeout 5 docker ps --format '{{.Names}}' 2>/dev/null || true)
  return 1
}

# Probe the display with a real X client instead of trusting the socket file.
# A display is usable only if a client can actually talk to it. The socket file appears
# slightly before the server accepts connections (and survives container restarts), so probe
# with xdpyinfo rather than trusting the socket or pgrep.
display_works() {
  local d="$1"
  [ -n "$(live_pid '[X]vfb')" ] || return 1
  in_container "test -S /tmp/.X11-unix/X${d#:}" || return 1
  in_container "DISPLAY=$d timeout 5 xdpyinfo >/dev/null 2>&1"
}

ensure_display() {
  local d="$1"
  if display_works "$d"; then
    echo "  display: $d (live)"
    return 0
  fi
  echo "  display: no live X server on $d — starting one"
  # Remove leftovers from a previous container run; never let pkill -f match this shell.
  in_container "pkill -9 -x Xvfb 2>/dev/null; rm -f /tmp/.X${d#:}-lock /tmp/.X11-unix/X${d#:}; setsid nohup Xvfb $d -screen 0 1280x1024x24 < /dev/null > /tmp/xvfb.log 2>&1 &" || true
  for _ in $(seq 1 40); do
    sleep 0.5
    display_works "$d" && { echo "  display: $d ready"; return 0; }
  done
  in_container "tail -5 /tmp/xvfb.log" || true
  die "Xvfb did not come up on $d"
}

# Runs aima-sim-app directly: environment replicated from bin/start_sim.sh, robot taken from
# the same cache file the vendor script uses.  With the bandhook shim present, LD_PRELOAD is
# injected here (unless --no-shim); a missing .so must never break startup, so it is gated on
# -f.  The shim is a no-op in mode=hold, so preloading it on a plain robot is harmless.
write_runner() {
  local shim_block=""
  if [ "${USE_SHIM:-1}" = 1 ]; then
    shim_block='if [ -f /work/x2_docker/shim/libbandhook.so ]; then
  export LD_PRELOAD=/work/x2_docker/shim/libbandhook.so
  [ -n "${X2_HOOK_DEBUG:-}" ] && export X2_HOOK_DEBUG=1
  echo "== sim.sh: bandhook shim preloaded (mode=hold, no-op until commanded)"
else
  echo "== sim.sh: --no-shim not set but libbandhook.so missing; running vendor-exact"
fi'
  fi
  in_container "cat > /tmp/x2_sim_direct.sh <<'WRAP'
#!/bin/bash
source /opt/ros/humble/setup.bash
[ -f \"\$HOME/ws/install/setup.bash\" ] && source \"\$HOME/ws/install/setup.bash\"
# The launcher selected this domain; a setup file must not silently replace it.
export ROS_DOMAIN_ID=$ROS_DOMAIN_ID
cd $SIM_DIR/bin || exit 1
current_dir=\$PWD
install_dir=\$current_dir/..
export LD_LIBRARY_PATH=\"\$current_dir:\$install_dir/bin:\$install_dir/lib:\$LD_LIBRARY_PATH\"
export EM_APP_NAME=\${EM_APP_NAME:-sim}
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export AGIBOT_ENABLE_HDS_COMPONENT=false
export AGIBOT_ENABLE_EVENT_COMPONENT=false
export AGIBOT_ENABLE_MONITOR_COMPONENT=false
export AGIBOT_ENABLE_MONITOR=true
export AGIBOT_ENABLE_AUDIT_COMPONENT=false
export AIMRT_PLUGIN_SHM_DEFAULT_WAIT_TIME_US=300
$shim_block
# AimRT net-plugin HTTP server: the vendor pins listen_port (51822), which sits inside the
# Linux ephemeral port range (see /proc/sys/net/ipv4/ip_local_port_range). An unrelated
# outbound connection can transiently hold that exact port (seen with the host security
# agent yunshu-up) and make the sim abort with \"0.0.0.0:51822 is already in use\". Pick a
# free port, preferring ports OUTSIDE the ephemeral range so the kernel can never hand it
# to an outbound connection again.
pick_free_port() {
  local min max candidates p hex
  min=\$(awk 'NR==1{print \$1}' /proc/sys/net/ipv4/ip_local_port_range 2>/dev/null || echo 32768)
  max=\$(awk 'NR==1{print \$2}' /proc/sys/net/ipv4/ip_local_port_range 2>/dev/null || echo 60999)
  candidates=\"\$(
    { [ \"\$max\" -lt 65535 ] && seq \$((max + 1)) 65535
      [ \"\$min\" -gt 1024 ] && seq 1024 \$((min - 1)); } 2>/dev/null | shuf -n 300
  )\"
  if [ -z \"\$candidates\" ]; then
    candidates=\"\$(seq \"\$min\" \"\$max\" 2>/dev/null | shuf -n 300)\"
  fi
  for p in \$candidates; do
    hex=\$(printf '%04X' \"\$p\")
    if ! grep -qE \":\$hex \" /proc/net/tcp /proc/net/tcp6 2>/dev/null; then
      echo \"\$p\"
      return 0
    fi
  done
  return 1
}
robot=\$(cat \"\$current_dir/sim_robot_name_cache.txt\" 2>/dev/null)
[ -n \"\$robot\" ] || { echo \"no robot selected; use: sim.sh start --robot NAME\" >&2; exit 1; }
configuration_dir=\$(cat \"\$current_dir/sim_configuration_directory_cache.txt\" 2>/dev/null)
[ -n \"\$configuration_dir\" ] || configuration_dir=\"\$install_dir/configuration\"
export SIM_ROBOT_PATH=\"\$configuration_dir/robot/\$robot\"
# An absolute --robot selects a model directory outside the vendor tree, which is how an overlay
# model (racket, ball, or any other extension) runs with the harness and its hook shim intact.
case \"\$robot\" in
  /*) export SIM_ROBOT_PATH=\"\$robot\" ;;
esac
export SIM_RESOURCE_MODEL_PATH=\"\$install_dir/resource/model\"
echo \"== sim.sh: robot=\$robot\"
cfg_file=\"\$SIM_ROBOT_PATH/simulator/default.yaml\"
echo \"== sim.sh: cfg=\$cfg_file\"
port=\$(pick_free_port || true)
if [ -n \"\$port\" ]; then
  # Never edit the vendor yaml in place: write a patched copy and use that.
  sed \"s/^\([ \\t]*\)listen_port: [0-9][0-9]*/\\1listen_port: \$port/\" \"\$cfg_file\" > /tmp/x2_sim_cfg.yaml
  cfg_file=/tmp/x2_sim_cfg.yaml
  echo \"== sim.sh: aimrt http listen_port -> \$port (via /tmp/x2_sim_cfg.yaml)\"
else
  echo \"== sim.sh: no free port found; leaving vendor listen_port unchanged\" >&2
fi
exec ./aima-sim-app --cfg_file_path=\"\$cfg_file\"
WRAP
chmod +x /tmp/x2_sim_direct.sh"
}

# Readiness: a message must actually arrive (a stale ROS graph can fake a topic list).
wait_ready() {
  local timeout="${1:-60}" t=0
  while [ "$t" -lt "$timeout" ]; do
    if in_container "$ROS; timeout 8 ros2 topic echo --once /aima/hal/odom/state >/dev/null 2>&1"; then
      return 0
    fi
    if [ -z "$(live_pid '[a]ima-sim-app')" ]; then
      echo "  sim exited during startup; last log lines:"
      in_container "tail -6 $LOG | sed 's/^/    /'"
      return 1
    fi
    sleep 2; t=$((t + 2))
  done
  return 1
}

save_mode() { mkdir -p "$(dirname "$MODE_FILE")"; printf '%s\n' "$1" > "$MODE_FILE" 2>/dev/null || true; }
last_mode() { cat "$MODE_FILE" 2>/dev/null | tr -d '[:space:]' || true; }

cmd_start() {
  local gui=0 robot="" auto_stop=0
  USE_SHIM=1
  while [ "$#" -gt 0 ]; do
    case "$1" in
      --gui) gui=1; shift ;;
      --robot) robot="${2:?}"; shift 2 ;;
      --auto-stop) auto_stop="${2:?}"; shift 2 ;;
      --no-shim) USE_SHIM=0; shift ;;
      *) die "unknown option: $1" ;;
    esac
  done
  preflight

  # Never signal a running simulator from `start`: two runs on one domain share the HAL state and
  # command topics, so a silent replacement hides the collision.  Refuse, name the process, and
  # let `stop` be the one explicit way to remove it.
  local existing_pid existing_container existing_command other stop_hint
  existing_container="$CONTAINER"
  existing_pid="$(live_pid '[a]ima-sim-app')"
  # The vendor launcher can still be between its own start and the simulator process.
  [ -n "$existing_pid" ] || existing_pid="$(live_pid '[s]tart_sim.sh')"
  if [ -z "$existing_pid" ] && other="$(other_container_sim_on_domain)"; then
    read -r existing_container existing_pid <<< "$other"
  fi
  if [ -n "$existing_pid" ]; then
    if [ "$existing_container" = "$CONTAINER" ]; then
      existing_command="$(in_container "ps -o args= -p $existing_pid 2>/dev/null" || true)"
      stop_hint="./sim.sh stop"
    else
      existing_command="$(timeout 5 docker exec "$existing_container" bash -c "ps -o args= -p $existing_pid 2>/dev/null" 2>/dev/null || true)"
      stop_hint="X2_CONTAINER=$existing_container ./sim.sh stop"
    fi
    die "another simulator is already running in container '$existing_container' (pid $existing_pid): ${existing_command:-command line unavailable}
     refusing to start a second simulator on ROS domain $ROS_DOMAIN_ID; stop the existing one with '$stop_hint', or use another X2_ROS_DOMAIN_ID/container"
  fi

  echo "starting simulator (container $CONTAINER)"
  echo "  domain:  $ROS_DOMAIN_ID (from $ROS_DOMAIN_ID_SOURCE)"
  sleep 1

  # Always export the D5 snapshot path so the shim publishes coherent world state when
  # a diffusion_tracking policy is selected.  Harmless for non-D5 runs: the shim only
  # activates the snapshot writer when this variable is set, and the path matches the
  # value declared by every sim diffusion config (x2_sim_diffusion_gpu_phase.yaml).
  local diffusion_snapshot_env="X2_DIFFUSION_SNAPSHOT=/tmp/x2_d5_snapshot.bin"
  # The ball channel: the shim publishes the ball's world position and the body poses the camera
  # and plate frames need, at every mj_step.  The measurement publisher reads this file and runs
  # no physics of its own, so the ball the policy sees is the ball in the scene.
  local ball_state_env="X2_BALL_SNAPSHOT=/tmp/x2_ball_state.bin"
  local launch_env="export DISPLAY=${X2_DISPLAY:-:1} $diffusion_snapshot_env $ball_state_env"
  if [ "$gui" = 1 ]; then
    # The container can outlive a host NVIDIA driver/GPU reset. In that state its
    # inherited NVIDIA GLX overrides make GLFW fail with "could not create window"
    # even though X11 itself is healthy. Keep the visible host display and fall
    # back to Mesa software GL when the container cannot currently use NVIDIA.
    if ! in_container "nvidia-smi >/dev/null 2>&1"; then
      echo "  graphics: NVIDIA unavailable in container; using Mesa software GL"
      launch_env="unset __NV_PRIME_RENDER_OFFLOAD __GLX_VENDOR_LIBRARY_NAME; export DISPLAY=${X2_DISPLAY:-:1} LIBGL_ALWAYS_SOFTWARE=1 $diffusion_snapshot_env $ball_state_env"
    fi
  else
    ensure_display "$HEADLESS_DISPLAY"
    launch_env="unset __NV_PRIME_RENDER_OFFLOAD __GLX_VENDOR_LIBRARY_NAME; export DISPLAY=$HEADLESS_DISPLAY LIBGL_ALWAYS_SOFTWARE=1 $diffusion_snapshot_env $ball_state_env"
  fi

  if [ -n "$robot" ]; then
    case "$robot" in
      /*)
        # An absolute path is a model directory outside the vendor tree.  Validate it as a path,
        # not as a robot name, so an overlay model can use the harness and its hook shim.
        in_container "test -d $robot" || die "no such model directory: $robot"
        ;;
      *)
    in_container "test -d $SIM_DIR/configuration/robot/$robot" \
      || die "no such robot configuration: $robot (available: $(in_container "ls $SIM_DIR/configuration/robot | tr '\n' ' '"))"
        ;;
    esac
    in_container "printf '%s\n' '$robot' > $SIM_DIR/bin/sim_robot_name_cache.txt; rm -f $SIM_DIR/bin/sim_configuration_directory_cache.txt"
    echo "  robot:   $robot (written to cache)"
  else
    echo "  robot:   $(in_container "cat $SIM_DIR/bin/sim_robot_name_cache.txt 2>/dev/null || echo '<unset>'") (from cache)"
  fi

  write_runner
  # A stale control file from a previous run must never auto-release a fresh sim:
  # reset it to hold (and clear the state file so status liveness is honest).
  in_container "printf 'hold\n' > /tmp/x2_hook_ctrl; rm -f /tmp/x2_hook_state /tmp/x2_d5_snapshot.bin" || true
  # `docker exec -d` survives the docker client exiting. No `exec`: the bash stays as the
  # parent of aima-sim-app so it reaps it when we stop the sim.
  # Forward an inherited CYCLONEDDS_URI so a caller can pin the simulator's DDS interface;
  # unset means the docker exec line is unchanged.  Never defaulted here.
  local dds_env=()
  if [ -n "${CYCLONEDDS_URI:-}" ]; then dds_env=(-e "CYCLONEDDS_URI=$CYCLONEDDS_URI"); fi
  docker exec -d -e ROS_DOMAIN_ID="$ROS_DOMAIN_ID" "${dds_env[@]}" "$CONTAINER" bash -lc "$launch_env; /tmp/x2_sim_direct.sh > $LOG 2>&1"
  echo "  log:     container:$LOG"

  if [ "$auto_stop" != 0 ]; then
    # Safety net for unattended runs: the simulator is a windowed application with a 1 kHz
    # publish loop, so it keeps drawing power as long as it runs.
    docker exec -d "$CONTAINER" bash -lc "sleep $((auto_stop * 60)); pkill -f '[a]ima-sim-app' 2>/dev/null" || true
    echo "  auto-stop: after ${auto_stop} min"
  fi

  if wait_ready 60; then
    save_mode "$( [ "$gui" = 1 ] && echo gui || echo headless )"
    echo "  status:  up (odom publishing, pid $(live_pid '[a]ima-sim-app'))"
  else
    die "simulator did not become ready"
  fi
}

cmd_stop() {
  # aima-sim-app needs ~3 s to shut down after SIGTERM; checking after 1 s reports a live process
  # that is already dying, and a start that follows immediately then overlaps it.
  in_container "pkill -f '[a]ima-sim-app' 2>/dev/null; pkill -x start_sim.sh 2>/dev/null" || true
  local p="" i
  for i in $(seq 1 12); do
    p="$(live_pid '[a]ima-sim-app')"
    [ -z "$p" ] && break
    sleep 1
  done
  if [ -n "$p" ]; then
    echo "  sim ignored SIGTERM after 12 s, sending SIGKILL"
    in_container "pkill -9 -f '[a]ima-sim-app' 2>/dev/null" || true
    sleep 2
    p="$(live_pid '[a]ima-sim-app')"
  fi
  [ -z "$p" ] && echo "  sim stopped" || echo "  sim still running (pid $p)"
  # A window can outlive the process that owned it (the container's PID 1 does not reap, so a
  # defunct process can hold the X connection). With no simulator left, any MuJoCo window on the
  # host display is a ghost: close it so it does not look like a second sim.
  if [ -z "$p" ]; then
    in_container "export DISPLAY=${X2_DISPLAY:-:1}; for w in \$(timeout 5 xdotool search --name MuJoCo 2>/dev/null); do timeout 3 xdotool windowkill \$w 2>/dev/null; done; true" || true
  fi
}

cmd_status() {
  preflight
  local pid; pid="$(live_pid '[a]ima-sim-app')"
  echo "  sim:        ${pid:-not running}"
  echo "  robot:      $(in_container "cat $SIM_DIR/bin/sim_robot_name_cache.txt 2>/dev/null || echo '<unset>'")"
  local m; m="$(last_mode)"; m="${m:-headless}"
  echo "  mode:       $m   (how the running sim was started)"
  # Shim liveness: the shim writes /tmp/x2_hook_state ~20 Hz; a fresh mtime means it is
  # loaded and alive.
  local shim_state shim_age=""
  if in_container "test -f /tmp/x2_hook_state" 2>/dev/null; then
    shim_age="$(in_container "echo \$(( \$(date +%s) - \$(stat -c %Y /tmp/x2_hook_state) ))" 2>/dev/null)"
    shim_state="$(in_container "cat /tmp/x2_hook_state 2>/dev/null")"
    if [ -n "$shim_age" ] && [ "$shim_age" -lt 5 ] 2>/dev/null; then
      echo "  shim:       ACTIVE (state file ${shim_age}s old)"
      echo "  hook:       $shim_state"
    else
      echo "  shim:       loaded but state stale (${shim_age:-?}s old) — sim may be stuck"
    fi
  else
    echo "  shim:       off (no state file — --no-shim run or shim absent)"
  fi
  if [ "$m" = gui ]; then
    echo "  display:    host display ${X2_DISPLAY:-:1}"
  else
    echo "  display:    ${HEADLESS_DISPLAY} ($( [ -n "$(live_pid '[X]vfb')" ] && echo "live Xvfb $(live_pid '[X]vfb')" || echo "no live Xvfb"))"
  fi
  if [ -n "$pid" ]; then
    echo "  odom:       $(in_container "$ROS; timeout 8 ros2 topic echo --once /aima/hal/odom/state 2>/dev/null | awk '/position:/{p=1} p&&/z:/{printf \"pelvis z=%.3f\", \$2; exit}'")"
    echo "  joint rate: $(in_container "$ROS; timeout 12 ros2 topic hz --window 100 /aima/hal/joint/leg/state 2>/dev/null | head -1")"
  fi
}

case "${1:-}" in
  start)  shift; cmd_start "$@" ;;
  stop)   cmd_stop ;;
  mode)   m="$(last_mode)"; echo "  ${m:-headless (default)}" ;;
  status) cmd_status ;;
  log)    shift; exec docker exec "$CONTAINER" tail "${1:--40}" "$LOG" ;;
  robots) in_container "ls $SIM_DIR/configuration/robot" ;;
  -h|--help) usage; exit 0 ;;
  *) usage; exit 1 ;;
esac
