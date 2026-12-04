#!/usr/bin/env bash
# Launch the X2 controller in the foreground, inside the simulator container.
#
# ONE configuration file drives a run.  The file lives in the fixed configuration directory
#   $CONTROLLER_DIR/config/hardware
# so only its NAME is needed, and it carries every parameter of the run: the launch mode
# (launch_mode:), the state source, the policy gains, the safety limits, the D5 lane keys and the
# evidence directory.  A launch is therefore one config name plus one policy name:
#
#   ./start_controller.sh --config x2_sim_diffusion_gpu.yaml --tracking-policy vgk8-baseline
#
# There is no --simulation and no --hardware flag, and no implicit config default: the config says
# what it is for, and `--list-configs` prints what each file enables.
#
# Read-only modes (--check-config, --list-policies, --list-configs) never signal an existing
# controller.
set -euo pipefail

# One ROS 2 domain per run.  Without an explicit domain two runs share /aima/hal/joint/*/state and
# /aima/hal/joint/*/command.  An existing ROS_DOMAIN_ID always wins; otherwise X2_ROS_DOMAIN_ID
# selects the domain; otherwise the ROS default (0) applies, so manual `ros2` commands in a plain
# shell still see the controller.  Use a distinct value to run beside a teammate.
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

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# Match the controller executable itself, and only it: its command line STARTS with the binary
# path (ros2 run execs the binary with its arguments).  A loose substring match also hits any
# process whose command line merely mentions the name, which includes this launcher's own shell
# because the controller directory name appears in the config path; the guard then signalled the
# caller and escalated to SIGKILL against it.
CONTROLLER_PATTERN='^[^ ]*x2_rl_deploy_controller( |$)'
CONTROLLER_DIR="${X2_CONTROLLER_DIR:-$SCRIPT_DIR/x2_controller/x2_rl_deploy_controller}"
# The fixed configuration directory.  `--config` resolves a bare file name here, so a run needs no
# path.  An absolute or relative path is still accepted for a config kept elsewhere.
CONFIG_DIR="$CONTROLLER_DIR/config/hardware"
CONFIG=""
TRACKING_POLICY=""
POLICY_DIR=""
POLICY_DIR_EXPLICIT=0
MODE="launch"          # launch | check | list | configs

usage() {
  cat <<EOF
Usage: $0 --config NAME.yaml [--tracking-policy NAME] [--policy-dir DIR]
       $0 --config NAME.yaml --check-config [--tracking-policy NAME] [--policy-dir DIR]
       $0 --config NAME.yaml --list-policies [--policy-dir DIR]
       $0 --list-configs
       $0 --help

Every parameter of a run lives in the ONE selected configuration file, which is read from
$CONFIG_DIR
so a run needs its name only, for example:

  $0 --config x2_sim_diffusion_gpu.yaml --tracking-policy vgk8-baseline

--config NAME.yaml    configuration file name (a path is accepted too).  It carries the launch
                      mode (launch_mode:), so no --simulation/--hardware flag is needed or
                      accepted, and it is the only place a lane parameter is set.
--tracking-policy N   policy name in the store (default: config/rl_model next to the config).
--policy-dir DIR      explicit policy store root.
--check-config        offline preflight of the selected configuration: loads and validates every
                      asset and reports mode eligibility.  Never touches a running controller.
--list-policies       list the policy store of the selected configuration.
--list-configs        print every available configuration with the features it enables.
--help                this text.

Environment: X2_CONTROLLER_DIR overrides the controller directory, X2_ROS_SETUP and
X2_WORKSPACE_SETUP the sourced setup files (default: this checkout's install/setup.bash,
then x2_controller/install/setup.bash, then ~/ws/install/setup.bash), X2_GPU_ENV the
optional GPU runtime.
X2_ROS_DOMAIN_ID selects the ROS 2 domain (default $DEFAULT_ROS_DOMAIN_ID); an existing
ROS_DOMAIN_ID wins.  Effective domain: $ROS_DOMAIN_ID (from $ROS_DOMAIN_ID_SOURCE).
A launch refuses when a controller with the same configuration is already running.
EOF
}
die() { echo "error: $*" >&2; exit 2; }
canonical_file() { realpath -e -- "$1"; }
canonical_dir() { local path; path="$(realpath -e -- "$1")" && [ -d "$path" ] && printf '%s\n' "$path"; }

# Resolve a config argument: a name in the fixed directory first, then the argument as a path
# relative to the caller's directory.  A bare name that exists in both places resolves to the fixed
# directory, so a run is reproducible from any cwd.
resolve_config() {
  local requested="$1" candidate
  if [ -f "$CONFIG_DIR/$requested" ]; then
    printf '%s\n' "$CONFIG_DIR/$requested"
    return 0
  fi
  if [ -f "$requested" ]; then
    printf '%s\n' "$requested"
    return 0
  fi
  candidate="$(ls -1 "$CONFIG_DIR"/*.yaml 2>/dev/null | sed 's#.*/##')"
  {
    echo "error: no configuration named '$requested' in $CONFIG_DIR"
    echo "available configurations:"
    printf '%s\n' "$candidate" | sed 's/^/  /'
    echo "run '$0 --list-configs' for what each one enables"
  } >&2
  return 1
}

while [ $# -gt 0 ]; do
  case "$1" in
    --config) CONFIG="${2:?--config needs a file name or path}"; shift 2 ;;
    --tracking-policy) TRACKING_POLICY="${2:?--tracking-policy needs a name}"; shift 2 ;;
    --policy-dir) POLICY_DIR="${2:?--policy-dir needs a path}"; POLICY_DIR_EXPLICIT=1; shift 2 ;;
    --check-config) [ "$MODE" = launch ] || die "--check-config conflicts with --$MODE"; MODE=check; shift ;;
    --list-policies) [ "$MODE" = launch ] || die "--list-policies conflicts with --$MODE"; MODE=list; shift ;;
    --list-configs) [ "$MODE" = launch ] || die "--list-configs conflicts with --$MODE"; MODE=configs; shift ;;
    # Removed on purpose: the launch mode is a property of the configuration file.
    --simulation) die "--simulation was removed: declare launch_mode: simulation in the config and pass --config NAME.yaml (see --help)" ;;
    --hardware) die "--hardware was removed: declare launch_mode: hardware in the config and pass --config NAME.yaml (see --help)" ;;
    --launch-mode) die "--launch-mode is a controller-internal check option; use --config NAME.yaml" ;;
    -h|--help) usage; exit 0 ;;
    --) shift; [ $# -eq 0 ] || die "unexpected arguments after --"; break ;;
    -*) die "unknown option '$1' (see --help)" ;;
    *) die "unexpected argument '$1': the config is selected with --config NAME.yaml" ;;
  esac
done

# The launch banner names the domain this process tree will use.  `--help` prints the same value
# from usage(), and --list-configs is a pure file listing with no ROS process, so it stays quiet.
if [ "$MODE" != configs ]; then
  echo "info: ROS domain: $ROS_DOMAIN_ID (from $ROS_DOMAIN_ID_SOURCE)" >&2
fi

[ -d "$CONTROLLER_DIR" ] || { echo "error: controller source not found: $CONTROLLER_DIR" >&2; exit 1; }
[ -d "$CONFIG_DIR" ] || { echo "error: configuration directory not found: $CONFIG_DIR" >&2; exit 1; }

# --- configuration index ---------------------------------------------------------------------
# One row per configuration file with the features it enables.  This is the answer to "which
# feature is on?", and it is derived from the files themselves, never from a maintained list.
if [ "$MODE" = configs ]; then
  [ -z "$CONFIG" ] || die "--list-configs does not take --config"
  exec python3 - "$CONFIG_DIR" <<'PY'
import glob, os, sys
try:
    import yaml
except ImportError:
    yaml = None
directory = sys.argv[1]
rows = []
for path in sorted(glob.glob(os.path.join(directory, '*.yaml'))):
    name = os.path.basename(path)
    if yaml is None:
        rows.append([name, '?', '?', '?', '?', '?', '?'])
        continue
    try:
        d = yaml.safe_load(open(path)) or {}
    except Exception as exc:  # a file that does not parse is reported, not hidden
        rows.append([name, 'PARSE ERROR: %s' % exc, '', '', '', '', ''])
        continue
    sim = (d.get('sim') or {})
    diffusion = (sim.get('diffusion') or {})
    hw = (d.get('hardware') or {})
    provider = (diffusion.get('execution_provider') or {})
    if isinstance(provider, str):
        provider = provider
    else:
        provider = provider.get('name', 'cpu') + (':%s' % provider.get('device_id') if provider.get('device_id') else '')
    state = 'snapshot' if diffusion.get('snapshot') else ('root_state' if hw.get('root_state') else 'none')
    rows.append([
        name,
        str(d.get('launch_mode', '-')),
        state,
        str(provider) if diffusion else '-',
        str(diffusion.get('history_init', '-')) if diffusion else '-',
        ('on' if diffusion.get('phase_selection') else 'off') if diffusion else '-',
        ('release_harness' if sim.get('release_harness') else '') or ('recovery' if d.get('recovery') else ''),
    ])
head = ['CONFIGURATION', 'MODE', 'STATE SOURCE', 'DENOISER', 'HISTORY', 'PHASE', 'SIM HOOK']
width = [max(len(str(r[i])) for r in rows + [head]) for i in range(len(head))]
line = '  '.join(h.ljust(width[i]) for i, h in enumerate(head))
print(line)
print('  '.join('-' * width[i] for i in range(len(head))))
for r in rows:
    print('  '.join(str(r[i]).ljust(width[i]) for i in range(len(head))))
print()
print('PHASE on: closed-loop phase selection, measured 2026-10-13 as NOT a fix (see the config header).')
print('HISTORY: how the eight past window rows are filled at engagement.')
PY
fi

if [ -z "$CONFIG" ]; then
  # A launch and a preflight need a configuration.  A store-only listing does not: the controller
  # accepts --list-policies --policy-dir DIR alone, so the wrapper must not demand a config there.
  if [ "$MODE" = list ]; then
    # With no configuration the store is the sibling default the packaging uses, so the plain
    # `--list-policies` stays a one-word command.
    [ "$POLICY_DIR_EXPLICIT" = 1 ] || POLICY_DIR="$CONTROLLER_DIR/config/rl_model"
  else
    usage >&2
    die "--config NAME.yaml is required"
  fi
fi
if [ -n "$CONFIG" ]; then
  CONFIG="$(resolve_config "$CONFIG")" || exit 2
  CONFIG="$(canonical_file "$CONFIG")" || { echo "error: config not found: $CONFIG" >&2; exit 1; }
fi
if [ "$POLICY_DIR_EXPLICIT" = 1 ]; then
  POLICY_DIR="$(canonical_dir "$POLICY_DIR")" || { echo "error: policy directory not found: $POLICY_DIR" >&2; exit 1; }
fi

# The configuration decides the mode.  The controller reads `launch_mode` itself, and this read
# only reports it and keeps the wrapper's own diagnostics honest.  A file without the key is
# accepted by the controller only together with an explicit mode flag, which this wrapper no
# longer offers, so it is refused here with the fix.
CONFIG_LAUNCH_MODE=""
if [ -n "$CONFIG" ]; then
CONFIG_LAUNCH_MODE="$(python3 - "$CONFIG" <<'PY' 2>/dev/null || true
import sys
try:
    import yaml
except ImportError:
    sys.exit(0)
try:
    d = yaml.safe_load(open(sys.argv[1])) or {}
except Exception:
    sys.exit(0)
mode = d.get('launch_mode')
if mode in ('hardware', 'simulation'):
    print(mode)
PY
)"
if [ -z "$CONFIG_LAUNCH_MODE" ]; then
  echo "error: $CONFIG does not declare launch_mode: hardware|simulation" >&2
  echo "       add that key to the configuration: it is what replaces --simulation/--hardware" >&2
  exit 2
fi
echo "info: configuration $CONFIG_LAUNCH_MODE mode: $(basename "$CONFIG")" >&2
fi

# The simulation lane reads coherent world state from the shim's snapshot packet, and the path must
# equal sim.diffusion.snapshot in the selected config.  sim.sh exports this for the whole simulator
# session; a controller started directly inside the container needs the same value, so take it from
# the configuration itself.  An explicit environment value still wins.
SNAPSHOT_PATH=""
if [ -n "$CONFIG" ]; then
SNAPSHOT_PATH="$(python3 - "$CONFIG" <<'PY' 2>/dev/null || true
import sys
try:
    import yaml
except ImportError:
    sys.exit(0)
try:
    d = yaml.safe_load(open(sys.argv[1])) or {}
except Exception:
    sys.exit(0)
path = ((d.get('sim') or {}).get('diffusion') or {}).get('snapshot')
if isinstance(path, str) and path:
    print(path)
PY
)"
fi
if [ -n "$SNAPSHOT_PATH" ] && [ -z "${X2_DIFFUSION_SNAPSHOT:-}" ]; then
  export X2_DIFFUSION_SNAPSHOT="$SNAPSHOT_PATH"
fi

# Standard ROS/ament setup scripts can legitimately inspect unset variables. Restore
# nounset immediately afterwards so wrapper argument/path handling remains strict.
source_setup() {
  local setup="$1" status
  set +u
  if source "$setup"; then status=0; else status=$?; fi
  set -u
  return "$status"
}
ROS_SETUP="${X2_ROS_SETUP:-/opt/ros/humble/setup.bash}"
[ -f "$ROS_SETUP" ] || { echo "error: ROS setup missing: $ROS_SETUP" >&2; exit 1; }
# Resolve the controller EXECUTABLE first, because the environment must match it.  `ros2 run`
# resolves whatever package the ament prefix path happens to contain, so a stale install that still
# exists beats a fresh build; that mismatch already produced runs where the printed overlay was
# correct and the process was an older binary that rejected a newer configuration key.  Take the
# newest executable among the installed overlays and this checkout's build tree, then source the
# install that matches it.  X2_CONTROLLER_EXEC pins a binary; an empty value keeps `ros2 run`.
resolve_controller_exec() {
  local best="" best_mtime=0 cand mtime
  local -a candidates=()
  # A colcon prefix may be merged (<prefix>/lib/<pkg>/...) or isolated
  # (<prefix>/<pkg>/lib/<pkg>/...), and this container's ~/ws is isolated.  List both
  # layouts for every prefix: a missing isolated form made the only surviving candidate
  # the stale x2_controller build tree, so the launcher silently ran the pre-112 binary
  # and refused a 29-value action_scale with "expected 31".
  for prefix in "$SCRIPT_DIR/install" \
                "$SCRIPT_DIR/x2_controller/install" \
                "$HOME/ws/install"; do
    candidates+=("$prefix/lib/x2_rl_deploy_controller/x2_rl_deploy_controller")
    candidates+=("$prefix/x2_rl_deploy_controller/lib/x2_rl_deploy_controller/x2_rl_deploy_controller")
  done
  candidates+=("$SCRIPT_DIR/x2_controller/build/x2_rl_deploy_controller/x2_rl_deploy_controller")
  for cand in "${candidates[@]}"; do
    [ -x "$cand" ] || continue
    mtime=$(stat -c %Y "$cand" 2>/dev/null || echo 0)
    if [ "$mtime" -gt "$best_mtime" ]; then
      best="$cand"
      best_mtime="$mtime"
    fi
  done
  printf '%s' "$best"
}
if [ -n "${X2_CONTROLLER_EXEC:-}" ]; then
  CONTROLLER_EXEC="$X2_CONTROLLER_EXEC"
else
  CONTROLLER_EXEC="$(resolve_controller_exec)"
fi

# Resolve the controller workspace.  X2_WORKSPACE_SETUP wins when it is set.  Otherwise prefer the
# install that matches the chosen executable - a build-tree binary pairs with its own install -
# then the repository root overlay, the nested x2_controller overlay and the historical ~/ws
# default.  A stale overlay here silently runs an old binary against a new bundle, so the
# resolution is printed.
if [ -n "${X2_WORKSPACE_SETUP:-}" ]; then
  WORKSPACE_SETUP="$X2_WORKSPACE_SETUP"
else
  WORKSPACE_SETUP=""
  case "$CONTROLLER_EXEC" in
    */build/*)
      candidate="${CONTROLLER_EXEC%%/build/*}/install/setup.bash"
      if [ -f "$candidate" ]; then WORKSPACE_SETUP="$candidate"; fi
      ;;
    */lib/*)
      candidate="${CONTROLLER_EXEC%%/lib/*}/setup.bash"
      if [ -f "$candidate" ]; then WORKSPACE_SETUP="$candidate"; fi
      # An isolated colcon install has no per-package setup.bash, so fall back to the
      # workspace that holds that package directory.  Without this the general list below
      # wins with a different overlay, and the binary then runs against an environment it
      # was not built in - the mismatch this block exists to prevent.
      if [ -z "$WORKSPACE_SETUP" ]; then
        candidate="${CONTROLLER_EXEC%%/x2_rl_deploy_controller/lib/*}/setup.bash"
        if [ -f "$candidate" ]; then WORKSPACE_SETUP="$candidate"; fi
      fi
      ;;
  esac
  if [ -z "$WORKSPACE_SETUP" ]; then
    for candidate in "$SCRIPT_DIR/install/setup.bash" \
                     "$SCRIPT_DIR/x2_controller/install/setup.bash" \
                     "$HOME/ws/install/setup.bash"; do
      if [ -f "$candidate" ]; then WORKSPACE_SETUP="$candidate"; break; fi
    done
  fi
fi
[ -n "$WORKSPACE_SETUP" ] && [ -f "$WORKSPACE_SETUP" ] || {
  echo "error: no workspace setup found; set X2_WORKSPACE_SETUP to the setup.bash of the" >&2
  echo "       workspace that built x2_rl_deploy_controller (for example" >&2
  echo "       $SCRIPT_DIR/install/setup.bash)" >&2
  exit 1
}
echo "workspace: $WORKSPACE_SETUP" >&2
# shellcheck disable=SC1090
source_setup "$ROS_SETUP"
# shellcheck disable=SC1090
source_setup "$WORKSPACE_SETUP"
# Optional GPU runtime for the D5 diffusion denoiser.  When this file exists it puts the
# CUDA-enabled ONNX Runtime and the CUDA runtime libraries ahead of the CPU-only ONNX Runtime the
# image ships; without it every launch is exactly as before.  The D5 denoiser needs the GPU: on
# the CPU provider its planner never returns an acceptable plan inside the D5 window.
GPU_ENV="${X2_GPU_ENV:-$HOME/ws/gpu_env.sh}"
if [ -f "$GPU_ENV" ]; then
  # shellcheck disable=SC1090
  source_setup "$GPU_ENV"
fi
# Re-assert the domain after the ament/GPU setup files: this launch's domain is the value resolved
# at the top, not anything a setup file may define.
export ROS_DOMAIN_ID

# The executable was resolved before the environment, so the install that was sourced is the one
# that matches it.  Report the pair, then run that binary directly; `ros2 run` stays the fallback.
if [ -n "$CONTROLLER_EXEC" ] && [ -x "$CONTROLLER_EXEC" ]; then
  echo "controller: $CONTROLLER_EXEC ($(stat -c %y "$CONTROLLER_EXEC" | cut -d. -f1))" >&2
else
  echo "warning: no controller executable found; falling back to 'ros2 run'" >&2
  CONTROLLER_EXEC=""
fi

run_controller() {
  if [ -n "$CONTROLLER_EXEC" ]; then
    "$CONTROLLER_EXEC" "$@"
    return
  fi
  local -a cmd=(ros2 run x2_rl_deploy_controller x2_rl_deploy_controller)
  cmd+=("$@")
  "${cmd[@]}"
}
selection_args=()
[ -n "$TRACKING_POLICY" ] && selection_args+=(--tracking-policy "$TRACKING_POLICY")
# An omitted root intentionally lets the runtime use policy_store.directory or the selected
# config sibling. Only an administrative caller-supplied root overrides that authority.
# A listing that named no configuration resolves the sibling default above, so pass the store
# whenever one is known.
[ -n "$POLICY_DIR" ] && selection_args+=(--policy-dir "$POLICY_DIR")

case "$MODE" in
  list)
    if [ -n "$CONFIG" ]; then
      run_controller --list-policies --config "$CONFIG" "${selection_args[@]}"
    else
      run_controller --list-policies "${selection_args[@]}"
    fi
    ;;
  check)
    # No --launch-mode: the controller checks the mode the configuration declares for itself.
    run_controller --check-config "$CONFIG" "${selection_args[@]}"
    ;;
  launch)
    # Contract/model failure must leave a working foreground controller untouched. CONFIG and
    # any explicit root are canonicalized once, so preflight and post-cd exec are identical.
    # The preflight applies the SAME eligibility predicate the runtime applies, for the mode the
    # configuration declares, so an ineligible configuration is refused HERE, before any
    # pgrep/pkill/signal can stop an existing controller.
    run_controller --check-config "$CONFIG" "${selection_args[@]}"
    controller_running() {
      local pid state
      while read -r pid; do
        if [ -z "$pid" ]; then
          continue
        fi
        state="$(ps -o stat= -p "$pid" 2>/dev/null || true)"
        # Empty state means the pid is already gone: it vanished between pgrep and ps, or it is
        # not visible from here.  That is not a running controller.  A zombie is not running
        # either: the container's PID 1 is `sleep infinity` and never reaps orphans, so a dead
        # controller can stay visible to pgrep for the whole container lifetime.
        if [ -z "$state" ]; then
          continue
        fi
        case "$state" in
          Z*) continue ;;
          *) return 0 ;;
        esac
      done < <(pgrep -f "$CONTROLLER_PATTERN" || true)
      return 1
    }
    # A second launch of the SAME configuration is refused: it would publish alongside the running
    # controller on the same domain.  A different configuration keeps the historical replace
    # behaviour below.  The comparison uses the exact --config argument this launcher passes.
    same_config_controller_pid() {
      local pid state argument index
      local -a argv
      while read -r pid; do
        [ -n "$pid" ] || continue
        state="$(ps -o stat= -p "$pid" 2>/dev/null || true)"
        [ -n "$state" ] || continue
        case "$state" in Z*) continue ;; esac
        argv=()
        if [ -r "/proc/$pid/cmdline" ]; then
          while IFS= read -r -d '' argument; do argv+=("$argument"); done < "/proc/$pid/cmdline" || true
        else
          # No readable /proc entry: fall back to the single-line form.  This cannot preserve
          # spaces, so it is only a fallback for a real process this shell cannot inspect.
          while IFS= read -r argument; do argv+=("$argument"); done \
            < <(ps -o args= -p "$pid" 2>/dev/null | tr ' ' '\n')
        fi
        for ((index = 0; index < ${#argv[@]}; index++)); do
          if [ "${argv[index]}" = "--config" ] && [ $((index + 1)) -lt ${#argv[@]} ] && [ "${argv[index + 1]}" = "$CONFIG" ]; then
            printf '%s\n' "$pid"
            return 0
          fi
          if [ "${argv[index]}" = "--config=$CONFIG" ]; then
            printf '%s\n' "$pid"
            return 0
          fi
        done
      done < <(pgrep -f "$CONTROLLER_PATTERN" || true)
      return 1
    }
    same_config_pid="$(same_config_controller_pid || true)"
    if [ -n "$same_config_pid" ]; then
      same_config_command="$(ps -o args= -p "$same_config_pid" 2>/dev/null || true)"
      die "a controller is already running with the same configuration (pid $same_config_pid): ${same_config_command:-command line unavailable}
     refusing to launch a second controller on ROS domain $ROS_DOMAIN_ID; stop the existing one first with Ctrl+C, or: kill -INT $same_config_pid"
    fi
    # A previous controller with a DIFFERENT configuration is signalled, but it never blocks the
    # launch.  Refusing every replacement was annoying and wrong: an unreaped or already-dead
    # process left every later launch failing with "previous controller did not exit within 3
    # seconds after SIGINT".  A genuinely stuck process is still removed, by escalating to
    # SIGKILL; anything that survives SIGKILL cannot be code that publishes commands.
    if controller_running; then
      pkill -INT -f "$CONTROLLER_PATTERN" || true
      for _ in $(seq 1 30); do controller_running || break; sleep 0.1; done
      if controller_running; then
        echo "warning: a previous controller survived SIGINT; escalating to SIGKILL" >&2
        pkill -KILL -f "$CONTROLLER_PATTERN" || true
        for _ in $(seq 1 20); do controller_running || break; sleep 0.1; done
        if controller_running; then
          echo "warning: a process matching '$CONTROLLER_PATTERN' still exists (unreaped or unkillable); launching anyway" >&2
        fi
      fi
    fi
    cd "$CONTROLLER_DIR"
    # exec replaces this shell with the controller.  No launcher process remains between the caller
    # and the controller, so SIGTERM/SIGINT reach one PID and terminating the launcher cannot orphan
    # the controller.  No mode flag: the configuration file declares the launch mode.
    if [ -n "$CONTROLLER_EXEC" ]; then
      exec "$CONTROLLER_EXEC" --config "$CONFIG" "${selection_args[@]}"
    fi
    exec ros2 run x2_rl_deploy_controller x2_rl_deploy_controller --config "$CONFIG" "${selection_args[@]}"
    ;;
esac
