#!/usr/bin/env bash
# Focused offline wrapper tests. No ROS, controller, HAL, Docker, or robot process is started.
#
# These tests cover the ONE-file interface: `--config NAME.yaml` selects a configuration from the
# fixed directory, the configuration declares its own launch mode (`launch_mode:`), and no
# --simulation/--hardware flag exists any more.
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"
TMP="$(mktemp -d /tmp/x2-named-tooling.XXXXXX)"
trap 'rm -rf "$TMP"' EXIT
mkdir -p "$TMP/controller/config/hardware" "$TMP/controller/config/rl_model" "$TMP/bin" "$TMP/from another cwd"
# A configuration is a real file with a launch_mode line: the wrapper reads it to decide the mode
# and refuses a file that does not declare one.
printf 'launch_mode: simulation\n' > "$TMP/controller/config/hardware/x2_sim_harness.yaml"
printf 'launch_mode: simulation\n' > "$TMP/controller/config/hardware/d5_sim.yaml"
printf 'launch_mode: simulation\n' > "$TMP/controller/config/hardware/valid_sim.yaml"
printf 'launch_mode: hardware\n'   > "$TMP/controller/config/hardware/robot.yaml"
printf '# no launch_mode here\n'   > "$TMP/controller/config/hardware/no_mode.yaml"
printf 'launch_mode: hardware\n'   > "$TMP/from another cwd/custom config.yaml"
# Ament setups often read unset variables. This would fail under the wrapper's nounset if
# setup sourcing did not temporarily disable it.
cat > "$TMP/setup.bash" <<'EOF'
: "${AMENT_LIKE_UNSET}"
EOF
cat > "$TMP/ws.bash" <<'EOF'
: "${AMENT_LIKE_WORKSPACE_UNSET}"
EOF
LOG="$TMP/calls"
# Mock the controller binary.  X2_TEST_FAIL_CHECK=1 fails every --check-config.  A sibling
# "<config>.refuse" marker makes the config-eligibility preflight exit 4, emulating the runtime's
# mode refusal; a "<config>.refuse-<mode>" marker does the same for an explicit --launch-mode,
# which the hardware template still passes.  Every other invocation exits 0.
cat > "$TMP/bin/ros2" <<'EOF'
#!/usr/bin/env bash
echo "ros2:$*" >> "$X2_TEST_LOG"
if [ "${X2_TEST_FAIL_CHECK:-0}" = 1 ]; then
  case " $* " in
    *" --check-config "*) exit 1 ;;
  esac
fi
config=""; launch_mode=""; args=("$@")
for ((i = 1; i < ${#args[@]}; ++i)); do
  if [ "${args[i]}" = "--check-config" ]; then config="${args[i+1]:-}"; fi
  if [ "${args[i]}" = "--launch-mode" ]; then launch_mode="${args[i+1]:-}"; fi
done
if [ -n "$config" ] && [ -e "${config}.refuse" ]; then exit 4; fi
if [ -n "$config" ] && [ -n "$launch_mode" ] && [ -e "${config}.refuse-${launch_mode}" ]; then exit 4; fi
exit 0
EOF
# pgrep only reports a controller when X2_TEST_PGREP_RUNNING=1; pkill records an attempted stop.
# Neither ever touches a real process.
cat > "$TMP/bin/pgrep" <<'EOF'
#!/usr/bin/env bash
echo "pgrep:$*" >> "$X2_TEST_LOG"
[ "${X2_TEST_PGREP_RUNNING:-0}" = 1 ] || exit 1
echo "${X2_TEST_PGREP_PID:-999999}"
EOF
cat > "$TMP/bin/pkill" <<'EOF'
#!/usr/bin/env bash
echo "pkill:$*" >> "$X2_TEST_LOG"
exit 0
EOF
chmod +x "$TMP/bin"/*
# `! grep ...` is exempt from `set -e`, so process assertions must be explicit to be effective.
require_no_process_probe() {
  if grep -Eq '^(pgrep|pkill):' "$1"; then
    echo "unexpected process probe/signal in $1" >&2; exit 1
  fi
}
require_no_stop_signal() {
  if grep -Eq '^pkill:' "$1"; then
    echo "unexpected stop signal in $1" >&2; exit 1
  fi
}
wrapper() {  # wrapper <log> [arguments...]
  local log="$1"; shift
  PATH="$TMP/bin:$PATH" X2_TEST_LOG="$log" X2_CONTROLLER_DIR="$TMP/controller" \
    X2_ROS_SETUP="$TMP/setup.bash" X2_WORKSPACE_SETUP="$TMP/ws.bash" \
    "$ROOT/start_controller.sh" "$@"
}
expect_refusal() {  # expect_refusal <description> [arguments...]
  local description="$1"; shift
  if wrapper "$TMP/refusal.log" "$@" > "$TMP/refusal.out" 2>&1; then
    echo "expected refusal: $description" >&2; cat "$TMP/refusal.out" >&2; exit 1
  fi
}

# A read-only list uses the runtime config context (no shell YAML/store guess) and never touches a
# process.  --check-config without --policy-dir intentionally lets the config resolve its own root.
: > "$LOG"
wrapper "$LOG" --config x2_sim_harness.yaml --list-policies
wrapper "$LOG" --config x2_sim_harness.yaml --check-config --tracking-policy 'gravity-anchor'
grep -F -- "--list-policies --config $TMP/controller/config/hardware/x2_sim_harness.yaml" "$LOG" >/dev/null
grep -F -- "--check-config $TMP/controller/config/hardware/x2_sim_harness.yaml" "$LOG" >/dev/null
grep -F -- '--tracking-policy gravity-anchor' "$LOG" >/dev/null
! grep -F -- '--policy-dir' "$LOG"
# The configuration is the mode authority: the wrapper forwards no --launch-mode and no mode flag.
! grep -F -- '--launch-mode' "$LOG"
! grep -Eq -- '--simulation|--hardware' "$LOG"
require_no_process_probe "$LOG"

# A store-only listing needs no configuration, exactly like the controller binary.
: > "$LOG"
wrapper "$LOG" --list-policies --policy-dir "$TMP/controller/config/rl_model"
grep -F -- "--list-policies --policy-dir $TMP/controller/config/rl_model" "$LOG" >/dev/null
require_no_process_probe "$LOG"

# Without --config and without --policy-dir a launch is refused, but a listing is not: it uses the
# sibling default store the packaging resolves, so the plain one-word listing keeps working.
expect_refusal 'a launch without --config' --tracking-policy gravity
: > "$LOG"
wrapper "$LOG" --list-policies
grep -F -- "--list-policies --policy-dir $TMP/controller/config/rl_model" "$LOG" >/dev/null
require_no_process_probe "$LOG"

# An unknown configuration name is refused together with the names that do exist.
expect_refusal 'an unknown configuration name' --config nope.yaml
grep -F -- 'x2_sim_harness.yaml' "$TMP/refusal.out" >/dev/null
grep -F -- '--list-configs' "$TMP/refusal.out" >/dev/null

# A configuration that does not declare its launch mode is refused with the fix.
expect_refusal 'a configuration without launch_mode' --config no_mode.yaml
grep -F -- 'launch_mode' "$TMP/refusal.out" >/dev/null

# The removed mode flags are refused explicitly, with the replacement named.
expect_refusal '--simulation' --simulation --config x2_sim_harness.yaml
grep -F -- '--simulation was removed' "$TMP/refusal.out" >/dev/null
grep -F -- 'launch_mode: simulation' "$TMP/refusal.out" >/dev/null
expect_refusal '--hardware' --hardware --config robot.yaml
grep -F -- '--hardware was removed' "$TMP/refusal.out" >/dev/null
# A positional argument is no longer a config selector either.
expect_refusal 'a positional config' x2_sim_harness.yaml

# --list-configs prints one row per configuration and needs no config.
: > "$LOG"
wrapper "$LOG" --list-configs > "$TMP/configs.out"
grep -F -- 'x2_sim_harness.yaml' "$TMP/configs.out" >/dev/null
grep -F -- 'simulation' "$TMP/configs.out" >/dev/null
grep -F -- 'robot.yaml' "$TMP/configs.out" >/dev/null
require_no_process_probe "$LOG"

# A successful relative config/policy-root launch from another cwd must check and exec the exact
# same canonical path after the launcher changes into CONTROLLER_DIR, and must pass no mode flag.
mkdir -p "$TMP/from another cwd/policies"
: > "$LOG"
(
  cd "$TMP/from another cwd"
  wrapper "$LOG" --config 'custom config.yaml' --policy-dir policies --tracking-policy gravity
)
CANON_CONFIG="$(realpath "$TMP/from another cwd/custom config.yaml")"
CANON_STORE="$(realpath "$TMP/from another cwd/policies")"
grep -F -- "--check-config $CANON_CONFIG --tracking-policy gravity --policy-dir $CANON_STORE" "$LOG" >/dev/null
grep -F -- "--config $CANON_CONFIG --tracking-policy gravity --policy-dir $CANON_STORE" "$LOG" >/dev/null
require_no_stop_signal "$LOG"

# A failed actual-launch preflight must happen before controller process discovery/signal.
: > "$LOG"
if PATH="$TMP/bin:$PATH" X2_TEST_LOG="$LOG" X2_TEST_FAIL_CHECK=1 X2_CONTROLLER_DIR="$TMP/controller" \
  X2_ROS_SETUP="$TMP/setup.bash" X2_WORKSPACE_SETUP="$TMP/ws.bash" \
  "$ROOT/start_controller.sh" --config x2_sim_harness.yaml --tracking-policy bad-name; then
  echo "expected preflight failure" >&2; exit 1
fi
require_no_process_probe "$LOG"

# Mode eligibility must be refused BEFORE any process discovery/signal, so a running controller is
# never stopped for a launch the runtime would reject.  The mock encodes the outcome per config,
# and pgrep reports a running controller so any reachable stop would be recorded by the pkill mock.
touch "$TMP/controller/config/hardware/d5_sim.yaml.refuse"
: > "$LOG"
if PATH="$TMP/bin:$PATH" X2_TEST_LOG="$LOG" X2_TEST_PGREP_RUNNING=1 X2_CONTROLLER_DIR="$TMP/controller" \
  X2_ROS_SETUP="$TMP/setup.bash" X2_WORKSPACE_SETUP="$TMP/ws.bash" \
  "$ROOT/start_controller.sh" --config d5_sim.yaml; then
  echo "expected a mode refusal for d5_sim.yaml" >&2; exit 1
fi
grep -F -- "--check-config $TMP/controller/config/hardware/d5_sim.yaml" "$LOG" >/dev/null
require_no_process_probe "$LOG"

# An eligible simulation config passes the mode preflight.  No controller is reported running, so
# nothing is stopped and the mock launch command is what the wrapper execs.
: > "$LOG"
wrapper "$LOG" --config valid_sim.yaml
grep -F -- "--check-config $TMP/controller/config/hardware/valid_sim.yaml" "$LOG" >/dev/null
grep -F -- "--config $TMP/controller/config/hardware/valid_sim.yaml" "$LOG" >/dev/null
require_no_stop_signal "$LOG"

# Hardware template list/check are offline binary calls and never invoke ros2 service/migration.
BUNDLE="$TMP/bundle"
mkdir -p "$BUNDLE/bin" "$BUNDLE/config/hardware" "$BUNDLE/config/rl_model" \
         "$BUNDLE/install/lib/x2_rl_deploy_controller"
printf 'launch_mode: hardware\n' > "$BUNDLE/config/hardware/x2_standing.yaml"
# the release launcher's own default name must exist in the fixture too
printf 'launch_mode: hardware\n' > "$BUNDLE/config/hardware/x2_standing_root_state.yaml"
printf 'launch_mode: hardware\n' > "$BUNDLE/config/hardware/x2_other.yaml"
cat > "$BUNDLE/bin/env.sh" <<'EOF'
#!/usr/bin/env bash
EOF
cat > "$BUNDLE/install/lib/x2_rl_deploy_controller/x2_rl_deploy_controller" <<'EOF'
#!/usr/bin/env bash
echo "controller:$*" >> "$X2_TEST_LOG"
EOF
chmod +x "$BUNDLE/bin/env.sh" "$BUNDLE/install/lib/x2_rl_deploy_controller/x2_rl_deploy_controller"
cp "$ROOT/cross-aarch64/templates/launch.hardware.sh" "$BUNDLE/bin/launch.sh"
chmod +x "$BUNDLE/bin/launch.sh"
: > "$LOG"
PATH="$TMP/bin:$PATH" X2_TEST_LOG="$LOG" "$BUNDLE/bin/launch.sh" --list-policies
PATH="$TMP/bin:$PATH" X2_TEST_LOG="$LOG" "$BUNDLE/bin/launch.sh" --check-config --tracking-policy gravity
grep -F -- 'controller:--list-policies --policy-dir' "$LOG" >/dev/null
grep -F -- 'controller:--check-config' "$LOG" >/dev/null
grep -F -- '--launch-mode hardware' "$LOG" >/dev/null
grep -F -- '--tracking-policy gravity' "$LOG" >/dev/null
! grep -F 'ros2:' "$LOG"

# The release launcher selects a configuration by NAME from its own bundle directory.
: > "$LOG"
PATH="$TMP/bin:$PATH" X2_TEST_LOG="$LOG" "$BUNDLE/bin/launch.sh" --check-config --config x2_other.yaml
grep -F -- "controller:--check-config $BUNDLE/config/hardware/x2_other.yaml" "$LOG" >/dev/null
# An unknown name is refused instead of silently falling back to the default config.
: > "$LOG"
if PATH="$TMP/bin:$PATH" X2_TEST_LOG="$LOG" "$BUNDLE/bin/launch.sh" --check-config --config nope.yaml > "$TMP/bundle-refusal.out" 2>&1; then
  echo "expected the release launcher to refuse an unknown config name" >&2; exit 1
fi
grep -F -- 'no configuration named' "$TMP/bundle-refusal.out" >/dev/null
! grep -F -- 'controller:--check-config' "$LOG"

# Hardware mode executes the offline command-ready preflight before the launch. The mode
# migration is deliberately skipped only in this mock fixture, never on real hardware.
# This test host has no controlling terminal, so the no-terminal override stands in for the
# operator's terminal; the refusal itself is asserted here too.
: > "$LOG"
if PATH="$TMP/bin:$PATH" X2_TEST_LOG="$LOG" X2_SKIP_MODE_CHECK=1 \
    "$BUNDLE/bin/launch.sh" --hardware --tracking-policy gravity 2> "$TMP/no-tty.log"; then
  echo 'FAIL: --hardware without a terminal should refuse' >&2
  exit 1
fi
grep -F -- 'no usable /dev/tty' "$TMP/no-tty.log" >/dev/null
! grep -F 'controller:--hardware' "$LOG"
! grep -F 'ros2:' "$LOG"

echo '# --hardware with the no-terminal override'
: > "$LOG"
PATH="$TMP/bin:$PATH" X2_TEST_LOG="$LOG" X2_SKIP_MODE_CHECK=1 X2_ALLOW_NO_TERMINAL=1 \
  "$BUNDLE/bin/launch.sh" --hardware --tracking-policy gravity
grep -F -- 'controller:--check-config' "$LOG" >/dev/null
grep -F -- '--require-command-ready' "$LOG" >/dev/null
grep -F -- 'controller:--hardware' "$LOG" >/dev/null
[ "$(grep -n -- 'controller:--check-config' "$LOG" | head -1 | cut -d: -f1)" -lt \
  "$(grep -n -- 'controller:--hardware' "$LOG" | head -1 | cut -d: -f1)" ]

# A version-2 VAE bundle is selected by the same --tracking-policy NAME interface: no new
# launcher flag exists, so the wrappers must forward the name and the store unchanged.
: > "$LOG"
mkdir -p "$TMP/from another cwd/vae store"
(
  cd "$TMP/from another cwd"
  wrapper "$LOG" --config 'custom config.yaml' --check-config --tracking-policy vae-tennis_000 --policy-dir 'vae store'
)
grep -F -- '--check-config' "$LOG" >/dev/null
grep -F -- '--tracking-policy vae-tennis_000' "$LOG" >/dev/null
grep -F -- "--policy-dir $(realpath "$TMP/from another cwd/vae store")" "$LOG" >/dev/null
require_no_process_probe "$LOG"
: > "$LOG"
PATH="$TMP/bin:$PATH" X2_TEST_LOG="$LOG" "$BUNDLE/bin/launch.sh" --observe-only --tracking-policy vae-tennis_000
grep -F -- 'controller:--observe-only' "$LOG" >/dev/null
grep -F -- '--tracking-policy vae-tennis_000' "$LOG" >/dev/null
grep -F -- '--policy-dir' "$LOG" >/dev/null
! grep -F 'ros2:' "$LOG"

echo 'tooling launcher mocks: all passed'
