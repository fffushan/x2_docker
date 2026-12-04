#!/usr/bin/env python3
"""Step-response identification for ONE joint, as a three-mode tool with a keyboard menu.

The robot has no open-loop torque input: the only handle is a position target plus a (kp, kd)
pair, so the servo loop is always closed around the joint.  This tool measures that CLOSED-LOOP
response, which is the thing the simulator has to reproduce.

MODES
  damping        startup mode.  Every joint gets the vendor's latched-stop command: position 0,
                 stiffness 0, the per-joint Kd of `damping:` in x2_native_profile.yaml.  Nothing
                 holds a pose here, so the arm will sag until you leave this mode.
  joint_default  hold the carry pose (`joint_default.pose` in the config) with the native
                 joint_default gains, from the same profile the controller uses in its own mode 2.
  step           one selected joint follows an amplitude sequence; the other 30 hold the carry
                 pose at the vendor RL gains, which is what the policy runs at.

KEYS (one press, no Enter)
  0    damping, from ANY mode, in the next command (<= 2 ms at 500 Hz)
  d    in damping: minimum-jerk ramp from the MEASURED pose to the carry pose over --ramp-s,
       then hold it.  This is the controller's mode 2 profile, not a linear ramp.
  r    in joint_default or in step mode with no sequence running: print the menu, one joint per
       line, and type the number.  The menu is built from the carry pose, so it lists every joint
       the robot has: 31 on the tennis hardware config, in config order, from the legs to the head.
       Type `z` for a zero digit - `0` is the stop key in every mode, at every moment, so joint 10
       is `1` then `z`, and 31 is `3` then `1`.  A number that is a prefix of a longer one (1, 2, 3)
       waits 1.5 s or one Enter.
  A    in joint_default: sweep over every joint in menu order, twice: the first press states how
       many joints and minutes, the second arms it.  Load-bearing joints (hip, knee, ankle) use the
       capped amplitude list (--load-bearing-deg, default 3 deg) because a 10 deg hip or ankle step
       on a standing robot moves the centre of mass by about 10 cm; every other joint takes the
       full list.  `0` cancels the sweep.
  a    in step mode: arm the sequence.  The tool then holds the carry pose until the selected
       joint has been still (|qdot| below --ready-max-vel-deg-s) for 0.5 s, so the baseline of the
       first step is a settled pose; then it runs the whole amplitude sequence and returns to
       joint_default by itself.  A static sag below the carry pose is normal: it is reported as
       `sag` and the response is measured from the settled baseline.
  q    quit: damping for --release-s, then exit.  Ctrl-C does the same.

STEP SEQUENCE (one `a` press)
  For each amplitude in --amplitudes-deg, in order:
      command carry + amplitude INSTANTLY, hold --settle-s while recording,
      command carry INSTANTLY, hold --settle-s while recording.
  After the last one the tool returns to joint_default on its own.  `a` is ignored while a
  sequence runs; `0` aborts it into damping.

The target change is instantaneous on purpose.  A ramped step measures quasi-static drag and
friction, not the inertia, damping and delay the fit needs.

Output, one directory per run (`--out`, default `~/data/joint_step/<UTC>/`):
  states.csv    one row per callback. Raw header and callback clocks (ns), position, velocity, effort.
                header.stamp must use the node's ROS clock (verify before a motion trial).
                It is publisher time, not necessarily encoder time. A source sequence gap
                means messages not observed only if IDs advance per publisher and group.
                Rows stay in RAM until shutdown; use short captures until memory is measured.
  events.csv    every key press, mode change and phase boundary, with the clock
  commands.csv  a 20 Hz sample of what was published: mode, phase, target, kp, kd
  command_edges.csv  tested group's local publish brackets and actual step targets/gains
  steps.csv     complete outward holds: baseline, peak, steady, travel, rise, overshoot
  meta.json     configuration, gains, menu, mode timeline, stream counts
  summary.txt   the steps.csv table as text

Usage in the simulator container, with the harness running:

  source /opt/ros/humble/setup.bash; source $HOME/ws/install/setup.bash
  python3 tools/joint_step_test.py --config x2_tennis.yaml --check
  python3 tools/joint_step_test.py --config x2_tennis.yaml --publish

On the robot the same command works after `source <release>/bin/env.sh`; `--config` then names the
hardware config, because that is where the carry pose lives.  The controller must NOT be running:
it publishes the same four command topics, and two publishers mean both targets are applied in
turn.  Nothing is published without `--publish` (`--arm` still works; it was the first name of that
flag and read like "the robot arm", which was a poor choice).

A SIGKILL of this process leaves the last commanded target in the firmware.  Press `0` or `q`
rather than killing it; the robot's own watchdogs and the controller's latched damping remain the
outer safety layer.

Nothing in the control loop waits.  The periodic system-state check runs `ros2 service call` on a
worker thread and the loop only reads its snapshot, because the first version called it inline with a
3 s deadline: on run `20261109T033956Z` that left 15 holes of 3.01-3.05 s in the 20 Hz command log,
and the `0` pressed during one was read 3.043 s late.  `--state-poll-s` sets the interval.  The
Develop_MC gate before the loop is still synchronous, and still runs before anything is published.
"""

from __future__ import annotations

import argparse
import csv
import errno
import json
import math
import os
import re
import signal
import subprocess
import sys
import threading
import time
from contextlib import ExitStack
from datetime import datetime, timezone
from pathlib import Path

GROUPS = ("arm", "head", "leg", "waist")

# The joint-state reader must never turn a starved executor into a latency meter.  A
# KEEP_LAST history deeper than one message reports the depth of its own buffer as message age:
# with depth 50 the 2026-11-21 review measured 50 / rate of extra age -- 98 ms at the 500 Hz
# limbs and 148 ms at the 333 Hz head -- and about 2 ms with depth 1 on the same subscriber
# pattern (docs/reports/REPORT-joint-step-162-20261121.md, sections 4.2 and 4.3).  Do not raise
# this value.  `require_state_depth` refuses anything else at both the planning stage and the
# QoS construction, and the subscriptions are verified again after creation.
STATE_QOS_DEPTH = 1
MAX_STATE_AGE_NS = 20_000_000


def require_state_depth(depth) -> int:
    """Return one, or stop: a joint-state history longer than one message is a bug."""
    if int(depth) != 1:
        raise SystemExit(
            "joint-state QoS depth must be 1, got %r.  A deeper keep-last history reports its "
            "own buffer depth as message age (50 / rate: 98 ms at the limbs, 148 ms at the head "
            "in the 2026-11-21 review).  See "
            "docs/reports/REPORT-joint-step-162-20261121.md." % (depth,))
    return 1

MODE_DAMPING = "damping"
MODE_DEFAULT = "joint_default"
MODE_STEP = "step"

# The step menu: keys 1-9.  1-7 are the right arm in kinematic order; 8 and 9 are spares.
# The menu is built from the carry pose, so it lists every joint the tool can step, in the order
# the config declares them: 31 on the tennis hardware config, from the legs to the head.  A fixed
# table was wrong the moment the test stopped being right-arm-only.
def load_joint_limits(path=None):
    """{joint: (lower, upper)} in radians, from the JSON that `export_joint_limits.py` writes.

    The numbers are the controller's own clamp table (`limits.source: robot_model`).  They are
    carried as data because a release installs no headers: the tool runs from a bare directory on
    the robot.  Returns {} when no file is found, and the caller then refuses to go past 5 deg.
    """
    candidates = []
    if path:
        candidates.append(Path(path))
    candidates.append(Path(__file__).resolve().parent / "joint_limits.json")
    for candidate in candidates:
        if candidate.is_file():
            try:
                data = json.loads(candidate.read_text())
            except (OSError, ValueError):
                continue
            limits = {name: (float(pair[0]), float(pair[1]))
                      for name, pair in data.get("limits_rad", {}).items()}
            if limits:
                return candidate, limits
    return None, {}


def joint_group(name: str) -> str:
    """Body part of a joint, for the menu headings.  Derived from the name, never from a list."""
    if "waist" in name:
        return "waist"
    if "head" in name:
        return "head"
    side = "left" if name.startswith("left") else "right" if name.startswith("right") else ""
    if any(k in name for k in ("_hip_", "_knee_", "_ankle_")):
        return (side + " leg").strip()
    if any(k in name for k in ("_shoulder_", "_elbow_", "_wrist_")):
        return (side + " arm").strip()
    return side or "other"


#: Joints that carry the robot's weight.  A 10 deg step on a standing robot is not the same test as
#: a 10 deg step on a free arm: it moves the centre of mass by about 10 cm, so these are capped.
LOAD_BEARING_MARKERS = ("_hip_", "_knee_", "_ankle_")


def is_load_bearing(name: str) -> bool:
    return any(marker in name for marker in LOAD_BEARING_MARKERS)


def build_menu(carry) -> dict:
    """{number as text: joint}, numbered from 1 in the carry pose's own order."""
    return {str(index + 1): name for index, name in enumerate(carry)}

# Vendor reference-policy PD gains (`motion_control.yaml` rl_config.kps/kds), the table mjlab's
# `apply_vendor_rl_gains` installs and the numbers the tennis export carries.  Used in STEP mode,
# because that is what the policy runs at.  The three waist joints are the retuned values.
VENDOR_GAINS = {
    "left_hip_pitch_joint": (120.0, 5.0), "right_hip_pitch_joint": (120.0, 5.0),
    "left_hip_roll_joint": (100.0, 4.0), "right_hip_roll_joint": (100.0, 4.0),
    "left_hip_yaw_joint": (100.0, 4.0), "right_hip_yaw_joint": (100.0, 4.0),
    "left_knee_joint": (150.0, 5.0), "right_knee_joint": (150.0, 5.0),
    "left_ankle_pitch_joint": (40.0, 2.0), "right_ankle_pitch_joint": (40.0, 2.0),
    "left_ankle_roll_joint": (40.0, 2.0), "right_ankle_roll_joint": (40.0, 2.0),
    "waist_yaw_joint": (40.0, 4.0), "waist_pitch_joint": (200.0, 4.0),
    "waist_roll_joint": (200.0, 4.0),
    "left_shoulder_pitch_joint": (50.0, 3.0), "right_shoulder_pitch_joint": (50.0, 3.0),
    "left_shoulder_roll_joint": (50.0, 3.0), "right_shoulder_roll_joint": (50.0, 3.0),
    "left_shoulder_yaw_joint": (50.0, 3.0), "right_shoulder_yaw_joint": (50.0, 3.0),
    "left_elbow_joint": (50.0, 3.0), "right_elbow_joint": (50.0, 3.0),
    "left_wrist_yaw_joint": (20.0, 2.0), "right_wrist_yaw_joint": (20.0, 2.0),
    "left_wrist_pitch_joint": (20.0, 2.0), "right_wrist_pitch_joint": (20.0, 2.0),
    "left_wrist_roll_joint": (20.0, 2.0), "right_wrist_roll_joint": (20.0, 2.0),
    "head_yaw_joint": (3.4, 0.114), "head_pitch_joint": (0.8, 0.051),
}

# `joint_default:` in x2_native_profile.yaml: the vendor's position-control stand pose and gains,
# the same block the controller loads in its own mode 2.  The two head joints carry zero gain in
# that capture, so they are left at zero here rather than invented.
JOINT_DEFAULT_GAINS = {
    "left_hip_pitch_joint": (40.0, 4.0), "right_hip_pitch_joint": (40.0, 4.0),
    "left_hip_roll_joint": (40.0, 4.0), "right_hip_roll_joint": (40.0, 4.0),
    "left_hip_yaw_joint": (30.0, 3.0), "right_hip_yaw_joint": (30.0, 3.0),
    "left_knee_joint": (80.0, 8.0), "right_knee_joint": (80.0, 8.0),
    "left_ankle_pitch_joint": (40.0, 4.0), "right_ankle_pitch_joint": (40.0, 4.0),
    "left_ankle_roll_joint": (20.0, 2.0), "right_ankle_roll_joint": (20.0, 2.0),
    "waist_yaw_joint": (150.0, 3.0), "waist_pitch_joint": (300.0, 3.0),
    "waist_roll_joint": (300.0, 3.0),
    "left_shoulder_pitch_joint": (30.0, 1.0), "right_shoulder_pitch_joint": (30.0, 1.0),
    "left_shoulder_roll_joint": (20.0, 1.0), "right_shoulder_roll_joint": (20.0, 1.0),
    "left_shoulder_yaw_joint": (20.0, 1.0), "right_shoulder_yaw_joint": (20.0, 1.0),
    "left_elbow_joint": (50.0, 1.0), "right_elbow_joint": (50.0, 1.0),
    "left_wrist_yaw_joint": (50.0, 1.0), "right_wrist_yaw_joint": (50.0, 1.0),
    "left_wrist_pitch_joint": (20.0, 1.0), "right_wrist_pitch_joint": (20.0, 1.0),
    "left_wrist_roll_joint": (20.0, 1.0), "right_wrist_roll_joint": (20.0, 1.0),
    "head_yaw_joint": (0.0, 0.0), "head_pitch_joint": (0.0, 0.0),
}

# `damping:` in x2_native_profile.yaml: the measured native DAMPING_DEFAULT command.  This is what
# the controller sends when it latches a stop, so the stop here is the same command.
STOP_DAMPING = {
    "head_pitch_joint": 0.5, "head_yaw_joint": 0.0,
    "left_ankle_pitch_joint": 7.5, "left_ankle_roll_joint": 3.0, "left_elbow_joint": 3.0,
    "left_hip_pitch_joint": 9.0, "left_hip_roll_joint": 8.0, "left_hip_yaw_joint": 8.0,
    "left_knee_joint": 8.0, "left_shoulder_pitch_joint": 4.0, "left_shoulder_roll_joint": 5.0,
    "left_shoulder_yaw_joint": 3.0, "left_wrist_pitch_joint": 1.0, "left_wrist_roll_joint": 1.0,
    "left_wrist_yaw_joint": 3.0, "right_ankle_pitch_joint": 7.5, "right_ankle_roll_joint": 3.0,
    "right_elbow_joint": 3.0, "right_hip_pitch_joint": 9.0, "right_hip_roll_joint": 8.0,
    "right_hip_yaw_joint": 8.0, "right_knee_joint": 8.0, "right_shoulder_pitch_joint": 4.0,
    "right_shoulder_roll_joint": 5.0, "right_shoulder_yaw_joint": 3.0,
    "right_wrist_pitch_joint": 1.0, "right_wrist_roll_joint": 1.0, "right_wrist_yaw_joint": 3.0,
    "waist_pitch_joint": 5.0, "waist_roll_joint": 5.0, "waist_yaw_joint": 5.0,
}

#: The step list.  5 sits between 3 and 10 because it is the amplitude a limit-restricted joint can
#: still take, and because the overshoot of this arm is amplitude dependent: 3 and 10 alone leave the
#: curve unconstrained in the middle.
DEFAULT_AMPLITUDES = (-0.5, 0.5, -1.0, 1.0, -3.0, 3.0, -5.0, 5.0, -10.0, 10.0)

#: Margins kept clear of a joint limit, in degrees.  A step stops this far short of the limit.
LIMIT_MARGIN_DEG = 1.0

# The vendor system state machine.  `bin/launch.sh` in the release gates its `--hardware` on exactly
# this: state Develop_MC and status IN_READY (=1).  Migrating is done by the vendor's own tool.
STATE_SERVICE = "/aimdk_5Fmsgs/srv/GetSystemState"
REQUIRED_STATE = "Develop_MC"
STATUS_IN_READY = 1
STATUS_NAMES = {0: "IN_INITIAL", 1: "IN_READY", 2: "IN_MOVE", 3: "IN_ROLLBACK",
                4: "IN_FALLBACK", 5: "IN_FALLBACK_MOVE"}
# The two shell snippets are copied from the release's bin/launch.sh, because that path is the one
# that works on this robot: the same `ros2 service call`, the same grep in the caller, the same
# `set +u` subshell around `migrate_system_state`, and the same 5 s re-query after a migration.
# Reimplementing them in-process is what failed first: the service client returned nothing useful
# and a single 2 s re-query declared failure while the vendor state machine was still IN_MOVE.
QUERY_COMMAND = ('source /opt/ros/humble/setup.bash >/dev/null 2>&1; '
                 'source "$HOME/aimdk/install/setup.bash" >/dev/null 2>&1; '
                 'timeout 15 ros2 service call %s aimdk_msgs/srv/GetSystemState 2>/dev/null'
                 % STATE_SERVICE)
MIGRATE_COMMAND = ('set +u; source /opt/ros/humble/setup.bash && '
                   'source "$HOME/aimdk/install/setup.bash" && '
                   'timeout 150 ros2 run py_examples migrate_system_state Develop_MC')


# ------------------------------------------------------------------ configuration


def carry_pose_from_config(path: Path) -> dict:
    """Read `joint_default.pose` without a YAML dependency.

    The block is a flat `name: value` list, so a hand parse is enough and avoids importing a
    library the robot's python may not have.
    """
    lines = Path(path).read_text().splitlines()
    start = next((i for i, line in enumerate(lines) if re.match(r"^joint_default:\s*$", line)),
                 None)
    if start is None:
        raise SystemExit(f"{path}: no top-level `joint_default:` block")
    pose_at = None
    for i in range(start + 1, len(lines)):
        line = lines[i]
        if line.strip() and not line.lstrip().startswith("#") and not line[:1].isspace():
            break                                    # left the joint_default block
        if re.match(r"^\s+pose:\s*$", line):
            pose_at = i
            break
    if pose_at is None:
        raise SystemExit(f"{path}: no `pose:` under joint_default")
    indent = len(lines[pose_at]) - len(lines[pose_at].lstrip())
    pose = {}
    for line in lines[pose_at + 1:]:
        if not line.strip() or line.lstrip().startswith("#"):
            continue
        if len(line) - len(line.lstrip()) <= indent:
            break
        m = re.match(r"^\s*([A-Za-z0-9_]+):\s*(-?\d+(?:\.\d*)?(?:[eE][-+]?\d+)?)", line)
        if m:
            pose[m.group(1)] = float(m.group(2))
    if len(pose) < 20:
        raise SystemExit(f"{path}: joint_default.pose has only {len(pose)} joints")
    return pose


def resolve_config(name: str) -> Path:
    """Find the configuration by name: explicit path, then the places a launch uses.

    On the robot the config lives in the deployed release, so `--config x2_tennis_hardware.yaml`
    resolves against `$X2_CONFIG_DIR` or `./config/hardware` when the tool is started from a
    release directory.
    """
    path = Path(name)
    candidates = [path]
    if os.environ.get("X2_CONFIG_DIR"):
        candidates.append(Path(os.environ["X2_CONFIG_DIR"]) / name)
    here = Path(__file__).resolve().parent
    candidates += [
        Path.cwd() / "config/hardware" / name,
        here.parent / "x2_controller/x2_rl_deploy_controller/config/hardware" / name,
        Path("/work/x2_docker/x2_controller/x2_rl_deploy_controller/config/hardware") / name,
    ]
    for candidate in candidates:
        if candidate.exists():
            return candidate
    raise SystemExit("--config %s: not found.  Tried: %s"
                     % (name, ", ".join(str(c) for c in candidates)))


def min_jerk(s: float) -> float:
    """10s^3 - 15s^4 + 6s^5: zero velocity and acceleration at both ends, as the controller's
    JOINT_DEFAULT transition uses."""
    s = min(1.0, max(0.0, s))
    return s * s * s * (10.0 + s * (-15.0 + 6.0 * s))


# ------------------------------------------------------------------ the mode machine


class Planner:
    """Mode, key handling and the commanded targets.  No ROS, so it can be tested directly.

    `command()` is asked once per publish tick and returns a dict:

      mode        damping | joint_default | step  (what the tool is in)
      phase       ramp | hold | to | back | waiting | damping
      targets     {joint: position} to publish (ignored in damping)
      gains       {joint: (kp, kd)}
      joint       the stepped joint, or None
      step_index  1-based index into the amplitude list, or 0
      amplitude   degrees, or 0.0
    """

    def __init__(self, carry, amplitudes_deg, ramp_s, settle_s, gains_step, joint_kp=None,
                 joint_kd=None, stop_kd=None, ready_max_vel_deg_s=5.0, arm_still_s=0.5,
                 arm_timeout_s=15.0, load_bearing_deg=0.0, digit_timeout_s=1.5,
                 limits=None, limit_margin_deg=LIMIT_MARGIN_DEG):
        self.carry = dict(carry)
        self.menu = build_menu(self.carry)
        self.menu_numbers = sorted(int(k) for k in self.menu)
        self.load_bearing_deg = float(load_bearing_deg) if load_bearing_deg else None
        self.digit_timeout_s = float(digit_timeout_s)
        self.limits = dict(limits or {})
        self.limit_margin_deg = float(limit_margin_deg)
        self.amplitudes = [float(a) for a in amplitudes_deg]
        self.ramp_s = float(ramp_s)
        self.settle_s = float(settle_s)
        self.gains_step = {n: tuple(v) for n, v in gains_step.items()}
        self.gains_default = {n: JOINT_DEFAULT_GAINS.get(n, (0.0, 0.0)) for n in carry}
        self.stop_kd = stop_kd
        self.joint_kp = joint_kp
        self.joint_kd = joint_kd
        self.ready_max_vel_deg_s = float(ready_max_vel_deg_s)
        self.arm_still_s = float(arm_still_s)
        self.arm_timeout_s = float(arm_timeout_s)

        self.mode = MODE_DAMPING
        self.joint = None                  # the joint selected for stepping
        self.menu_pending = False
        self.digits = ""                   # digits typed after `r`, resolved to one number
        self.digits_t0 = 0.0
        self.queue = []                    # joints left in an `A` sweep
        self.sweep_pending = False         # one `A` down, the confirming `A` not yet
        self.amp_current = list(self.amplitudes)
        self.pending_output = None         # long text for the caller to print (the menu)
        self.ramp_from = None              # measured pose captured when the ramp started
        self.ramp_t0 = None
        self.seq = None                    # dict(index, phase, t0, target)
        self.events = []                   # (t, text) the caller stamps

    # -- helpers ---------------------------------------------------------
    def amplitude_room(self, joint: str):
        """Degrees available above and below the carry pose, or None when the limits are unknown."""
        pair = self.limits.get(joint)
        if pair is None:
            return None
        carry = math.degrees(self.carry[joint])
        return (carry - math.degrees(pair[0]), math.degrees(pair[1]) - carry)

    def amplitudes_for(self, joint: str) -> list:
        """The step list for one joint, filtered by that joint's own limits in each direction.

        A +/-10 deg step needs 10 deg of room on that side, plus the margin kept clear of the
        limit.  Where there is less, the largest step that fits is used, so a limit-restricted
        joint still gets 5 or 3 instead of being dropped from the sweep.  Direction is handled
        separately: `left_shoulder_roll_joint` has 3.5 deg below the carry pose and 171 deg above,
        so it takes the negative steps up to 3 and the positive ones to 10.

        With no limits table at all the cap is 5 deg, which is the conservative choice: an unknown
        limit is not a reason to drive a joint 10 deg into it.  `--load-bearing-deg` adds a further
        cap for hip, knee and ankle, for runs with the robot standing rather than hanging.
        """
        room = self.amplitude_room(joint)
        cap = self.load_bearing_deg if (self.load_bearing_deg is not None
                                       and is_load_bearing(joint)) else None
        kept = []
        for amplitude in self.amplitudes:
            if cap is not None and abs(amplitude) > cap + 1e-9:
                continue
            if room is not None:
                available = room[1] if amplitude > 0 else room[0]
                if abs(amplitude) > available - self.limit_margin_deg + 1e-9:
                    continue
            elif abs(amplitude) > 5.0 + 1e-9:                # limits unknown: stay at 5 or below
                continue
            kept.append(amplitude)
        if kept:
            return kept
        # Nothing fits: the carry pose is already at (or past) a limit, so take the smallest step
        # in the direction with room and let the operator see it in the menu.
        smallest = min(self.amplitudes, key=abs)
        if room is not None:
            up, down = room
            return [smallest if up >= down else -smallest]
        return [smallest]

    def menu_text(self) -> str:
        lines = ["  type the number; `z` is zero, because 0 is the stop key; Enter accepts "
                 "a number that is a prefix of a longer one"]
        group = None
        for number, name in self.menu.items():
            head = joint_group(name)
            if head != group:
                group = head
                lines.append("  %s" % group)
            mark = "  <= selected" if name == self.joint else ""
            amps = self.amplitudes_for(name)
            room = self.amplitude_room(name)
            note = "" if room is None else "   room %+.0f/%+.0f" % (-room[0], room[1])
            lines.append("  %3s  %-26s %s%s%s" % (
                number, name,
                " ".join("%+g" % a for a in amps) + " deg",
                note, mark))
        return "\n".join(lines)

    def take_output(self):
        """Long text (the menu) for the caller to print.  Kept out of the event log."""
        text, self.pending_output = self.pending_output, None
        return text

    def _step_gains(self) -> dict:
        gains = dict(self.gains_step)
        if self.joint and self.joint_kp is not None:
            gains[self.joint] = (self.joint_kp,
                                 self.joint_kd if self.joint_kd is not None
                                 else self.gains_step[self.joint][1])
        return gains

    def _stop_damping(self) -> dict:
        return {n: (0.0, self.stop_kd if self.stop_kd is not None
                    else STOP_DAMPING.get(n, 5.0)) for n in self.carry}

    def _carry_targets(self) -> dict:
        return dict(self.carry)

    # -- keys ------------------------------------------------------------
    def on_key(self, key: str, now: float, measured, speed_deg_s=None) -> str:
        """Apply one keypress.  Returns a one-line message for the operator.

        `measured` is the pose in radians, `speed_deg_s` the tested joint's measured speed.  The
        step may start from a sagged pose: a servo holding a gravity-loaded joint settles below
        its target, and the summary reports that offset instead of refusing the test.  What is
        refused is starting while the joint still moves.
        """
        raw = key
        key = key.lower()
        if raw == "A":
            return self._on_sweep_key(now)
        if key == "0":
            if self.queue or self.sweep_pending:
                self.queue = []
                self.sweep_pending = False
                if self.mode == MODE_DAMPING:
                    return "sweep cancelled, already in damping"
                self.mode = MODE_DAMPING
                self.seq = None
                self.ramp_t0 = None
                self.menu_pending = False
                self.digits = ""
                return "DAMPING: sweep cancelled, stiffness 0, per-joint Kd"
            if self.mode == MODE_DAMPING:
                return "already in damping"
            self.mode = MODE_DAMPING
            self.seq = None
            self.ramp_t0 = None
            self.menu_pending = False
            self.digits = ""
            return "DAMPING: stiffness 0, per-joint Kd, every joint"
        if key == "d":
            if self.mode != MODE_DAMPING:
                return "d only works in damping (the tool is in %s)" % self.mode
            if measured is None or len(measured) < len(self.carry):
                return "refused: no complete measured pose, cannot start the ramp"
            self.ramp_from = dict(measured)
            self.ramp_t0 = now
            self.mode = MODE_DEFAULT
            return "JOINT_DEFAULT: minimum-jerk ramp over %.1f s" % self.ramp_s
        if key == "r":
            # Also from step mode with no sequence running, so a mistyped joint number can be
            # corrected without a trip through damping.
            if self.mode not in (MODE_DEFAULT, MODE_STEP):
                return "r needs joint_default or step mode (the tool is in %s)" % self.mode
            if self.mode == MODE_STEP and self.seq is not None:
                return "refused: a sequence is running; 0 stops it before choosing another joint"
            if self.ramp_t0 is not None and now - self.ramp_t0 < self.ramp_s:
                return "refused: the ramp is still running"
            self.menu_pending = True
            self.digits = ""
            self.pending_output = self.menu_text()
            return ("menu, %d joints: type the number, `z` is zero (0 stops), Enter accepts a "
                    "prefix" % len(self.menu))
        if (key.isdigit() or key == "z") and self.menu_pending \
                and self.mode in (MODE_DEFAULT, MODE_STEP):
            # `z` is zero: `0` stays the stop key in every mode, at every moment, and a joint
            # number that needs a zero is typed with `z` instead.  Safety beats convenience.
            return self._on_digit("0" if key == "z" else key, now)
        if key in ("\r", "\n") and self.menu_pending:
            return self._resolve_digits(now, force=True)
        if key == "a":
            if self.sweep_pending:
                self.sweep_pending = False
            if self.mode != MODE_STEP or self.joint is None:
                return "a only works in step mode (the tool is in %s)" % self.mode
            if self.seq is not None:
                return "ignored: a sequence is running (0 stops it)"
            if measured is None:
                return "refused: no fresh measured pose"
            sag = math.degrees(measured[self.joint] - self.carry[self.joint])
            self._start_sequence(now)
            return ("sequence armed: %d amplitudes, %.1f s each way; waiting for %s to settle "
                    "below %.0f deg/s for %.1f s (baseline now %+.2f deg from the carry pose, a "
                    "static sag that is reported and not corrected)"
                    % (len(self.amp_current), self.settle_s, self.joint,
                       self.ready_max_vel_deg_s, self.arm_still_s, sag))
        if self.mode in (MODE_DEFAULT, MODE_STEP) and not self.menu_pending and key.isdigit():
            return "press r first, then the joint number"
        return "unknown key %r" % key

    # -- menu selection ---------------------------------------------------
    def _on_digit(self, digit: str, now: float) -> str:
        self.digits += digit
        self.digits_t0 = now
        number = int(self.digits)
        candidates = [n for n in self.menu_numbers if str(n).startswith(self.digits)]
        if not candidates:
            self.digits = ""
            self.menu_pending = False
            return "refused: there is no joint %d" % number
        if number in self.menu_numbers and len(candidates) == 1:
            return self._select_joint(number, now)
        # still a prefix of a longer number: 1 can become 10-19, 3 can become 30 or 31
        return "number %s so far (%s); Enter to accept %d" % (
            self.digits, "/".join(str(n) for n in candidates[:4]) +
            ("..." if len(candidates) > 4 else ""), number) if number in self.menu_numbers else \
            "number %s so far" % self.digits

    def _resolve_digits(self, now: float, force: bool = False) -> str:
        if not self.digits:
            self.menu_pending = False
            return "menu closed, nothing selected"
        number = int(self.digits)
        if number in self.menu_numbers:
            return self._select_joint(number, now)
        self.digits = ""
        self.menu_pending = False
        return "refused: there is no joint %d" % number

    def _select_joint(self, number: int, now: float) -> str:
        joint = self.menu[str(number)]
        self.digits = ""
        self.menu_pending = False
        self.queue = []
        if joint not in self.carry:
            return "refused: %s is not in the carry pose" % joint
        self.joint = joint
        self.mode = MODE_STEP
        self.seq = None
        self.amp_current = self.amplitudes_for(joint)
        cap = "" if not is_load_bearing(joint) or self.load_bearing_deg is None \
            else " (load-bearing, capped at %.1f deg)" % self.load_bearing_deg
        return "STEP mode on %s, %d amplitudes %s deg%s; press a to run" % (
            joint, len(self.amp_current),
            " ".join("%+g" % a for a in self.amp_current), cap)

    # -- a sweep over every joint ----------------------------------------
    def sweep_seconds(self) -> float:
        """Rough duration of a sweep over every joint, for the confirmation text."""
        total = 0.0
        for name in self.menu.values():
            settle = self.settle_s
            total += len(self.amplitudes_for(name)) * 2 * settle
            total += self.arm_still_s + 0.7                 # settling before each joint
        return total

    def _on_sweep_key(self, now: float) -> str:
        if self.queue:
            return "sweep already running, %d joint(s) left; 0 stops it" % len(self.queue)
        if self.mode == MODE_STEP and self.seq is not None:
            return "a single sequence is running; 0 stops it before a sweep"
        if self.mode != MODE_DEFAULT:
            return "A only works in joint_default (the tool is in %s); press d first" % self.mode
        if not self.sweep_pending:
            self.sweep_pending = True
            minutes = self.sweep_seconds() / 60.0
            return ("sweep: all %d joints in menu order, %.0f min.  Load-bearing joints use the "
                    "capped amplitudes, everything else the full list.  Press A again to confirm."
                    % (len(self.menu), minutes))
        self.sweep_pending = False
        self.queue = [name for name in self.menu.values()][1:]
        first = next(iter(self.menu.values()))
        self.joint = first
        self.mode = MODE_STEP
        self.amp_current = self.amplitudes_for(first)
        self._start_sequence(now)
        return ("sweep armed: %d joints, %.0f min.  Now on 1/%d %s; each joint waits for stillness "
                "before its first step" % (len(self.menu), self.sweep_seconds() / 60.0,
                                           len(self.menu), first))

    # -- the sequence ----------------------------------------------------
    def _start_sequence(self, now: float) -> None:
        self.amp_current = self.amplitudes_for(self.joint) if self.joint else list(self.amplitudes)
        self.seq = dict(index=0, phase="arming", t0=now, armed_since=None, target=None)

    def tick(self, now: float, speed_deg_s=None) -> str:
        """Advance the sequence, and return a note to print when something changes.

        Phases alternate: "arming" until the joint is still, hold the step target ("to"), hold the
        carry pose again ("back"), then the next amplitude.  After the last "back" the tool returns
        to joint_default by itself.
        """
        if self.digits and self.digit_timeout_s > 0 \
                and now - self.digits_t0 >= self.digit_timeout_s:
            return self._resolve_digits(now)
        if self.seq is None or self.joint is None:
            return ""
        if self.seq["phase"] == "arming":
            still = speed_deg_s is not None and abs(speed_deg_s) <= self.ready_max_vel_deg_s
            if not still:
                self.seq["armed_since"] = None
            elif self.seq["armed_since"] is None:
                self.seq["armed_since"] = now
            elif now - self.seq["armed_since"] >= self.arm_still_s:
                self.seq["phase"] = "to"
                self.seq["t0"] = now
                self.seq["target"] = (self.carry[self.joint]
                                      + math.radians(self.amp_current[0]))
                return "settled: amplitude %+0.2f deg, %d of %d" % (
                    self.amp_current[0], 1, len(self.amp_current))
            if now - self.seq["t0"] > self.arm_timeout_s:
                self.seq = None
                self.mode = MODE_DEFAULT
                dropped = len(self.queue)
                self.queue = []
                return ("aborted: %s did not settle below %.0f deg/s within %.0f s%s"
                        % (self.joint, self.ready_max_vel_deg_s, self.arm_timeout_s,
                           "; sweep dropped, %d joint(s) not run" % dropped if dropped else ""))
            return ""
        if now - self.seq["t0"] < self.settle_s:
            return ""
        if self.seq["phase"] == "to":
            self.seq["phase"] = "back"
            self.seq["t0"] = now
            return "amplitude %d done, returning to the carry pose" % (self.seq["index"] + 1)
        self.seq["index"] += 1
        if self.seq["index"] >= len(self.amp_current):
            self.seq = None
            if self.queue:
                self.joint = self.queue.pop(0)
                self.amp_current = self.amplitudes_for(self.joint)
                self._start_sequence(now)
                done = len(self.menu) - len(self.queue)
                return "joint %d/%d done; next %s (%d amplitudes), waiting for stillness" % (
                    done - 1, len(self.menu), self.joint, len(self.amp_current))
            self.mode = MODE_DEFAULT
            self.ramp_t0 = None
            return "sequence complete, back in joint_default"
        self.seq["phase"] = "to"
        self.seq["t0"] = now
        self.seq["target"] = (self.carry[self.joint]
                              + math.radians(self.amp_current[self.seq["index"]]))
        return "amplitude %+0.2f deg, %d of %d" % (self.amp_current[self.seq["index"]],
                                                   self.seq["index"] + 1, len(self.amp_current))

    # -- what to publish now ---------------------------------------------
    def command(self, now: float, measured) -> dict:
        if self.mode == MODE_DAMPING:
            return dict(mode=MODE_DAMPING, phase="damping", targets=self.carry_targets_placeholder(),
                        gains=self._stop_damping(), joint=None, step_index=0, amplitude=0.0)
        if self.mode == MODE_DEFAULT:
            targets = self._carry_targets()
            phase = "hold"
            if self.ramp_t0 is not None:
                s = (now - self.ramp_t0) / self.ramp_s if self.ramp_s > 0 else 1.0
                if s < 1.0 and self.ramp_from is not None:
                    k = min_jerk(s)
                    targets = {n: self.ramp_from[n] + (self.carry[n] - self.ramp_from[n]) * k
                               for n in self.carry}
                    phase = "ramp"
            return dict(mode=MODE_DEFAULT, phase=phase, targets=targets,
                        gains=self.gains_default, joint=None, step_index=0, amplitude=0.0)
        seq = self.seq
        targets = self._carry_targets()
        if seq is not None and seq["phase"] == "arming":
            return dict(mode=MODE_STEP, phase="arming", targets=targets,
                        gains=self._step_gains(), joint=self.joint, step_index=0, amplitude=0.0)
        if seq is not None and self.joint is not None:
            targets[self.joint] = self.carry[self.joint] if seq["phase"] == "back" \
                else seq["target"]
            index = seq["index"]
            amplitude = self.amp_current[index] if index < len(self.amp_current) else 0.0
            phase = seq["phase"]
        else:
            index, amplitude, phase = 0, 0.0, "waiting"
        return dict(mode=MODE_STEP, phase=phase, targets=targets, gains=self._step_gains(),
                    joint=self.joint, step_index=index + 1 if index < len(self.amp_current) else 0,
                    amplitude=amplitude)

    def carry_targets_placeholder(self) -> dict:
        return dict(self.carry)


def parse_state_output(text: str):
    """(state, status) from the `ros2 service call` text, parsed as launch.sh parses it."""
    state = re.search(r"cur_state='([^']*)'", text)
    status = re.search(r"curr_status=aimdk_msgs\.msg\.SystemStatus\(value=(\d+)\)", text)
    return (state.group(1) if state else None,
            int(status.group(1)) if status else None)


def query_system_state(timeout_s: float = 20.0):
    """(state, status) through the same shell call launch.sh makes.  (None, None) on failure."""
    import subprocess
    try:
        result = subprocess.run(["bash", "-c", QUERY_COMMAND], capture_output=True, text=True,
                                timeout=timeout_s)
    except (subprocess.TimeoutExpired, OSError):
        return None, None
    return parse_state_output(result.stdout + result.stderr)


def migrate_to_develop_mc(timeout_s: float = 180.0) -> bool:
    import subprocess
    try:
        result = subprocess.run(["bash", "-c", MIGRATE_COMMAND], capture_output=True, text=True,
                                timeout=timeout_s)
    except (subprocess.TimeoutExpired, OSError) as exc:
        print("  migration failed: %s" % exc)
        return False
    if result.returncode != 0:
        print("  migration failed (exit %d): %s" % (result.returncode,
                                                    (result.stderr or "").strip()[:400]))
        return False
    return True


class StateMonitor:
    """The periodic state check, on a worker thread, so the control loop never waits.

    WHY THIS EXISTS.  The first version called the same query synchronously inside the control
    loop, every 5 s, with a 3 s deadline.  On run `20260909T033956Z` that left 15 holes of
    3.01-3.05 s in the 20 Hz command log, and every key the operator pressed during one was read
    only after it ended - including the `0` at 503.1044 s, which followed a 3.043 s hole that
    started at 500.06 s.  For those seconds the tool published nothing at all, which is the worst
    possible behaviour for a stop key on a robot with stiffness on.

    The query is launch.sh's own shell command, unchanged, exactly as the gate uses it: the
    in-process rclpy client returned nothing useful and is gone.  It runs in a `Popen`, the thread
    blocks on it, and the loop only ever reads a snapshot.
    """

    def __init__(self, command=QUERY_COMMAND, interval_s=10.0, timeout_s=25.0):
        self.command = command
        self.interval_s = float(interval_s)
        self.timeout_s = float(timeout_s)
        self._lock = threading.Lock()
        self._snapshot = (None, None, 0.0)    # state, status, monotonic time the answer landed
        self._error = None
        self._stop = threading.Event()
        self._proc = None
        self._thread = threading.Thread(target=self._run, name="state-monitor", daemon=True)

    def start(self):
        self._thread.start()
        return self

    def _run(self):
        while not self._stop.is_set():
            text = ""
            try:
                self._proc = subprocess.Popen(["bash", "-c", self.command],
                                              stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
                                              text=True)
            except OSError as exc:                       # bash missing, or a fork failure
                with self._lock:
                    self._error = str(exc)
                self._stop.wait(self.interval_s)
                continue
            try:
                text, _ = self._proc.communicate(timeout=self.timeout_s)
            except subprocess.TimeoutExpired:
                self._proc.kill()
                try:
                    text, _ = self._proc.communicate(timeout=5.0)
                except subprocess.TimeoutExpired:
                    text = ""
            finally:
                self._proc = None
            state, status = parse_state_output(text or "")
            with self._lock:
                self._snapshot = (state, status, time.monotonic())
                self._error = None if (state is not None or status is not None) else "no answer"
            self._stop.wait(self.interval_s)

    def poll(self):
        """Return (state, status, monotonic time).  Never blocks, never raises."""
        with self._lock:
            return self._snapshot

    def error(self):
        with self._lock:
            return self._error

    def close(self):
        self._stop.set()
        proc = self._proc
        if proc is not None and proc.poll() is None:
            try:
                proc.kill()
            except OSError:
                pass
        if self._thread.is_alive():
            self._thread.join(timeout=5.0)


def rclpy_available() -> bool:
    return "rclpy" in sys.modules


def ensure_develop_mc(total_timeout_s: float = 240.0, note=print):
    """Loop launch.sh's gate until the robot is in Develop_MC / IN_READY, or give up.

    Returns (ok, state, status).  The loop exists because the vendor state machine answers IN_MOVE
    while a migration runs: one query would call that a failure, and launch.sh itself re-queries
    after 5 s for the same reason.
    """
    started = time.monotonic()
    attempt = 0
    state = status = None
    while time.monotonic() - started < total_timeout_s:
        attempt += 1
        state, status = query_system_state()
        status_text = (STATUS_NAMES.get(status, str(status)) if status is not None
                       else "unknown")
        if state == REQUIRED_STATE and status == STATUS_IN_READY:
            note("system state %s, status %s (ok after %d query/ies)" % (state, status_text,
                                                                        attempt))
            return True, state, status
        if state is None and status is None:
            note("system state unreachable (query %d): the ros2 service call returned nothing"
                 % attempt)
        elif state == REQUIRED_STATE:
            note("system state %s but status %s: waiting 5 s, as launch.sh does"
                 % (state, status_text))
            time.sleep(5.0)
            continue
        else:
            note("system state %s / %s: migrating to %s (the vendor HAL only applies "
                 "position+kp+kd there)" % (state, status_text, REQUIRED_STATE))
            if not migrate_to_develop_mc():
                time.sleep(2.0)
                continue
            note("migration command returned 0; re-querying")
        time.sleep(2.0)
    return False, state, status


class KeyReader:
    """Non-blocking single-key input, TTY or pipe, restored on exit."""

    def __init__(self):
        import fcntl
        self._fcntl = fcntl
        self._tty = False
        self._saved = None
        self._flags = None
        try:
            if os.isatty(0):
                import termios
                self._termios = termios
                self._saved = termios.tcgetattr(0)
                mode = termios.tcgetattr(0)
                mode[3] &= ~(termios.ECHO | termios.ICANON)
                mode[6][termios.VMIN] = 0
                mode[6][termios.VTIME] = 0
                termios.tcsetattr(0, termios.TCSADRAIN, mode)
                self._tty = True
            self._flags = fcntl.fcntl(0, fcntl.F_GETFL)
            fcntl.fcntl(0, fcntl.F_SETFL, self._flags | os.O_NONBLOCK)
        except (OSError, ValueError):
            self._saved = None

    def poll(self) -> str:
        """Raw bytes from the terminal, or "" when nothing is there yet.

        END OF FILE IS NOT "read returned nothing" ON A TERMINAL.  In non-canonical mode with
        VMIN = 0 a read on a quiet tty returns 0 bytes immediately, so b"" there means "no key
        pressed", which is the normal case between keypresses.  It is only EOF on a pipe or a
        redirect.  A tty that has actually gone away reports EIO.  Getting this wrong on
        2026-11-09 made the tool quit in the first millisecond of a run and leave damping with
        `ended eof`; hence the explicit `_tty` branch.

        EOF is returned as ETX (`\x04`) so the caller can end the run with the damping tail.
        """
        try:
            data = os.read(0, 64)
        except BlockingIOError:
            return ""
        except OSError as exc:
            if getattr(exc, "errno", None) == errno.EIO:
                return "\x04"                 # the pty is gone: a dropped terminal
            return ""
        if not data:
            return "" if self._tty else "\x04"
        return data.decode(errors="ignore")

    def close(self) -> None:
        try:
            if self._flags is not None:
                self._fcntl.fcntl(0, self._fcntl.F_SETFL, self._flags)
            if self._tty and self._saved is not None:
                self._termios.tcsetattr(0, self._termios.TCSADRAIN, self._saved)
        except (OSError, ValueError):
            pass


# ------------------------------------------------------------------ measurement summary


def summarise(states: list, joint: str, windows: list, settle_s: float = 3.0,
              carry_rad: float = 0.0) -> list:
    """Baseline, peak, steady and derived numbers for every step window.

    `windows` is [(index, amplitude_deg, t_to, t_back, t_end)] in the state clock.  A window that
    a stop cut short is skipped rather than reported.
    """
    out = []
    if not states or not joint:
        return out
    key, key_vel = f"pos:{joint}", f"vel:{joint}"
    rows = [r for r in states if key in r]
    if not rows:
        return out
    times = [r.get("t_rel", r["t_mono"]) for r in rows]
    values = [r[key] for r in rows]
    speeds = [abs(r.get(key_vel, 0.0)) for r in rows]
    for index, amplitude_deg, t_to, t_back, t_end in windows:
        before = [v for t, v in zip(times, values) if t_to - 0.3 <= t < t_to]
        hold = [(t, v) for t, v in zip(times, values) if t_to <= t < t_back]
        if not before or len(hold) < 5:
            continue
        # The hold must have run its planned length; a shorter one was cut by a keypress.
        if (hold[-1][0] - hold[0][0]) < 0.9 * settle_s:
            continue
        base = sum(before) / len(before)
        # The commanded step is `amplitude_deg` around the carry pose; the response is measured
        # from the settled baseline, so a static sag cancels instead of being read as a gain error.
        move = math.radians(amplitude_deg)
        target = base + move
        sign = math.copysign(1.0, move) if abs(move) > 0 else 1.0
        peak = max((v for _, v in hold), key=lambda v: sign * (v - base))
        tail = hold[-max(1, len(hold) // 5):]
        steady = sum(v for _, v in tail) / len(tail)
        speed_peak = max((sp for t, sp in zip(times, speeds) if t_to <= t < t_back), default=0.0)
        overshoot = 100.0 * (peak - target) / move if abs(move) > 1e-9 else float("nan")
        travel = sign * (steady - base)
        # Do not divide by a wrong-direction move or one inside the measured baseline noise.
        settled_pct = (100 * max(0.0, sign * (peak - steady)) / travel
                       if travel > max(1e-9, max(before) - min(before)) and move else None)
        rise_ms = float("nan")
        if abs(move) > 1e-9:
            lo, hi = base + 0.1 * move, base + 0.9 * move
            t_lo = next((t for t, v in hold if sign * (v - lo) >= 0.0), None)
            t_hi = next((t for t, v in hold if sign * (v - hi) >= 0.0), None)
            if t_lo is not None and t_hi is not None:
                rise_ms = 1000.0 * (t_hi - t_lo)
        # 63 % rise: the time constant of the closed loop, robust when there is no overshoot
        tau_ms = float("nan")
        if abs(move) > 1e-9:
            t63 = next((t for t, v in hold if sign * (v - (base + 0.632 * move)) >= 0.0), None)
            if t63 is not None:
                tau_ms = 1000.0 * (t63 - t_to)
        out.append(dict(index=index, amplitude_deg=amplitude_deg, t_to=t_to,
                        sag_deg=math.degrees(base - carry_rad),
                        base_deg=math.degrees(base),
                        peak_deg=math.degrees(peak), steady_deg=math.degrees(steady),
                        travel_deg=math.degrees(steady - base), rise_ms=rise_ms, tau63_ms=tau_ms,
                        overshoot_pct=overshoot, overshoot_settled_pct=settled_pct,
                        steady_error_deg=math.degrees(steady - target),
                        peak_speed_deg_s=math.degrees(speed_peak)))
    return out


# ------------------------------------------------------------------ receive path


class StateRows:
    """One thread records rows. The command thread copies four latest group references."""

    def __init__(self, carry):
        self.carry = carry
        self.lock = threading.Lock()
        self.latest = {}
        self.high_stamp = {}
        self.rows = []
        self.counts = dict.fromkeys(GROUPS, 0)
        self.start_s = None
        self.columns = {n: (f"pos:{n}", f"vel:{n}", f"eff:{n}") for n in carry}

    def record(self, group, msg, ros_ns, mono_ns):
        h = msg.header
        stamp = h.stamp.sec * 10**9 + h.stamp.nanosec
        meas = h.meas_stamp.sec * 10**9 + h.meas_stamp.nanosec
        now = ros_ns * 1e-9
        row = dict(group=group, header_stamp_ns=stamp, header_meas_stamp_ns=meas,
                   header_sequence=h.sequence, cb_ros_ns=ros_ns, cb_mono_ns=mono_ns,
                   t_mono=now)  # Legacy field: ROS seconds, not monotonic time.
        joints = {}
        valid = 0 < stamp <= ros_ns and stamp >= self.high_stamp.get(group, 0)
        if valid:
            self.high_stamp[group] = stamp
        for j in msg.joints:
            name = j.name
            if name not in self.columns:
                self.columns[name] = (f"pos:{name}", f"vel:{name}", f"eff:{name}")
            p, v, e = self.columns[name]
            row[p], row[v], row[e] = j.position, j.velocity, j.effort
            if name in self.carry:
                valid &= name not in joints and math.isfinite(j.position) and math.isfinite(j.velocity)
                joints[name] = (j.position, j.velocity)
        with self.lock:
            row['t_rel'] = now - self.start_s if self.start_s is not None else 0.0
            previous = self.latest.get(group)
            # Duplicate source stamps do not extend the monotonic freshness deadline either.
            first_receipt = previous[1] if previous and previous[0] == stamp else mono_ns
            self.latest[group] = (stamp, first_receipt, joints if valid else None)
        self.rows.append(row)
        self.counts[group] += 1

    def snapshot(self, clock_ns, group_of=None):
        with self.lock:
            slots = self.latest.copy()
        ros, mono = clock_ns(), time.monotonic_ns()
        pose, speeds, groups = {}, {}, {}
        for group in GROUPS:
            stamp, received, joints = slots.get(group, (0, 0, None))
            if (not joints or not 0 <= ros - stamp <= MAX_STATE_AGE_NS
                    or not 0 <= mono - received <= MAX_STATE_AGE_NS):
                return None, {}, {}
            for name, (pos, vel) in joints.items():
                if name in pose or (group_of is not None and group_of.get(name) != group):
                    return None, {}, {}
                pose[name], speeds[name], groups[name] = pos, math.degrees(vel), group
        return (pose, speeds, groups) if len(pose) == len(self.carry) else (None, {}, {})


# ------------------------------------------------------------------ run


EDGE_FIELDS = ('group', 'joint', 'phase', 'step_index', 'target', 'kp', 'kd',
               'publish_before_ros_ns', 'publish_after_ros_ns')


def publish_groups(cmd, names_by_group, pubs, clock, Array, Joint, edges, edge=False):
    stamp = clock.now().to_msg()
    for group, names in names_by_group.items():
        msg = Array()
        msg.header.stamp = stamp
        msg.header.meas_stamp = stamp
        tested = None
        for name in names:
            joint = Joint()
            joint.name = name
            joint.position = 0.0 if cmd['mode'] == MODE_DAMPING else float(cmd['targets'][name])
            joint.velocity = joint.effort = 0.0
            joint.stiffness, joint.damping = map(float, cmd['gains'].get(name, (0., 0.)))
            msg.joints.append(joint)
            if edge and name == cmd['joint']:
                tested = joint
        if tested is None:
            pubs[group].publish(msg)
        else:
            before = clock.now().nanoseconds
            pubs[group].publish(msg)
            after = clock.now().nanoseconds
            edges.append(dict(group=group, joint=tested.name, phase=cmd['phase'],
                              step_index=cmd['step_index'], target=tested.position,
                              kp=tested.stiffness, kd=tested.damping,
                              publish_before_ros_ns=before, publish_after_ros_ns=after))


def run(args) -> int:
    config_path = resolve_config(args.config)
    carry = carry_pose_from_config(config_path)
    amplitudes = [float(a) for a in args.amplitudes_deg]
    if any(abs(a) > args.max_step_deg for a in amplitudes):
        raise SystemExit(f"an amplitude exceeds --max-step-deg {args.max_step_deg}")
    limits_source, limits = load_joint_limits(args.limits)
    if limits_source is None:
        print("WARNING: no joint-limit table found, every amplitude is capped at 5 deg")
    else:
        print("joint limits: %d joints from %s" % (len(limits), limits_source))
    planner = Planner(carry, amplitudes, args.ramp_s, args.settle_s, VENDOR_GAINS,
                      joint_kp=args.kp, joint_kd=args.kd, stop_kd=args.damping_kd,
                      ready_max_vel_deg_s=args.ready_max_vel_deg_s,
                      load_bearing_deg=args.load_bearing_deg, limits=limits,
                      limit_margin_deg=args.limit_margin_deg)
    print(f"carry pose: {len(carry)} joints from {config_path}")
    print("menu: %d joints, in the carry pose's order" % len(planner.menu))
    print("joint-state QoS: depth %d (required, keep-last, best-effort) -- a deeper history would "
          "report its own buffer as message age" % require_state_depth(STATE_QOS_DEPTH))
    print('recording requires same-clock HAL headers (20 ms max age); short captures only, '
          'state rows accumulate in RAM')
    print(f"amplitudes: {amplitudes} deg, {args.settle_s:.1f} s each way, "
          f"ramp {args.ramp_s:.1f} s, start in DAMPING")
    if args.check:
        print("keys: 0=damping  d=joint_default(r)  r N=select joint  a=run sequence  "
              "A=every joint  q=quit")
        print(planner.menu_text())
        print("frames: instantaneous target change, then %.1f s of settling" % args.settle_s)
        return 0
    if not args.publish:
        print("dry run: nothing published.  Add --publish to command the robot or the simulator.")
        return 0

    with ExitStack() as cleanup:
        return _record(args, config_path, carry, amplitudes, planner, cleanup)


def _record(args, config_path, carry, amplitudes, planner, cleanup):
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
    from aimdk_msgs.msg import JointCommand, JointCommandArray, JointStateArray

    qos_state = QoSProfile(depth=require_state_depth(STATE_QOS_DEPTH),
                           reliability=ReliabilityPolicy.BEST_EFFORT,
                           history=HistoryPolicy.KEEP_LAST)
    qos_cmd = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                         history=HistoryPolicy.KEEP_LAST, durability=DurabilityPolicy.VOLATILE)
    rclpy.init()
    cleanup.callback(lambda: rclpy.shutdown() if rclpy.ok() else None)
    node = Node("joint_step_test")
    cleanup.callback(node.destroy_node)
    log = node.get_logger()
    clock = node.get_clock()
    def ros_ns():
        return clock.now().nanoseconds

    data = StateRows(carry)
    counts = {"cmd_msgs": 0}

    def on_state(group):
        def handler(msg):
            mono = time.monotonic_ns()
            data.record(group, msg, ros_ns(), mono)
        return handler

    subs = [node.create_subscription(JointStateArray, f"/aima/hal/joint/{g}/state",
                                     on_state(g), qos_state) for g in GROUPS]
    # Check each wrapper's stored profile. This is not a measurement of queue occupancy.
    for group, sub in zip(GROUPS, subs):
        got = sub.qos_profile
        if int(got.depth) != 1 or got.history != HistoryPolicy.KEEP_LAST:
            log.error("subscription %s carries depth %s history %s, not depth 1 keep-last: "
                      "refusing to run.  A deeper history reports its own buffer as age."
                      % (group, got.depth, got.history))
            return 1
    log.info("state QoS verified: depth 1 keep-last on %d subscriptions" % len(subs))
    pubs = {g: node.create_publisher(JointCommandArray, f"/aima/hal/joint/{g}/command", qos_cmd)
            for g in GROUPS}

    executor = SingleThreadedExecutor()
    cleanup.callback(executor.shutdown)
    executor.add_node(node)
    done = threading.Event()
    receive_errors = []
    def receive():
        try:
            while not done.is_set() and rclpy.ok():
                executor.spin_once(timeout_sec=0.1)
        except Exception as exc:
            receive_errors.append(repr(exc))
        finally:
            done.set()

    reader = threading.Thread(target=receive, name="step-state-reader")
    reader.start()
    def stop_reader():
        done.set()
        executor.wake()
        reader.join()
    cleanup.callback(stop_reader)

    deadline = time.monotonic() + args.wait_s
    group_of = {}
    while not done.is_set() and time.monotonic() < deadline:
        _, _, group_of = data.snapshot(ros_ns)
        if group_of:
            break
        done.wait(0.002)
    if not group_of or done.is_set():
        log.error("no complete fresh state (20 ms source and receipt limits); "
                  "check HAL source clock and joint groups: %s" % receive_errors)
        return 1
    names_by_group = {g: [n for n in carry if group_of[n] == g] for g in GROUPS}
    log.info("states fresh for all %d joints" % len(carry))

    # --- system state: ALWAYS make sure we are in Develop_MC -----------------------------
    # The vendor HAL applies position+kp+kd only in Develop_MC / IN_READY.  In any other state
    # (Business included) the vendor motion control owns the joints, so the gains in our message
    # are not what runs them - which is how the first hardware attempt shook the joints.
    gate_state, gate_status = query_system_state()
    state_available = gate_state is not None or gate_status is not None
    if not state_available:
        log.warning("no %s service: not gating the state (the simulator has no state machine)"
                    % STATE_SERVICE)
    else:
        ok, state, status = ensure_develop_mc(
            total_timeout_s=args.state_timeout_s,
            note=lambda text: (log.info(text), print("  " + text)))
        if not ok:
            log.error("could not reach %s / IN_READY within %.0f s (state %s): nothing published"
                      % (REQUIRED_STATE, args.state_timeout_s, state))
            return 1

    if done.is_set() or data.snapshot(ros_ns, group_of)[0] is None:
        log.error('no fresh complete state after mode check: nothing published')
        return 1

    out_dir = args.out or (Path.home() / "data/joint_step" /
                           datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ"))
    out_dir.mkdir(parents=True, exist_ok=True)
    period = 1.0 / args.rate_hz
    with data.lock:
        start_ns = ros_ns()
        t_start = data.start_s = start_ns * 1e-9

    def now_rel() -> float:
        return node.get_clock().now().nanoseconds * 1e-9 - t_start

    last_state_answer = 0.0
    reported_no_answer = False
    events = []                 # (t_rel, mode, text)
    windows = []                # (index, amplitude_deg, t_to, t_back, t_end) in the state clock
    pending_window = None       # (joint, index, amplitude_deg, t_to)
    last_key = None             # (mode, phase, step_index, joint) of the previous tick
    cmd_rows = []
    edges, step_gain_tables = [], []

    def publish(cmd, edge=False) -> None:
        publish_groups(cmd, names_by_group, pubs, clock, JointCommandArray, JointCommand, edges, edge)
        if edge and cmd['phase'] == 'to':
            step_gain_tables.append((len(edges) - 1, {n: cmd['gains'].get(n, (0., 0.))
                                                       for n in carry}))
        counts["cmd_msgs"] += 1

    monitor = StateMonitor(interval_s=args.state_poll_s).start() if state_available else None
    stop = {"flag": False, "by": "quit"}
    if monitor is not None:
        cleanup.callback(monitor.close)
    keys = KeyReader()
    cleanup.callback(keys.close)
    mode_before = planner.mode

    def on_signal(_signum, _frame):
        # A signal is a clean exit: run the damping tail instead of dying with the context open.
        stop["flag"] = True
        stop["by"] = "signal"
    # SIGHUP matters most: a dropped SSH session hangs up the pty, and without this the tool would
    # die with stiffness on and the last target in the firmware.
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        cleanup.callback(signal.signal, sig, signal.signal(sig, on_signal))
    print("running in DAMPING; keys: 0=damping  d=joint_default  r=menu  a=step  A=all joints  "
          "q=quit")
    if args.release_s == 0:
        print('release damping continues until a second stop signal (--release-s 0)')
    ended = "quit"
    try:
        next_tick = time.monotonic()
        last_cmd_row = -1.0
        while not stop["flag"]:
            if done.is_set():
                stop['by'] = 'receiver_failed'
                log.error('state reader stopped: %s' % receive_errors)
                break
            for key in keys.poll():
                if key in ("q", "\x03", "\x04"):
                    stop["flag"] = True
                    stop["by"] = "quit" if key == "q" else (
                        "interrupt" if key == "\x03" else "eof")
                    break
                pose, speeds, _ = data.snapshot(ros_ns, group_of)
                speed = speeds.get(planner.joint)
                text = planner.on_key(key, now_rel(), pose, speed)
                events.append((round(now_rel(), 4), planner.mode, text))
                print("  [%7.2f s] %-13s %s" % (now_rel(), planner.mode, text))
                block = planner.take_output()
                if block:
                    print(block)
            if stop["flag"]:
                break
            pose, speeds, _ = data.snapshot(ros_ns, group_of)
            if planner.mode != MODE_DAMPING and (pose is None or done.is_set()):
                planner.on_key('0', now_rel(), None)
                note = 'state stale or invalid: cancelled to damping; explicit re-arm required'
            else:
                note = planner.tick(now_rel(), speeds.get(planner.joint))
            cmd = planner.command(now_rel(), pose)
            key_now = (cmd['mode'], cmd['phase'], cmd['step_index'], cmd['joint'])
            changed = key_now != last_key
            publish(cmd, edge=changed and cmd['phase'] in ('to', 'back') and cmd['amplitude'] != 0)
            published_rel = now_rel()  # legacy window clock; group brackets live in command_edges.csv
            if note:
                events.append((round(now_rel(), 4), planner.mode, note))
                print("  [%7.2f s] %-13s %s" % (now_rel(), planner.mode, note))
            if planner.mode != mode_before:
                events.append((round(now_rel(), 4), planner.mode, "mode -> %s" % planner.mode))
                mode_before = planner.mode
            # Only a published normal return completes the outward hold. Abort/quit discard it.
            if changed:
                if pending_window is not None:
                    if cmd['phase'] == 'back' and cmd['joint'] == pending_window[0]:
                        windows.append((*pending_window, published_rel, published_rel))
                    pending_window = None
                if cmd["mode"] == MODE_STEP and cmd["phase"] == "to" and cmd["joint"]:
                    # The joint is recorded with the window: the operator moves from joint to
                    # joint in one run, so attributing every window to whichever joint was
                    # selected last reports the wrong numbers for every earlier block.
                    pending_window = (cmd["joint"], cmd["step_index"] - 1, cmd["amplitude"],
                                      published_rel)
                last_key = key_now
            if now_rel() - last_cmd_row >= 0.05:
                last_cmd_row = now_rel()
                joint = cmd["joint"]
                if joint:
                    kp, kd = cmd["gains"][joint]
                    target = cmd["targets"][joint]
                else:
                    kp = kd = target = 0.0
                cmd_rows.append((round(now_rel(), 3), cmd["mode"], cmd["phase"],
                                 joint or "-", target, kp, kd, cmd["amplitude"]))
            if monitor is not None:
                # Read the worker thread's snapshot; it never waits for the answer.  Each ANSWER is
                # acted on once, however old it is, and only when it is DEFINITE: a query that
                # returns nothing is a transport hiccup, not a reason to drop the run.
                state, status, answered = monitor.poll()
                if answered > last_state_answer:
                    last_state_answer = answered
                    definite = (state is not None and status is not None)
                    if not definite:
                        if not reported_no_answer:
                            reported_no_answer = True
                            print("\n  the %s query returns nothing (the operator is still the "
                                  "outer layer); continuing" % STATE_SERVICE)
                    elif state != REQUIRED_STATE or status != STATUS_IN_READY:
                        print("\n*** robot state changed to %s / %s: leaving %s.  Stopping."
                              % (state, STATUS_NAMES.get(status, "unknown"), REQUIRED_STATE))
                        events.append((round(now_rel(), 4), planner.mode,
                                       "robot state %s/%s" % (state, status)))
                        stop["flag"] = True
                        stop["by"] = "state_change"
                        break
            next_tick += period
            sleep_s = next_tick - time.monotonic()
            if sleep_s > 0:
                time.sleep(sleep_s)
            else:
                next_tick = time.monotonic()
    finally:
        # Whatever happened, the last command the firmware keeps is damping.
        ended = stop["by"]
        print("\nleaving the robot in DAMPING for %.1f s" % args.release_s)
        stop["flag"] = False
        end = time.monotonic() + args.release_s
        while (not stop["flag"] and rclpy.ok()
               and (args.release_s <= 0 or time.monotonic() < end)):
            publish(dict(mode=MODE_DAMPING, phase="damping", targets=carry,
                         gains={n: (0.0, args.damping_kd if args.damping_kd is not None
                                    else STOP_DAMPING.get(n, 5.0)) for n in carry},
                         joint=None, step_index=0, amplitude=0.0))
            time.sleep(period)
    cleanup.close()  # Joins the sole state writer before serializing its rows.
    states = data.rows
    # ---- files ---------------------------------------------------------
    fieldnames = sorted({k for row in states for k in row}) if states else ["t_mono"]
    with open(out_dir / "states.csv", "w", newline="") as fh:
        writer = csv.DictWriter(fh, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(states)
    with open(out_dir / "events.csv", "w", newline="") as fh:
        writer = csv.writer(fh)
        writer.writerow(["t_rel", "mode", "text"])
        writer.writerows(events)
    with open(out_dir / "commands.csv", "w", newline="") as fh:
        writer = csv.writer(fh)
        writer.writerow(["t_rel", "mode", "phase", "joint", "target", "kp", "kd", "amplitude_deg"])
        writer.writerows(cmd_rows)
    # An open outward hold never reached its commanded return. Do not summarize it.
    with open(out_dir / 'command_edges.csv', 'w', newline='') as fh:
        writer = csv.DictWriter(fh, fieldnames=EDGE_FIELDS)
        writer.writeheader()
        writer.writerows(edges)
    per_joint = {}
    # The window times stay in the same clock as the state rows: `t_rel`, seconds from the run
    # start.  They were converted to absolute epoch once, and `summarise` then compared them with
    # the relative `t_rel` column that the state rows also carry, so every window fell outside the
    # data and run `20261109T073458Z` reported "no complete step window" after 42 minutes of
    # stepping.  Keep one clock, and keep it relative.
    for joint, index, amplitude_deg, t_to, t_back, t_end in windows:
        per_joint.setdefault(joint, []).append((index, amplitude_deg, t_to, t_back, t_end))
    summary, tested = [], []
    for joint, group in per_joint.items():
        tested.append(joint)
        for row in summarise(states, joint, group, settle_s=args.settle_s,
                             carry_rad=planner.carry.get(joint, 0.0)):
            row["joint"] = joint
            summary.append(row)
    summary.sort(key=lambda r: r["t_to"])
    with open(out_dir / "steps.csv", "w", newline="") as fh:
        if summary:
            fields = ["joint"] + [k for k in summary[0] if k != "joint"]
            writer = csv.DictWriter(fh, fieldnames=fields)
            writer.writeheader()
            writer.writerows(summary)
    common_gains = step_gain_tables[0][1] if step_gain_tables else None
    varying = any(table != common_gains for _, table in step_gain_tables)
    meta = dict(tested_joints=tested,
                created=datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
                config=str(config_path), amplitudes_deg=amplitudes, settle_s=args.settle_s,
                ramp_s=args.ramp_s, rate_hz=args.rate_hz, joint=planner.joint,
                ended=ended, state_msgs=len(states), state_msgs_by_group=data.counts,
                cmd_msgs=counts['cmd_msgs'], run_start_ros_ns=start_ns, max_state_age_ns=MAX_STATE_AGE_NS,
                modes_seen=sorted({e[1] for e in events}),
                state_qos_depth=STATE_QOS_DEPTH,
                step_gains=None if varying else common_gains,
                step_gains_by_edge=dict(step_gain_tables) if varying else {},
                receiver_errors=receive_errors,
                menu=planner.menu,
                load_bearing_deg=args.load_bearing_deg)
    (out_dir / "meta.json").write_text(json.dumps(meta, indent=1) + "\n")
    lines = ["joints %s  amplitudes %s deg  ended %s" % (
        ", ".join(tested) if tested else "-", amplitudes, ended), ""]
    if summary:
        lines.append("joint                      idx  amp(deg)  sag(deg)  peak(deg)  steady(deg)  "
                     "travel(deg)  rise(ms)  tau63(ms)  overshoot_cmd(%)  step_err(deg)  "
                     "peak_speed(deg/s)")
        for row in summary:
            lines.append("%-26s %3d %9.2f %9.3f %10.3f %12.3f %12.3f %9.1f %10.1f %13.1f "
                         "%16.3f %18.2f" % (row["joint"], row["index"] + 1,
                                     row["amplitude_deg"],
                                     row["sag_deg"], row["peak_deg"], row["steady_deg"],
                                     row["travel_deg"], row["rise_ms"], row["tau63_ms"],
                                     row["overshoot_pct"], row["steady_error_deg"],
                                     row["peak_speed_deg_s"]))
    else:
        lines.append("no complete step window was recorded")
    text = "\n".join(lines) + "\n"
    (out_dir / "summary.txt").write_text(text)
    print(text)
    print(f"wrote {out_dir}")
    return int(ended == 'receiver_failed' or bool(receive_errors))


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--config", default="x2_tennis.yaml",
                    help="configuration whose joint_default.pose is the carry pose")
    ap.add_argument("--amplitudes-deg", type=float, nargs="+", default=list(DEFAULT_AMPLITUDES),
                    help="step sizes around the carry pose, in degrees")
    ap.add_argument("--kp", type=float, help="stiffness used in step mode (default: vendor RL)")
    ap.add_argument("--kd", type=float, help="damping used in step mode (default: vendor RL)")
    ap.add_argument("--settle-s", type=float, default=3.0,
                    help="time at each step target and at the return, per amplitude")
    ap.add_argument("--ramp-s", type=float, default=3.0,
                    help="minimum-jerk ramp from damping to the carry pose")
    ap.add_argument("--rate-hz", type=float, default=500.0, help="command publish rate")
    ap.add_argument("--max-step-deg", type=float, default=10.0)
    ap.add_argument("--load-bearing-deg", type=float, default=0.0,
                    help="extra cap on the amplitude magnitude for hip, knee and ankle joints.  "
                         "0 (default) means no extra cap, which is right when the robot hangs; use "
                         "3 with the robot standing, where a 10 deg hip step moves the centre of "
                         "mass about 10 cm")
    ap.add_argument("--limits", type=Path,
                    help="joint-limit JSON; default is joint_limits.json beside this script, the "
                         "controller's own clamp table")
    ap.add_argument("--limit-margin-deg", type=float, default=LIMIT_MARGIN_DEG,
                    help="a step stops this far short of a joint limit")
    ap.add_argument("--ready-max-vel-deg-s", type=float, default=5.0,
                    help="`a` refuses while the selected joint moves faster than this; a static "
                         "sag below the carry pose is normal and is reported, not refused")
    ap.add_argument("--damping-kd", type=float,
                    help="one damping value for every joint in damping mode; default is the "
                         "per-joint vendor stop profile")
    ap.add_argument("--release-s", type=float, default=3.0,
                    help="time to publish damping before exiting; 0 keeps it until Ctrl-C")
    ap.add_argument("--wait-s", type=float, default=10.0, help="joint-state wait before giving up")
    ap.add_argument("--state-poll-s", type=float, default=10.0,
                    help="how often the periodic state check runs, on a worker thread; it never "
                         "blocks the control loop, so a stop key is still handled in <= 2 ms")
    ap.add_argument("--state-timeout-s", type=float, default=240.0,
                    help="how long the Develop_MC gate may retry, migration included; the vendor "
                         "state machine answers IN_MOVE while migrating")
    ap.add_argument("--out", type=Path)
    ap.add_argument("--publish", action="store_true",
                    help="actually publish; without it this is a dry run")
    ap.add_argument("--arm", dest="publish", action="store_true",
                    help="the same flag under its first name (it meant 'arm the outputs')")
    ap.add_argument("--check", action="store_true", help="print the plan and exit")
    args = ap.parse_args()
    if args.rate_hz <= 0:
        raise SystemExit("--rate-hz must be positive")
    if args.settle_s <= 0 or args.ramp_s < 0:
        raise SystemExit("--settle-s must be positive and --ramp-s non-negative")
    return run(args)


if __name__ == "__main__":
    sys.exit(main())
