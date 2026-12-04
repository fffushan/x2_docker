#!/usr/bin/env python3
"""X2 joint command->response latency probe (Ankle-pitch step train).

Purpose
-------
Measure the *forward transport* delay of the joint command path:

    controller publish  ->  ROS 2 / HAL  ->  bus  ->  the driver's control law

The only externally visible effect of that path is the joint's own feedback, so
the probe applies a small, repeatable *step* in the ankle-pitch position target
and the analysis reads the onset of the **measured torque** (the current loop
responds far faster than the joint accelerates, so the torque onset is the
arrival time and the mechanical response does not contaminate it).

This is an *excitation*, not a measurement instrument: every command it sends is
stamped (`header.stamp`) by the same publish call, and the HAL state topics are
stamped too, so the pair is already time-resolvable in a recorded bag.

Safety
------
* Refuses to publish unless the robot reports `Develop_MC` + `IN_READY`
  (the same gate `launch.sh --hardware` applies). `--migrate` attempts the
  migration exactly the way `launch.sh` does.
* Refuses to run while the RL controller is publishing: it is the *sole* owner of
  the four joint command topics. Do not run it with `launch.sh --hardware` up.
* Amplitude is capped (default 0.05 rad) and every pulse returns to the captured
  baseline, so the net displacement is zero.  The robot must be suspended; the
  probe asks for an explicit confirmation.
* All 31 joints are held at the captured baseline pose with the measured native
  standing gains, so nothing goes limp while only the ankle is excited.

This tool only commands; it does not record.  Run the capture alongside it (the
script prints the exact command), then analyse the bag offline.
"""

from __future__ import annotations

import argparse
import json
import os
import shlex
import sys
import time
from pathlib import Path

ROS_PREFIX = "/opt/ros/humble"
PREBUILT_CANDIDATES = (
    "/home/agi/aimdk/src/aimdk_msgs/prebuilt_aarch64",
    "/home/agi/aimdk/extra/x2_rl_deploy/aimdk_msgs/prebuilt_aarch64",
    "/work/x2_references/aimdk-aarch64-artifacts/extra/x2_rl_deploy/aimdk_msgs/prebuilt_x86_64",
    str(Path.home() / "projects/x2_references/aimdk-aarch64-artifacts/extra/x2_rl_deploy/aimdk_msgs/prebuilt_x86_64"),
)

GROUPS = ("leg", "waist", "arm", "head")
GET_SYSTEM_STATE = "/aimdk_5Fmsgs/srv/GetSystemState"
STATUS_NAMES = {
    0: "IN_INITIAL", 1: "IN_READY", 2: "IN_MOVE",
    3: "IN_ROLLBACK", 4: "IN_FALLBACK", 5: "IN_FALLBACK_MOVE",
}

# Measured native stable-stand profile of the real robot (stiffness, damping),
# from config/hardware/x2_native_profile.yaml.  These are the gains the deployed
# controller actually publishes, so the probe excites the same servo loop.
STANDING_GAINS: dict[str, tuple[float, float]] = {
    "left_hip_pitch_joint": (100.0, 4.0), "left_hip_roll_joint": (100.0, 3.0),
    "left_hip_yaw_joint": (100.0, 3.0), "left_knee_joint": (150.0, 5.0),
    "left_ankle_pitch_joint": (40.0, 3.0), "left_ankle_roll_joint": (30.0, 2.0),
    "right_hip_pitch_joint": (100.0, 4.0), "right_hip_roll_joint": (100.0, 3.0),
    "right_hip_yaw_joint": (100.0, 3.0), "right_knee_joint": (150.0, 5.0),
    "right_ankle_pitch_joint": (40.0, 3.0), "right_ankle_roll_joint": (30.0, 2.0),
    "waist_yaw_joint": (40.0, 8.0), "waist_pitch_joint": (40.0, 5.0),
    "waist_roll_joint": (40.0, 5.0),
    "left_shoulder_pitch_joint": (30.0, 1.0), "left_shoulder_roll_joint": (20.0, 1.0),
    "left_shoulder_yaw_joint": (20.0, 1.0), "left_elbow_joint": (50.0, 1.0),
    "left_wrist_yaw_joint": (50.0, 1.0), "left_wrist_pitch_joint": (20.0, 1.0),
    "left_wrist_roll_joint": (20.0, 1.0),
    "right_shoulder_pitch_joint": (30.0, 1.0), "right_shoulder_roll_joint": (20.0, 1.0),
    "right_shoulder_yaw_joint": (20.0, 1.0), "right_elbow_joint": (50.0, 1.0),
    "right_wrist_yaw_joint": (50.0, 1.0), "right_wrist_pitch_joint": (20.0, 1.0),
    "right_wrist_roll_joint": (20.0, 1.0),
    "head_yaw_joint": (3.4, 0.114), "head_pitch_joint": (10.0, 0.8),
}

# Native DAMPING profile of the same robot: stiffness 0, the measured damping.
# Publishing this is exactly the controller's own DAMPING state, i.e. the joints
# become passive (viscously damped, no position hold) and can be moved by hand.
DAMPING_KD: dict[str, float] = {
    "head_pitch_joint": 0.5, "head_yaw_joint": 0.01,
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


# --------------------------------------------------------------------- bootstrap

def _module_available(name: str) -> bool:
  try:
    __import__(name)
    return True
  except Exception:  # noqa: BLE001
    return False


def bootstrap_environment() -> None:
  """Re-exec with ROS 2 + AimDK paths when this interpreter lacks them.

  Same approach as analyze_bag.py / x2_mode_switch.py: only the ROS setup script
  exposes both of this robot's python package layouts, and the AimDK prebuilt
  message package must be prepended for aimdk_msgs.
  """
  if os.environ.get("X2_LATENCY_PROBE_ENV_READY") == "1":
    return
  if _module_available("rclpy") and _module_available("aimdk_msgs"):
    return
  prebuilt = None
  for candidate in (os.environ.get("X2_AIMDK_PREBUILT"), *PREBUILT_CANDIDATES):
    if candidate and Path(candidate).is_dir():
      prebuilt = candidate
      break
  script = shlex.quote(os.path.abspath(__file__))
  arg_line = " ".join(shlex.quote(a) for a in sys.argv[1:])
  env = dict(os.environ)
  env["X2_LATENCY_PROBE_ENV_READY"] = "1"
  setup_bash = f"{ROS_PREFIX}/setup.bash"
  if Path(setup_bash).is_file():
    commands = [f"source {shlex.quote(setup_bash)}"]
    if prebuilt:
      commands += [
        f'export AMENT_PREFIX_PATH="{prebuilt}:${{AMENT_PREFIX_PATH:-}}"',
        f'export LD_LIBRARY_PATH="{prebuilt}/lib:${{LD_LIBRARY_PATH:-}}"',
        f'export PYTHONPATH="{prebuilt}/local/lib/python3.10/dist-packages:${{PYTHONPATH:-}}"',
      ]
    commands.append(f"exec {shlex.quote(sys.executable)} {script} {arg_line}")
    print(f"[probe] re-executing via ROS setup (aimdk prebuilt: {prebuilt})", file=sys.stderr)
    os.execve("/bin/bash", ["/bin/bash", "-c", " && ".join(commands)], env)
  print("error: ROS/AimDK environment not found (no /opt/ros/humble/setup.bash); run this on PC2",
        file=sys.stderr)
  raise SystemExit(2)


# ------------------------------------------------------------------------ state

def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
  p = argparse.ArgumentParser(
    description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
  )
  p.add_argument("--check", action="store_true",
                 help="report robot state/status and exit (read-only)")
  p.add_argument("--migrate", action="store_true",
                 help="migrate to Develop_MC when not already there (like launch.sh)")
  p.add_argument("--joints", default="left_ankle_pitch_joint,right_ankle_pitch_joint",
                 help="comma-separated joints to pulse (symmetric by default)")
  p.add_argument("--amplitude", type=float, default=0.03,
                 help="target step size in rad (default 0.03 = 1.7 deg)")
  p.add_argument("--hold-ms", type=float, default=500.0,
                 help="how long the target stays at +amplitude after the step")
  p.add_argument("--ramp-ms", type=float, default=400.0,
                 help="time to return to baseline; ramped so there is only ONE sharp edge per pulse")
  p.add_argument("--settle-ms", type=float, default=400.0,
                 help="quiet baseline hold before the next step")
  p.add_argument("--pulses", type=int, default=20)
  p.add_argument("--rate-hz", type=float, default=200.0,
                 help="publish rate; the controller uses 500 (default 200 here)")
  p.add_argument("--gain-scale", type=float, default=1.0,
                 help="scale all standing gains (safety knob)")
  p.add_argument("--max-amplitude", type=float, default=0.05,
                 help="hard cap on --amplitude (default 0.05 rad)")
  p.add_argument("--state-timeout-s", type=float, default=10.0)
  p.add_argument("--service-timeout-s", type=float, default=40.0,
                 help="per-attempt GetSystemState budget; DDS discovery on this robot can "
                      "take tens of seconds for the first call")
  p.add_argument("--log", default="", help="JSONL schedule log path")
  p.add_argument("--passive", action="store_true",
                 help="RELEASE MODE: publish the native DAMPING profile (kp=0, native kd) "
                      "on all four groups so the joints go passive. Use this to let go of the "
                      "robot after a run.")
  p.add_argument("--passive-seconds", type=float, default=5.0,
                 help="how long to keep publishing the damping profile")
  p.add_argument("--dry-run", action="store_true", help="plumb everything, publish nothing")
  p.add_argument("--yes", action="store_true", help="skip the suspended confirmation prompt")
  return p.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
  args = parse_args(argv)
  bootstrap_environment()

  import rclpy
  from rclpy.node import Node
  from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
  from aimdk_msgs.msg import JointCommand, JointCommandArray, JointStateArray
  from aimdk_msgs.srv import GetSystemState

  rclpy.init(args=None)
  node = Node("x2_joint_latency_probe")
  node.get_logger().set_level(40)  # suppress FastDDS RTPS warning noise

  def system_state() -> tuple[str | None, int | None, str]:
    """Query GetSystemState, retrying: DDS discovery here can take tens of seconds.

    The response carries ``cur_state`` and ``curr_status`` at the TOP level
    (``GetSystemState_Response(header=..., status=..., message=..., cur_state='Develop_MC',
    curr_status=SystemStatus(value=1))``), not nested under a ``system_state`` field.
    """
    client = node.create_client(GetSystemState, GET_SYSTEM_STATE)
    if not client.wait_for_service(timeout_sec=args.service_timeout_s):
      node.destroy_client(client)
      return None, None, "service never appeared within the budget"
    last = "no response"
    for attempt in range(3):
      future = client.call_async(GetSystemState.Request())
      rclpy.spin_until_future_complete(node, future, timeout_sec=args.service_timeout_s)
      resp = future.result()
      if resp is not None:
        node.destroy_client(client)
        state = getattr(resp, "cur_state", None)
        status = getattr(getattr(resp, "curr_status", None), "value", None)
        if state is None:  # tolerate a nested layout if the firmware ever changes
          nested = getattr(resp, "system_state", None)
          state = getattr(nested, "cur_state", None)
          status = getattr(getattr(nested, "curr_status", None), "value", None)
        return state, status, ""
      last = f"attempt {attempt + 1} timed out"
      time.sleep(1.0)
    node.destroy_client(client)
    return None, None, last

  def report() -> bool:
    state, status, why = system_state()
    name = STATUS_NAMES.get(status, str(status))
    ready = state == "Develop_MC" and status == 1
    if state is None:
      print(f"[probe] robot state: NO ANSWER from {GET_SYSTEM_STATE} ({why})")
      print("[probe] verdict: UNKNOWN - refusing to publish (retry, or raise --service-timeout-s)")
      return False
    print(f"[probe] robot state={state!r} status={status} ({name})")
    print(f"[probe] verdict: {'SAFE for third-party joint commands' if ready else 'NOT safe - Develop_MC + IN_READY required'}")
    return ready

  if args.check:
    ok = report()
    node.destroy_node(); rclpy.shutdown()
    return 0 if ok else 1

  ready = report()
  if not ready and args.migrate:
    print("[probe] migrating to Develop_MC (same command launch.sh uses)...")
    import subprocess
    aimdk_setup = str(Path.home() / "aimdk/install/setup.bash")
    if not Path(aimdk_setup).is_file():
      print(f"[probe] cannot migrate: {aimdk_setup} missing", file=sys.stderr)
      node.destroy_node(); rclpy.shutdown(); return 2
    cmd = (f'set +u; source {shlex.quote(f"{ROS_PREFIX}/setup.bash")} && '
           f'source {shlex.quote(aimdk_setup)} && '
           f'timeout 150 ros2 run py_examples migrate_system_state Develop_MC')
    rc = subprocess.call(["/bin/bash", "-c", cmd], stdout=subprocess.DEVNULL)
    if rc != 0:
      print("[probe] migration command failed", file=sys.stderr)
    for _ in range(30):
      state, status, _ = system_state()
      if state == "Develop_MC" and status == 1:
        break
      time.sleep(1.0)
    ready = report()
  if not ready and not args.dry_run:
    print("[probe] refusing to publish. Re-run with --migrate, or migrate via launch.sh.", file=sys.stderr)
    node.destroy_node(); rclpy.shutdown(); return 2
  if not ready:
    print("[probe] dry run: robot is not Develop_MC+IN_READY, continuing without publishing")

  # ---- safety checks -----------------------------------------------------
  joints = [j.strip() for j in args.joints.split(",") if j.strip()]
  unknown = [j for j in joints if j not in STANDING_GAINS]
  if unknown:
    print(f"[probe] unknown joints: {unknown}", file=sys.stderr)
    node.destroy_node(); rclpy.shutdown(); return 2
  if args.amplitude <= 0 or args.amplitude > args.max_amplitude:
    print(f"[probe] amplitude {args.amplitude} outside (0, {args.max_amplitude}]", file=sys.stderr)
    node.destroy_node(); rclpy.shutdown(); return 2
  print(f"[probe] pulsing {joints} by {args.amplitude:+.4f} rad "
        f"({args.amplitude * 57.2958:+.2f} deg); ankle-pitch kp="
        f"{STANDING_GAINS[joints[0]][0]:.0f} -> torque step ~{STANDING_GAINS[joints[0]][0] * args.amplitude:.2f} Nm")

  # ---- learn the group -> joint mapping and the baseline pose from state --
  latched: dict[str, list[str]] = {}
  baseline: dict[str, float] = {}

  def on_state(group: str):
    def cb(msg: JointStateArray) -> None:
      latched[group] = [j.name for j in msg.joints]
      # Freeze the first pose seen for every joint, across all four groups.
      for j in msg.joints:
        baseline.setdefault(j.name, j.position)
    return cb

  qos_state = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT,
                         history=HistoryPolicy.KEEP_LAST)
  for g in GROUPS:
    node.create_subscription(JointStateArray, f"/aima/hal/joint/{g}/state", on_state(g), qos_state)

  deadline = time.monotonic() + args.state_timeout_s
  while (set(latched) != set(GROUPS) or not baseline) and time.monotonic() < deadline:
    rclpy.spin_once(node, timeout_sec=0.1)
  missing = [g for g in GROUPS if g not in latched]
  if missing or not baseline:
    print(f"[probe] did not receive state for groups {missing or 'baseline pose'}", file=sys.stderr)
    node.destroy_node(); rclpy.shutdown(); return 2
  print(f"[probe] latched state: " + ", ".join(f"{g}={len(latched[g])}" for g in GROUPS))
  gainless = sorted({n for g in GROUPS for n in latched[g]} - set(STANDING_GAINS))
  if gainless:
    print(f"[probe] WARNING: no standing gains for {gainless}; they would publish kp=kd=0 (limp)",
          file=sys.stderr)
  missing_j = [j for j in joints if j not in baseline]
  if missing_j:
    print(f"[probe] state topics did not report {missing_j}", file=sys.stderr)
    node.destroy_node(); rclpy.shutdown(); return 2

  if not args.yes and not args.dry_run:
    print("[probe] CONFIRM: the robot must be SUSPENDED (harness/support) and the area clear,")
    print("[probe]          and the RL controller must NOT be running (this script is the only publisher).")
    if input("[probe] type 'yes' to arm the pulse train: ").strip().lower() != "yes":
      print("[probe] aborted")
      node.destroy_node(); rclpy.shutdown(); return 1

  # ---- publishers --------------------------------------------------------
  qos_cmd = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                       history=HistoryPolicy.KEEP_LAST)
  pubs = {g: node.create_publisher(JointCommandArray, f"/aima/hal/joint/{g}/command", qos_cmd)
          for g in GROUPS}

  log_fh = open(args.log, "w") if args.log else None

  def publish(offset: float, phase: str, passive: bool = False) -> int:
    # One clock read per tick: all four group messages share it, so the pulse
    # instant in the bag and in this log are the same number.
    now = node.get_clock().now()
    stamp_ns = now.nanoseconds
    for g in GROUPS:
      msg = JointCommandArray()
      msg.header.stamp = now.to_msg()
      msg.header.sequence = 0
      for name in latched[g]:
        if passive:
          kp, kd = 0.0, DAMPING_KD.get(name, 0.0)
        else:
          kp, kd = STANDING_GAINS.get(name, (0.0, 0.0))
          kp *= args.gain_scale
          kd *= args.gain_scale
        cmd = JointCommand()
        cmd.name = name
        cmd.position = baseline[name] + (offset if name in joints else 0.0)
        cmd.velocity = 0.0
        cmd.effort = 0.0
        cmd.stiffness = kp
        cmd.damping = kd
        msg.joints.append(cmd)
      pubs[g].publish(msg)
    if log_fh:
      log_fh.write(json.dumps({
        "t_mono_s": time.monotonic(), "stamp_ns": stamp_ns, "phase": phase,
        "offset_rad": offset, "passive": passive, "joints": joints,
      }) + "\n")
      log_fh.flush()
    return stamp_ns

  # ---- pulse train -------------------------------------------------------
  period = 1.0 / args.rate_hz
  up_ticks = max(1, int(round((args.hold_ms / 1000.0) / period)))
  ramp_ticks = max(1, int(round((args.ramp_ms / 1000.0) / period)))
  settle_ticks = max(1, int(round((args.settle_ms / 1000.0) / period)))
  cycle_ms = args.hold_ms + args.ramp_ms + args.settle_ms
  print(f"[probe] schedule: {args.pulses} pulses, one sharp rising edge each. "
        f"hold {args.hold_ms:.0f} ms -> ramp down {args.ramp_ms:.0f} ms -> quiet "
        f"{args.settle_ms:.0f} ms = {cycle_ms:.0f} ms per pulse "
        f"({args.pulses * cycle_ms / 1000.0:.0f} s total) at {args.rate_hz:.0f} Hz")
  print(f"[probe] the return is ramped on purpose: only the rising edge is measured, and a "
        f"second sharp edge would add vibration for no information")

  marks: list[dict] = []
  t_start = time.monotonic()
  ticks = 0
  try:
    if args.passive:
      n_ticks = max(1, int(round(args.passive_seconds / period)))
      print(f"[probe] RELEASE: publishing kp=0 with the native damping profile on all "
            f"{len(DAMPING_KD)} joints for {args.passive_seconds:.0f} s "
            f"({n_ticks} ticks). The joints become passive.")
      print("[probe] the LAST command wins: the HAL keeps this damping profile afterwards.")
      print("[probe] make sure the robot is supported/below before the joints go loose.")
      for _ in range(n_ticks):
        publish(0.0, "passive", passive=True)
        rclpy.spin_once(node, timeout_sec=0); time.sleep(period)
      ticks = n_ticks
    elif not args.dry_run:
      for _ in range(settle_ticks):                    # quiet before pulse 1
        publish(0.0, "settle"); rclpy.spin_once(node, timeout_sec=0); time.sleep(period)
      ticks += settle_ticks
      for i in range(args.pulses):
        first = None
        for _ in range(up_ticks):
          s = publish(args.amplitude, "pulse_up"); first = s if first is None else first
          rclpy.spin_once(node, timeout_sec=0); time.sleep(period)
        ticks += up_ticks
        marks.append({"pulse": i, "up_stamp_ns": first})
        # Ramped return: this is the only other edge and it is deliberately not sharp.
        for k in range(1, ramp_ticks + 1):
          publish(args.amplitude * (1.0 - k / ramp_ticks), "ramp_down")
          rclpy.spin_once(node, timeout_sec=0); time.sleep(period)
        ticks += ramp_ticks
        for _ in range(settle_ticks):
          publish(0.0, "quiet"); rclpy.spin_once(node, timeout_sec=0)
          time.sleep(period)
        ticks += settle_ticks
        if (i + 1) % 5 == 0 or i == args.pulses - 1:
          print(f"[probe] {i + 1}/{args.pulses} pulses done")
    else:
      print("[probe] dry run: latched state and built messages; nothing published")
  except KeyboardInterrupt:
    print("\n[probe] interrupted; commanding baseline hold")
    publish(0.0, "abort_baseline")
  finally:
    if not args.dry_run and not args.passive:
      for _ in range(max(1, int(1.0 / period))):       # 1 s baseline hold, then stop
        publish(0.0, "final_hold"); time.sleep(period)
    if log_fh:
      log_fh.close()
    node.destroy_node()
    rclpy.shutdown()

  elapsed = time.monotonic() - t_start
  print(f"[probe] done: {len(marks)} pulses."
        + (f" effective publish rate {ticks / elapsed:.0f} Hz (requested {args.rate_hz:.0f})."
           if ticks and elapsed > 0 else ""))
  if args.passive:
    print("[probe] joints are now PASSIVE (kp=0, native damping); the HAL keeps this profile.")
  else:
    print("[probe] last command sent is the baseline hold; the HAL keeps it.")
    print("[probe] to let the robot go: re-run with --passive")
  print("[probe] analyse offline: dead_time = (first measured-torque onset) - (up_stamp_ns).")
  return 0


if __name__ == "__main__":
  raise SystemExit(main())
