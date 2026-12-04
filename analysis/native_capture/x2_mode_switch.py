#!/usr/bin/env python3
"""Operator-run native motion-mode switcher for the X2 (AimDK `SetMcAction`).

Deliberate, one invocation = one deliberate transition, or one explicitly requested
sequence. There is no scheduling, no background loop, no automatic takeover, and no
hidden retry of a refused command: every step prints the full service response, and a
refusal is reported as-is.

Reference: <https://x2-aimdk.agibot.com/zh-cn/latest/Interface/control_mod/modeswitch.html>
(service `/aimdk_5Fmsgs/srv/SetMcAction`; success is `response.status.value == 1`;
`McActionCommand.action_desc` is the field that counts, the numeric `action` is unused
since AimDK v0.8.2). The official example retries the *service call* up to 8 times with a
0.25 s spin because cross-board ROS services drop requests — that transport-level retry is
kept here, but it never re-sends a command that was answered.

Safety (from the vendor docs):
  * only the five documented modes are accepted, by design;
  * mode changes require the robot to be in a safe state, and cross-mode transitions are
    not all valid — a refused edge shows up in the response message;
  * switching into STAND_DEFAULT requires the robot to be standing with both feet on the
    ground; JOINT_DEFAULT is its "stand preparation" step;
  * from v0.8.0 STAND_DEFAULT and LOCOMOTION_DEFAULT are integrated and switch
    internally, so requesting LOCOMOTION_DEFAULT from a stand may land in STAND_DEFAULT.

Usage:
    ./x2_mode_switch.py --status                      # read-only: mode, source, tilt
    ./x2_mode_switch.py damping                       # one transition
    ./x2_mode_switch.py joint --ack                   # torque-bearing mode needs --ack
    ./x2_mode_switch.py --sequence damping,joint,stand,damping --ack
    ./x2_mode_switch.py --dry-run --sequence damping,joint,stand,damping --ack

Needs the same environment as `x2_capture.sh` (ROS 2 Humble + the AimDK message
package), i.e. run it on PC2.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import shlex
import sys
import time
from pathlib import Path

ROS_PREFIX = "/opt/ros/humble"
PREBUILT_CANDIDATES = (
    "/home/agi/aimdk/src/aimdk_msgs/prebuilt_aarch64",
    "/work/x2_references/aimdk-aarch64-artifacts/extra/x2_rl_deploy/aimdk_msgs/prebuilt_x86_64",
    str(Path.home() / "projects/x2_references/aimdk-aarch64-artifacts/extra/x2_rl_deploy/aimdk_msgs/prebuilt_x86_64"),
)


def _module_available(name: str) -> bool:
    try:
        __import__(name)
        return True
    except Exception:  # noqa: BLE001 - any import failure means "not usable here"
        return False


def bootstrap_environment() -> None:
    """Re-exec with ROS + AimDK paths when this interpreter lacks them.

    Same approach as analyze_bag.py: source the ROS setup script (it is the only thing that
    exposes both of this robot's python package layouts) and prepend the AimDK prebuilt
    message package, then exec this script again.
    """
    if os.environ.get("X2_MODE_SWITCH_ENV_READY") == "1":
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
    env["X2_MODE_SWITCH_ENV_READY"] = "1"

    setup_bash = f"{ROS_PREFIX}/setup.bash"
    if Path(setup_bash).is_file():
        # ROS's setup.bash is not nounset-safe; no `set -u` here.
        commands = [f"source {shlex.quote(setup_bash)}"]
        if prebuilt:
            commands += [
                f'export AMENT_PREFIX_PATH="{prebuilt}:${{AMENT_PREFIX_PATH:-}}"',
                f'export LD_LIBRARY_PATH="{prebuilt}/lib:${{LD_LIBRARY_PATH:-}}"',
                f'export PYTHONPATH="{prebuilt}/local/lib/python3.10/dist-packages:${{PYTHONPATH:-}}"',
            ]
        commands.append(f"exec {shlex.quote(sys.executable)} {script} {arg_line}")
        print(f"[mode switch] re-executing via ROS setup (aimdk prebuilt: {prebuilt})", file=sys.stderr)
        os.execve("/bin/bash", ["/bin/bash", "-c", " && ".join(commands)], env)

    print("error: ROS/AimDK environment not found (no /opt/ros/humble/setup.bash); run this on PC2",
          file=sys.stderr)
    return

SET_MC_ACTION = "/aimdk_5Fmsgs/srv/SetMcAction"
GET_MC_ACTION = "/aimdk_5Fmsgs/srv/GetMcAction"
GET_SYSTEM_STATE = "/aimdk_5Fmsgs/srv/GetSystemState"
GET_INPUT_SOURCE = "/aimdk_5Fmsgs/srv/GetCurrentInputSource"
IMU_TOPIC = "/aima/hal/imu/torso/state"

# The five modes documented in the interface page. Anything else is deliberately not
# offered: the vendor documentation forbids setting modes it does not list.
MODES = {
    "PASSIVE_DEFAULT": ("PD", "zero torque, joints free (startup, maintenance, soft e-stop)"),
    "DAMPING_DEFAULT": ("DD", "joints have damping (safe to move)"),
    "JOINT_DEFAULT": ("JD", "position-control stand (precise joint position control)"),
    "STAND_DEFAULT": ("SD", "stable stand, actively balancing (walk/action ready)"),
    "LOCOMOTION_DEFAULT": ("LD", "walk/run (v0.8.0+: integrated with stable stand)"),
}
ABBR = {abbr: name for name, (abbr, _desc) in MODES.items()}
# Friendly aliases so a sequence can read like the operator talks: damping,joint,stand,...
ALIASES = {
    "PASSIVE": "PASSIVE_DEFAULT",
    "DAMPING": "DAMPING_DEFAULT",
    "JOINT": "JOINT_DEFAULT",
    "STAND": "STAND_DEFAULT",
    "STANDING": "STAND_DEFAULT",
    "LOCOMOTION": "LOCOMOTION_DEFAULT",
}
# Modes that make the robot bear load — require an explicit acknowledgement.
NEEDS_ACK = {"JOINT_DEFAULT", "STAND_DEFAULT", "LOCOMOTION_DEFAULT"}
# Modes that one may request as the "safe return" after an aborted sequence.
SAFE_MODE = "DAMPING_DEFAULT"


def resolve(token: str) -> str:
    """Accept a full mode name or its two-letter abbreviation."""
    token = token.strip().upper()
    if token in MODES:
        return token
    if token in ABBR:
        return ABBR[token]
    if token in ALIASES:
        return ALIASES[token]
    raise ValueError(
        f"unknown mode {token!r}; known: {', '.join(ALIASES)} / {', '.join(ABBR)} / {', '.join(MODES)}"
    )


def tilt_deg_from_quat(q) -> float:
    """Angle between the body z axis and world z, from a body-orientation quaternion."""
    w, x, y, z = q.x, q.y, q.z, q.w
    norm = math.sqrt(w * w + x * x + y * y + z * z)
    if norm < 0.5:
        return float("nan")
    w, x, y, z = w / norm, x / norm, y / norm, z / norm
    r22 = 1.0 - 2.0 * (x * x + y * y)
    return math.degrees(math.acos(max(-1.0, min(1.0, r22))))


class Switcher:
    def __init__(self, source: str, attempts: int, attempt_timeout: float,
                 settle_timeout: float, log_path: str | None, dry_run: bool):
        import rclpy
        try:
            from aimdk_msgs.srv import GetCurrentInputSource, GetMcAction, GetSystemState, SetMcAction
        except ImportError:
            raise SystemExit(
                "error: aimdk_msgs is not importable — point AMENT_PREFIX_PATH/LD_LIBRARY_PATH/"
                "PYTHONPATH at the AimDK prebuilt package (analysis/native_capture/README.md)"
            )
        from rclpy.node import Node

        self.rclpy = rclpy
        self.node = Node("x2_mode_switch")
        self.SetMcAction = SetMcAction
        self.set_client = self.node.create_client(SetMcAction, SET_MC_ACTION)
        self.get_client = self.node.create_client(GetMcAction, GET_MC_ACTION)
        self.state_client = self.node.create_client(GetSystemState, GET_SYSTEM_STATE)
        self.source_client = self.node.create_client(GetCurrentInputSource, GET_INPUT_SOURCE)
        self.source = source
        self.attempts = attempts
        self.attempt_timeout = attempt_timeout
        self.settle_timeout = settle_timeout
        self.dry_run = dry_run
        self.log_path = Path(log_path) if log_path else None
        self.records: list[dict] = []

    # --- plumbing ---------------------------------------------------------------
    def log(self, record: dict) -> None:
        record["t"] = time.time()
        self.records.append(record)
        if self.log_path:
            with self.log_path.open("a") as fh:
                fh.write(json.dumps(record) + "\n")

    def wait_for(self, client, name: str, timeout: float = 10.0) -> bool:
        if client.wait_for_service(timeout_sec=timeout):
            return True
        print(f"error: service {name} is not available", file=sys.stderr)
        return False

    def call(self, client, request, attempts: int | None = None) -> object | None:
        """Call with the official transport-level retry; never called twice after an answer."""
        from aimdk_msgs.msg import RequestHeader

        attempts = attempts or self.attempts
        for i in range(1, attempts + 1):
            # Stamp the request header freshly on every attempt.
            if hasattr(request, "header") and isinstance(request.header, RequestHeader):
                request.header.stamp = self.node.get_clock().now().to_msg()
            elif hasattr(request, "request") and hasattr(request.request, "header"):
                request.request.header.stamp = self.node.get_clock().now().to_msg()
            future = client.call_async(request)
            self.rclpy.spin_until_future_complete(self.node, future, timeout_sec=self.attempt_timeout)
            if future.done():
                try:
                    return future.result()
                except Exception as exc:  # noqa: BLE001 - report, do not retry blindly
                    print(f"  service call raised: {exc}", file=sys.stderr)
            else:
                future.cancel()
            if i < attempts:
                print(f"  no reply, retrying the call [{i}/{attempts - 1}]")
        return None

    # --- queries ----------------------------------------------------------------
    def current_action(self) -> tuple[str | None, int | None]:
        from aimdk_msgs.srv import GetMcAction

        response = self.call(self.get_client, GetMcAction.Request(), attempts=3)
        if response is None:
            return None, None
        return response.info.action_desc, response.info.status.value

    def status(self) -> dict:
        from aimdk_msgs.srv import GetCurrentInputSource, GetSystemState

        out: dict = {}
        state = self.call(self.state_client, GetSystemState.Request(), attempts=3)
        if state is not None:
            out["system_state"] = state.cur_state
            out["system_status"] = state.curr_status.value
        desc, action_status = self.current_action()
        out["action_desc"], out["action_status"] = desc, action_status
        source = self.call(self.source_client, GetCurrentInputSource.Request(), attempts=3)
        if source is not None:
            out["input_source"] = {
                "name": source.input_source.name,
                "priority": source.input_source.priority,
                "timeout_ms": source.input_source.timeout,
            }
        out["tilt_deg"] = self.tilt()
        common = self.mc_common_state()
        if common is not None:
            out["mc_common_state"] = common
        return out

    def mc_common_state(self, wait_s: float = 4.0) -> dict | None:
        """MC's own status message (posture-adjacent fields) — best effort, robot-side only.

        `/aima/mc/common/state` publishes best-effort and its message type is not in the
        reduced x86 message package, so this degrades to None rather than failing.
        """
        try:
            from aimdk_msgs.msg import McCommonState
            from rclpy.qos import qos_profile_sensor_data
        except ImportError:
            return None
        got: list = []
        sub = self.node.create_subscription(
            McCommonState, "/aima/mc/common/state", lambda m: got.append(m), qos_profile_sensor_data
        )
        deadline = time.time() + wait_s
        while not got and time.time() < deadline:
            self.rclpy.spin_once(self.node, timeout_sec=0.2)
        self.node.destroy_subscription(sub)
        if not got:
            return None
        msg = got[-1]
        return {
            "fsm_state_current": msg.fsm_state.current_state,
            "body_status": msg.body_status.value,
            "motion": msg.motion_status.motion,
            "player_state": msg.motion_status.player_state.value,
            "squat_enable": msg.servo_status.squat_enable,
            "squat_limit": msg.servo_status.squat_limit,
        }

    def tilt(self, wait_s: float = 3.0) -> float | None:
        """Best-effort torso tilt from the IMU, for a pre-flight sanity read."""
        try:
            from rclpy.qos import qos_profile_sensor_data
            from sensor_msgs.msg import Imu
        except ImportError:
            return None
        latest: list[float] = []

        def on_imu(msg) -> None:
            latest.append(tilt_deg_from_quat(msg.orientation))

        # The HAL IMU publishes best-effort; a reliable subscriber would get no messages.
        sub = self.node.create_subscription(Imu, IMU_TOPIC, on_imu, qos_profile_sensor_data)
        deadline = time.time() + wait_s
        while not latest and time.time() < deadline:
            self.rclpy.spin_once(self.node, timeout_sec=0.2)
        self.node.destroy_subscription(sub)
        return latest[0] if latest else None

    # --- the actual switch ------------------------------------------------------
    def set_mode(self, target: str, index: int | None = None, total: int | None = None) -> bool:
        from aimdk_msgs.msg import McActionCommand

        label = f"[{index}/{total}] " if index else ""
        before, before_status = self.current_action()
        print(f"\n{label}{before} (status {before_status}) -> {target}")
        if target in NEEDS_ACK:
            print("  note: this mode makes the robot bear load; the docs require a safe state")
            if target == "STAND_DEFAULT":
                print("  note: STAND_DEFAULT requires the robot standing with both feet on the ground")

        if self.dry_run:
            print(f"  dry run: would call SetMcAction(source={self.source!r}, action_desc={target!r})")
            self.log({"event": "dry_run", "target": target, "before": before})
            return True

        request = self.SetMcAction.Request()
        request.source = self.source
        command = McActionCommand()
        command.action_desc = target
        request.command = command

        response = self.call(self.set_client, request)
        if response is None:
            print("  FAILED: no response from SetMcAction after all attempts")
            self.log({"event": "no_response", "target": target})
            return False

        status_value = response.response.status.value
        message = response.response.message
        print(f"  response: status={status_value} code={response.response.header.code} message={message!r}")
        self.log({"event": "set", "target": target, "status": status_value,
                  "message": message, "before": before})
        if status_value != 1:
            print("  FAILED: the controller refused the transition (not retried)")
            return False

        return self.wait_settled(target, before)

    def wait_settled(self, target: str, before: str | None) -> bool:
        deadline = time.time() + self.settle_timeout
        last: tuple[str | None, int | None] = (None, None)
        while time.time() < deadline:
            desc, action_status = self.current_action()
            if (desc, action_status) != last:
                print(f"  now: {desc} (status {action_status})")
                last = (desc, action_status)
            if action_status == 100 and desc == target:
                print(f"  OK: {target} running")
                self.log({"event": "settled", "target": target, "mode": desc})
                return True
            # v0.8.0+: stand and locomotion are integrated, so this is a success too.
            if (target == "LOCOMOTION_DEFAULT" and action_status == 100
                    and desc == "STAND_DEFAULT"):
                print("  OK: requested LOCOMOTION_DEFAULT; controller reports STAND_DEFAULT"
                      " (integrated stand/locomotion, per the docs)")
                self.log({"event": "settled", "target": target, "mode": desc, "integrated": True})
                return True
            time.sleep(0.5)
        print(f"  FAILED: the request was accepted but never settled on {target}"
              f" (last seen {last[0]} status {last[1]})")
        self.log({"event": "settle_timeout", "target": target, "last": last})
        return False


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    ap = argparse.ArgumentParser(
        description="Operator-run X2 native motion-mode switch (SetMcAction)",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="modes: " + "  ".join(f"{abbr}={name}" for name, (abbr, _d) in MODES.items()),
    )
    ap.add_argument("target", nargs="?", help="single mode name or abbreviation")
    ap.add_argument("--sequence", help="comma-separated modes, e.g. damping,joint,stand,damping")
    ap.add_argument("--status", action="store_true", help="print state and exit (read-only)")
    ap.add_argument("--ack", action="store_true",
                    help="acknowledge that a torque-bearing mode will be commanded")
    ap.add_argument("--source", default="node",
                    help="input-source name sent with the request (default: node, as in the "
                         "official example; rc=PS5 80, vr 70, app_proxy 60)")
    ap.add_argument("--attempts", type=int, default=8, help="transport-level call attempts (default 8)")
    ap.add_argument("--attempt-timeout", type=float, default=0.5)
    ap.add_argument("--settle-timeout", type=float, default=12.0,
                    help="seconds to wait for the requested mode to report running")
    ap.add_argument("--pause", type=float, default=3.0, help="seconds between sequence steps")
    ap.add_argument("--safe-return", dest="safe_return", action="store_true", default=True,
                    help="after an aborted sequence, command DAMPING_DEFAULT (default)")
    ap.add_argument("--no-safe-return", dest="safe_return", action="store_false")
    ap.add_argument("--dry-run", action="store_true", help="print the calls without sending them")
    ap.add_argument("--log", help="append JSONL evidence to this file")
    return ap.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    args = parse_args(argv)
    bootstrap_environment()
    if not args.target and not args.sequence and not args.status:
        print("error: give a target mode, --sequence, or --status", file=sys.stderr)
        return 2

    targets: list[str] = []
    try:
        if args.target:
            targets.append(resolve(args.target))
        if args.sequence:
            targets.extend(resolve(t) for t in args.sequence.split(",") if t.strip())
    except ValueError as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 2

    needs_ack = [t for t in targets if t in NEEDS_ACK]
    if needs_ack and not args.ack:
        print("refusing to command " + ", ".join(needs_ack) + " without --ack.", file=sys.stderr)
        print("  The robot must be upright with both feet on the ground for these modes, and a", file=sys.stderr)
        print("  harness/spotter should be in place.  Re-run with --ack once that is true.", file=sys.stderr)
        return 2

    try:
        import rclpy
    except ImportError:
        print("error: rclpy is not importable here — this tool runs on PC2, with ROS 2 Humble and "
              "the AimDK message package on the environment (see analysis/native_capture/README.md)",
              file=sys.stderr)
        return 1

    rclpy.init()
    switcher = Switcher(args.source, args.attempts, args.attempt_timeout,
                        args.settle_timeout, args.log, args.dry_run)
    exit_code = 0
    try:
        if not switcher.wait_for(switcher.set_client, SET_MC_ACTION):
            return 1

        status = switcher.status()
        print("current state:")
        for key, value in status.items():
            print(f"  {key}: {value}")
        tilt = status.get("tilt_deg")
        if isinstance(tilt, float) and not math.isnan(tilt) and tilt > 20.0:
            print(f"  WARNING: torso tilt {tilt:.1f}° from upright — the docs require a safe,"
                  " standing robot before JOINT_DEFAULT/STAND_DEFAULT")
        if args.status and not targets:
            switcher.log({"event": "status", "status": status})
            return 0

        results: list[tuple[str, bool]] = []
        for i, target in enumerate(targets, start=1):
            ok = switcher.set_mode(target, i, len(targets))
            results.append((target, ok))
            if not ok:
                exit_code = 1
                print("\nsequence aborted at step "
                      f"{i} ({target}); the controller's own message above says why")
                break
            if i < len(targets):
                time.sleep(args.pause)

        print("\nsummary:")
        for target, ok in results:
            print(f"  {'OK    ' if ok else 'FAILED'}  {target}")
        final, final_status = switcher.current_action()
        print(f"  current mode: {final} (status {final_status})")

        if exit_code and args.safe_return and not args.dry_run:
            print(f"\nreturning to {SAFE_MODE} after the abort")
            switcher.set_mode(SAFE_MODE)
    finally:
        switcher.node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return exit_code


if __name__ == "__main__":
    sys.exit(main())
