#!/usr/bin/env python3
"""Exercise the host CLI against synthetic ROS in a disposable private container.

This is not a simulator/controller test.  It copies the built workspace read-only from the
already-running source container, creates one unique ``--network none --ipc private`` container,
starts synthetic HAL publishers there, and invokes the actual host
``analysis/native_capture/x2_sim_capture.sh`` in separate processes for manual mark/stop/info and
quiet duration auto-stop.  Exit 77 means the isolated prerequisites were unavailable.
"""
from __future__ import annotations

import argparse
import json
import os
import shutil
import subprocess
import sys
import tempfile
import time
import uuid
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import x2_sim_capture as capture  # noqa: E402


PUBLISHER = r'''#!/usr/bin/env python3
import json
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from aimdk_msgs.msg import JointCommandArray, JointStateArray
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from std_msgs.msg import String

GATE = Path("/work/x2_docker/late-command-publishers.gate")
READY = Path("/work/x2_docker/late-command-publishers.ready.json")

class Synthetic(Node):
    def __init__(self):
        super().__init__("x2_recorder_synthetic_smoke")
        self.states = {
            g: self.create_publisher(JointStateArray, f"/aima/hal/joint/{g}/state", qos_profile_sensor_data)
            for g in ("leg", "waist", "arm")
        }
        self.commands = {}
        self.imu = self.create_publisher(Imu, "/aima/hal/imu/torso/state", qos_profile_sensor_data)
        self.odom = self.create_publisher(Odometry, "/aima/hal/odom/state", qos_profile_sensor_data)
        self.extra = self.create_publisher(String, "/not_recorded_extra", qos_profile_sensor_data)
        self.create_timer(0.05, self.publish)
        self.create_timer(0.05, self.enable_commands)

    def enable_commands(self):
        if self.commands or not GATE.exists():
            return
        self.commands = {
            g: self.create_publisher(JointCommandArray, f"/aima/hal/joint/{g}/command", qos_profile_sensor_data)
            for g in ("leg", "waist", "arm")
        }
        value = {
            "gate_mtime_ns": GATE.stat().st_mtime_ns,
            "created_wall_ns": time.time_ns(),
            "topics": sorted(self.commands),
        }
        READY.write_text(json.dumps(value, sort_keys=True) + "\n", encoding="utf-8")
        self.get_logger().info("late command publishers enabled")

    def publish(self):
        for pub in self.states.values():
            pub.publish(JointStateArray())
        for pub in self.commands.values():
            pub.publish(JointCommandArray())
        imu = Imu(); imu.orientation.w = 1.0; self.imu.publish(imu)
        odom = Odometry(); odom.pose.pose.orientation.w = 1.0; self.odom.publish(odom)
        extra = String(); extra.data = "must not enter the regex"; self.extra.publish(extra)

def main():
    rclpy.init(); node = Synthetic()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node(); rclpy.shutdown()

if __name__ == "__main__":
    main()
'''


def run(command, *, check=True, timeout=60):
    return subprocess.run(command, check=check, timeout=timeout, text=True, capture_output=True)


def docker_available(docker: str) -> bool:
    try:
        return run([docker, "info"], check=False, timeout=10).returncode == 0
    except (OSError, subprocess.TimeoutExpired):
        return False


def wait_for(predicate, timeout: float, interval: float = 0.1) -> bool:
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return True
        time.sleep(interval)
    return bool(predicate())


def assert_capture(manifest: dict, *, require_rosout: bool = True) -> None:
    assert manifest.get("phase") == "finalized", manifest
    assert manifest.get("finalization", {}).get("clean") is True, manifest
    assert not manifest.get("missing_required_topics"), manifest
    actual = manifest.get("actual_topics", {})
    for item in manifest["required_topics"]:
        name = item["name"]
        assert actual.get(name, {}).get("count", 0) > 0, (name, actual)
    if require_rosout:
        assert actual.get("/rosout", {}).get("count", 0) > 0, actual
    assert "/not_recorded_extra" not in actual, actual
    assert manifest.get("harness_watch", {}).get("samples", 0) > 0, manifest


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--image", default=os.environ.get("X2_SIM_SMOKE_IMAGE", "x2-humble:latest"))
    parser.add_argument("--source-container", default=os.environ.get("X2_SIM_SMOKE_SOURCE_CONTAINER", "x2-humble"))
    parser.add_argument("--docker", default=os.environ.get("X2_SIM_CAPTURE_DOCKER", "docker"))
    parser.add_argument("--evidence-dir", type=Path, required=True)
    parser.add_argument("--duration", type=float, default=3.5, help="manual capture dwell after late publisher gate")
    args = parser.parse_args(argv)
    if args.duration < 2.0:
        parser.error("--duration must leave time for the late command publishers")
    if not docker_available(args.docker):
        print("ROS CLI smoke not run: Docker daemon unavailable", file=sys.stderr)
        return 77
    if run([args.docker, "image", "inspect", args.image], check=False, timeout=15).returncode != 0:
        print(f"ROS CLI smoke not run: local image unavailable: {args.image}", file=sys.stderr)
        return 77
    if run([args.docker, "inspect", args.source_container], check=False, timeout=15).returncode != 0:
        print(f"ROS CLI smoke not run: source container unavailable: {args.source_container}", file=sys.stderr)
        return 77

    name = f"x2-recorder-cli-smoke-{os.getpid()}-{uuid.uuid4().hex[:8]}"
    temp = Path(tempfile.mkdtemp(prefix="x2-recorder-cli-smoke-"))
    ws = temp / "ws/install"
    repo = temp / "repo"
    (repo / "analysis/native_capture").mkdir(parents=True)
    (repo / "logs/sim_capture").mkdir(parents=True)
    shutil.copy2(HERE / "x2_sim_watch.py", repo / "analysis/native_capture/x2_sim_watch.py")
    publisher = repo / "synthetic_publishers.py"
    publisher.write_text(PUBLISHER, encoding="utf-8")
    ws.mkdir(parents=True)
    container_started = False
    result: dict = {
        "container": name,
        "image": args.image,
        "network": "none",
        "ipc": "private",
        "coverage": "real ROS/DDS, actual host shell CLI in separate processes",
    }
    try:
        # Read-only source copy; the persistent x2-humble workspace is not edited.
        run([args.docker, "cp", f"{args.source_container}:/home/dev/ws/install/.", str(ws)], timeout=60)
        if not (ws / "setup.bash").is_file():
            print(f"ROS CLI smoke not run: copied workspace has no {ws / 'setup.bash'}", file=sys.stderr)
            return 77
        run(
            [
                args.docker, "run", "-d", "--name", name,
                "--network", "none", "--ipc", "private",
                "--entrypoint", "sleep",
                "-v", f"{ws}:/home/dev/ws/install:ro",
                "-v", f"{repo}:/work/x2_docker:rw",
                args.image, "infinity",
            ],
            timeout=60,
        )
        container_started = True
        run(
            [
                args.docker, "exec", "--user", "dev", "--workdir", "/work/x2_docker", name,
                "bash", "-lc",
                "source /opt/ros/humble/setup.bash; source /home/dev/ws/install/setup.bash; "
                "export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=187; "
                "nohup python3 /work/x2_docker/synthetic_publishers.py >/tmp/synthetic.log 2>&1 & echo $!",
            ],
            timeout=20,
        )
        # The graph is isolated to this exact container.  This readiness wait is only for the
        # synthetic publisher and does not touch any simulator/controller or shared process.
        graph_cmd = [
            args.docker, "exec", "--user", "dev", "--workdir", "/work/x2_docker", name,
            "bash", "-lc",
            "source /opt/ros/humble/setup.bash; source /home/dev/ws/install/setup.bash; "
            "export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=187; ros2 topic list",
        ]
        assert wait_for(
            lambda: "/aima/hal/joint/leg/state" in run(graph_cmd, check=False, timeout=10).stdout,
            10.0,
        ), "synthetic state publisher did not become visible"

        env = os.environ.copy()
        env.update(
            {
                "X2_SIM_REPO": str(repo),
                "X2_SIM_CAPTURE_ROOT": str(repo / "logs/sim_capture"),
                "X2_CONTAINER": name,
                "X2_SIM_CONTAINER_REPO": "/work/x2_docker",
                "X2_SIM_WORKSPACE_SETUP": "/home/dev/ws/install/setup.bash",
                "X2_SIM_CONTAINER_WORKDIR": "/work/x2_docker",
                "X2_SIM_ROS_LOCALHOST_ONLY": "1",
                "X2_SIM_ROS_DOMAIN_ID": "187",
            }
        )
        cli = HERE / "x2_sim_capture.sh"

        def run_cli(*arguments: str, timeout: float = 60) -> subprocess.CompletedProcess[str]:
            return subprocess.run(
                [str(cli), *arguments], cwd=repo, env=env, text=True,
                capture_output=True, timeout=timeout,
            )

        # Manual lifecycle: separate host processes, quote/space-bearing path and label.
        manual = repo / "logs/sim_capture/manual capture 'quoted'"
        started = run_cli(
            "start", "--out-dir", str(manual), "--label", "CLI label 'quoted'", "--quiet",
        )
        assert started.returncode == 0, (started.returncode, started.stdout, started.stderr)
        assert started.stdout == "", started.stdout
        manifest_start = capture.read_json(manual / "manifest.json")
        conflicting = run_cli(
            "start", "--out-dir", str(repo / "logs/sim_capture/conflicting"), "--label", "conflicting", "--quiet"
        )
        assert conflicting.returncode != 0, conflicting
        assert any(text in (conflicting.stderr + conflicting.stdout).lower() for text in ("already running", "still owned or unverified")), conflicting
        gate = repo / "late-command-publishers.gate"
        gate.write_text("open\n", encoding="utf-8")
        assert wait_for(lambda: (repo / "late-command-publishers.ready.json").is_file(), 10.0), "late publisher did not start"
        late = json.loads((repo / "late-command-publishers.ready.json").read_text())
        recorder_ready_wall_ns = int(manifest_start["readiness"]["recorder_ready_wall_ns"])
        assert late["gate_mtime_ns"] > recorder_ready_wall_ns, (late, manifest_start["readiness"])
        assert late["created_wall_ns"] > recorder_ready_wall_ns, (late, manifest_start["readiness"])
        marked = run_cli("mark", "manual:cli marker", "--quiet")
        assert marked.returncode == 0, (marked.returncode, marked.stdout, marked.stderr)
        assert marked.stdout == "", marked.stdout
        stopped = run_cli("stop", "--dir", str(manual), "--quiet")
        assert stopped.returncode == 0, (stopped.returncode, stopped.stdout, stopped.stderr)
        assert stopped.stdout == "", stopped.stdout
        repeated_stop = run_cli("stop", "--dir", str(manual), "--quiet")
        assert repeated_stop.returncode == 0, (repeated_stop.returncode, repeated_stop.stdout, repeated_stop.stderr)
        assert repeated_stop.stdout == "", repeated_stop.stdout
        info = run_cli("info", str(manual))
        assert info.returncode == 0, (info.returncode, info.stdout, info.stderr)
        manifest_manual = capture.read_json(manual / "manifest.json")
        assert_capture(manifest_manual)
        probe_runner = capture.DockerRunner(
            container=name,
            docker=args.docker,
            container_repo="/work/x2_docker",
            workspace_setup="/home/dev/ws/install/setup.bash",
            user="dev",
            workdir="/work/x2_docker",
            ros_env={"ROS_LOCALHOST_ONLY": "1", "ROS_DOMAIN_ID": "187"},
        )
        manual_owned_states = {
            role: probe_runner.process_state(capture.ProcessIdentity.from_dict(identity))
            for role, identity in manifest_manual.get("processes", {}).items()
            if identity.get("namespace") == "container"
        }
        assert manual_owned_states and all(state == "dead" for state in manual_owned_states.values()), manual_owned_states
        assert any(m.get("message") == "manual:cli marker" for m in manifest_manual.get("markers", [])), manifest_manual
        manual_hashes = {str(p.relative_to(manual / "bag")): capture.sha256_file(p) for p in (manual / "bag").rglob("*") if p.is_file()}
        manual_sizes = capture.file_signatures(manual / "bag")
        time.sleep(0.3)
        assert manual_sizes == capture.file_signatures(manual / "bag"), "manual bag grew after CLI stop"
        assert manual_hashes == {str(p.relative_to(manual / "bag")): capture.sha256_file(p) for p in (manual / "bag").rglob("*") if p.is_file()}

        # Auto lifecycle: separate start process, timer process, quiet finalization.  The
        # command publisher is already live here; the manual capture above proves it appeared
        # only after its gate was created after recorder readiness.
        auto = repo / "logs/sim_capture/auto capture"
        auto_started_at = time.monotonic_ns()
        auto_start = run_cli("start", "--out-dir", str(auto), "--label", "auto label", "--duration", "1.5", "--quiet")
        assert auto_start.returncode == 0, (auto_start.returncode, auto_start.stdout, auto_start.stderr)
        assert auto_start.stdout == "", auto_start.stdout
        assert wait_for(
            lambda: (auto / "manifest.json").is_file()
            and capture.read_json(auto / "manifest.json").get("phase") == "finalized",
            25.0,
        ), "CLI duration auto-stop did not finalize"
        manifest_auto = capture.read_json(auto / "manifest.json")
        assert_capture(manifest_auto)
        auto_owned_states = {
            role: probe_runner.process_state(capture.ProcessIdentity.from_dict(identity))
            for role, identity in manifest_auto.get("processes", {}).items()
            if identity.get("namespace") == "container"
        }
        assert auto_owned_states and all(state == "dead" for state in auto_owned_states.values()), auto_owned_states
        elapsed_ns = manifest_auto["stopped_monotonic_ns"] - manifest_auto["started_monotonic_ns"]
        assert elapsed_ns >= 1.0e9, elapsed_ns
        auto_info = run_cli("info", "--dir", str(auto))
        assert auto_info.returncode == 0, (auto_info.returncode, auto_info.stdout, auto_info.stderr)

        result.update(
            {
                "phase": "finalized",
                "manual_capture": str(manual),
                "manual_info_exit": info.returncode,
                "manual_marker": "manual:cli marker",
                "manual_repeated_stop_exit": repeated_stop.returncode,
                "manual_owned_process_states": manual_owned_states,
                "late_publisher": late,
                "manual_actual_topics": manifest_manual.get("actual_topics"),
                "auto_capture": str(auto),
                "auto_elapsed_s": elapsed_ns / 1e9,
                "auto_actual_topics": manifest_auto.get("actual_topics"),
                "auto_owned_process_states": auto_owned_states,
                "manual_finalization": manifest_manual.get("finalization"),
                "auto_finalization": manifest_auto.get("finalization"),
            }
        )
        print(json.dumps(result, indent=2, sort_keys=True))
        return 0
    except Exception as exc:
        result["phase"] = "failed"
        result["error"] = f"{type(exc).__name__}: {exc}"
        print(json.dumps(result, indent=2, sort_keys=True), file=sys.stderr)
        return 1
    finally:
        if container_started:
            # Exact unique-name cleanup only; no pkill/pattern cleanup and no source-container stop.
            run([args.docker, "rm", "-f", name], check=False, timeout=30)
        args.evidence_dir.mkdir(parents=True, exist_ok=True)
        if repo.exists():
            shutil.copytree(repo, args.evidence_dir / "cli_smoke_capture", dirs_exist_ok=True)
        (args.evidence_dir / "cli_smoke_result.json").write_text(
            json.dumps(result, indent=2, sort_keys=True) + "\n", encoding="utf-8"
        )
        shutil.rmtree(temp, ignore_errors=True)


if __name__ == "__main__":
    raise SystemExit(main())
