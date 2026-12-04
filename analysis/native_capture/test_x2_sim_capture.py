#!/usr/bin/env python3
"""Offline regression tests for the simulation capture lifecycle.

Run directly with ``python3 analysis/native_capture/test_x2_sim_capture.py``.  These tests use a
runner that starts real Python processes with real signal handlers, so they exercise ownership,
rollback and finalization without ROS, Docker, a simulator or a controller.
"""
from __future__ import annotations

import hashlib
import io
import json
import os
import shutil
import signal
import subprocess
import sys
import tempfile
import time
import unittest
from contextlib import redirect_stderr
from pathlib import Path
from unittest.mock import patch

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import x2_sim_capture as capture  # noqa: E402


class FakeRunner:
    """A local, isolated runner implementing the lifecycle adapter.

    The recorder process and watcher process are genuine children.  The recorder handles SIGINT
    in Python, unlike a shell trap inheriting an ignored SIGINT disposition.  Bag info is the
    same topic-table shape emitted by Humble ros2 bag info; tests deliberately vary its counts.
    """

    def __init__(self, repo: Path, *, missing_topic: str | None = None) -> None:
        self.container_repo = str(repo)
        self.repo = repo
        self.missing_topic = missing_topic
        self.processes: list[subprocess.Popen] = []
        self.markers: list[str] = []
        self.record_args: list[str] = []
        self.required_topics = dict(capture.DEFAULT_TOPIC_TYPES)
        self.topics = []  # all required publishers are delayed at start in this regression.
        self.fail_after_watcher = False
        self.marker_failure = False

    def check_environment(self, type_names):
        return {
            "container": "fake-isolated",
            "container_id": "fake-container-1",
            "workspace_setup": "/fake/ws/install/setup.bash",
            "ros_distro": "humble",
            "rmw": "rmw_cyclonedds_cpp",
            "types": {name: {"ok": True} for name in set(type_names)},
        }

    def topic_snapshot(self):
        return list(self.topics)

    def topic_types(self, topics):
        return {topic: capture.DEFAULT_TOPIC_TYPES[topic] for topic in topics}

    @staticmethod
    def _identity(pid_file: Path) -> dict:
        start = capture._proc_starttime(os.getpid())
        # The child writes its own starttime; this fallback only documents an impossible state.
        return {"pid": os.getpid(), "starttime": start}

    def start_recorder(self, *, pid_file, output, log_file, regex, compressed):
        self.record_args = [
            "ros2",
            "bag",
            "record",
            "--regex",
            regex,
            "--include-unpublished-topics",
            "--polling-interval",
            "100",
            "--storage",
            "sqlite3",
            "--output",
            output,
        ]
        if compressed:
            self.record_args += ["--compression-mode", "file", "--compression-format", "zstd"]
        bag = Path(output)
        bag.mkdir(parents=True, exist_ok=True)
        (bag / "bag_0.db3").touch()
        (bag / "metadata.yaml").write_text("rosbag2_bagfile_information:\n  storage_identifier: sqlite3\n")
        code = r'''
import json, os, signal, sys, time
from pathlib import Path
fake_recorder = "fake_recorder"
fake_expected = "ros2 bag record"
pid_file, log_file = Path(sys.argv[1]), Path(sys.argv[2])
running = True
def stop(_sig, _frame):
    global running
    running = False
signal.signal(signal.SIGINT, stop)
signal.signal(signal.SIGTERM, stop)
text = Path(f"/proc/{os.getpid()}/stat").read_text(); _comm, rest = text.rsplit(") ", 1)
start = int(rest.split()[19])
pid_file.parent.mkdir(parents=True, exist_ok=True)
tmp = pid_file.with_name("." + pid_file.name + ".tmp")
tmp.write_text(json.dumps({"pid": os.getpid(), "starttime": start}))
os.replace(tmp, pid_file)
while running:
    time.sleep(0.02)
'''
        process = subprocess.Popen([sys.executable, "-c", code, str(pid_file), str(log_file)])
        self.processes.append(process)
        return self.record_args

    def start_watcher(self, *, pid_file, output, log_file, state_path, script, capture_id):
        log_handle = Path(log_file).open("ab")
        try:
            process = subprocess.Popen(
                [
                    sys.executable,
                    script,
                    "--pid-file",
                    pid_file,
                    "--state-path",
                    state_path,
                    "--output",
                    output,
                    "--capture-id",
                    capture_id,
                    "--interval",
                    "0.05",
                ],
                stdout=log_handle,
                stderr=subprocess.STDOUT,
            )
        finally:
            log_handle.close()
        self.processes.append(process)
        if self.fail_after_watcher:
            raise RuntimeError("injected failure after watcher detached")

    def read_identity(self, path: Path, *, role, expected):
        value = capture.read_json(path)
        return capture.ProcessIdentity(
            namespace="container",
            pid=int(value["pid"]),
            starttime=int(value["starttime"]),
            expected=("ros2 bag record" if role == "recorder" else "x2_sim_watch.py"),
            role=role,
            container_id="fake-container-1",
        )

    def process_state(self, identity):
        return capture._host_process_state(
            capture.ProcessIdentity(
                namespace="host",
                pid=identity.pid,
                starttime=identity.starttime,
                expected=identity.expected,
                role=identity.role,
                container_id=identity.container_id,
            )
        )

    def signal_process(self, identity, sig):
        os.kill(identity.pid, sig)

    def publish_marker(self, message):
        self.markers.append(message)
        return not self.marker_failure

    def bag_info(self, bag_path):
        lines = []
        for topic in capture.DEFAULT_REQUIRED_TOPICS:
            if topic == self.missing_topic:
                continue
            type_name = capture.DEFAULT_TOPIC_TYPES[topic]
            lines.append(f"Topic: {topic} | Type: {type_name} | Count: 3 | Serialization Format: cdr")
        # Head and common are optional in the default real contract.  This extra in-regex topic
        # exercises the inventory path without making it required.
        lines.append(
            "Topic: /aima/hal/joint/head/state | Type: aimdk_msgs/msg/JointStateArray | Count: 2 | Serialization Format: cdr"
        )
        return 0, "\n".join(lines) + "\n"

    def trace_snapshot(self, source):
        path = Path(source)
        if not path.exists():
            return {"exists": False, "kind": "missing", "files": {}}
        files = [path] if path.is_file() else sorted(p for p in path.rglob("*") if p.is_file())
        root = path.parent if path.is_file() else path
        result = {}
        for item in files:
            result[str(item.relative_to(root))] = {
                "bytes": item.stat().st_size,
                "mtime_ns": item.stat().st_mtime_ns,
                "sha256": hashlib.sha256(item.read_bytes()).hexdigest(),
            }
        return {"exists": True, "kind": "file" if path.is_file() else "directory", "files": result}

    def copy_trace(self, source, destination):
        src, dst = Path(source), Path(destination)
        dst.mkdir(parents=True, exist_ok=True)
        if src.is_file():
            shutil.copy2(src, dst / src.name)
            return {"copied": [src.name]}
        if src.is_dir():
            copied = []
            for item in sorted(p for p in src.rglob("*") if p.is_file()):
                rel = item.relative_to(src)
                (dst / rel).parent.mkdir(parents=True, exist_ok=True)
                shutil.copy2(item, dst / rel)
                copied.append(str(rel))
            return {"copied": copied}
        return {"copied": []}


class CaptureLifecycleTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory(prefix="x2-sim-capture-test-")
        self.repo = Path(self.temp.name)
        (self.repo / "analysis/native_capture").mkdir(parents=True)
        shutil.copy2(HERE / "x2_sim_watch.py", self.repo / "analysis/native_capture/x2_sim_watch.py")
        self.root = self.repo / "logs/sim_capture"
        self.runner = FakeRunner(self.repo)
        self.lifecycle = capture.CaptureLifecycle(
            repo=self.repo,
            capture_root=self.root,
            runner=self.runner,
            watcher_script=self.repo / "analysis/native_capture/x2_sim_watch.py",
        )

    def tearDown(self):
        for process in self.runner.processes:
            if process.poll() is None:
                process.send_signal(signal.SIGTERM)
            try:
                process.wait(timeout=2)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait(timeout=2)
        self.temp.cleanup()

    def options(self, **changes):
        label = changes.pop("label", "label with 'quotes' and spaces")
        return capture.CaptureOptions(label=label, **changes)

    def test_internal_timer_command_is_parseable_and_rosout_is_optional_context(self):
        args = capture.build_parser().parse_args(
            ["_timer", "--dir", "/unused-test-dir", "--capture-id", "test", "--duration", "1"]
        )
        self.assertEqual(args.command, "_timer")
        self.assertEqual(args.duration, 1.0)
        self.assertIn("/rosout", capture.DEFAULT_OPTIONAL_TOPICS)
        self.assertEqual(capture.DEFAULT_TOPIC_TYPES["/rosout"], "rcl_interfaces/msg/Log")
        with redirect_stderr(io.StringIO()):
            with self.assertRaises(SystemExit):
                capture.build_parser().parse_args(
                    ["--timer", "--dir", "/unused-test-dir", "--capture-id", "test", "--duration", "1"]
                )

    def test_timeout_values_are_finite_positive_at_api_and_cli_boundaries(self):
        for value in (0, -1, float("inf"), float("nan")):
            with self.assertRaises(capture.RecorderError):
                self.lifecycle.start(self.options(startup_timeout=value))
            with self.assertRaises(capture.RecorderError):
                self.lifecycle.start(self.options(stop_timeout=value))
        args = capture.build_parser()
        for option in ("--startup-timeout", "--stop-timeout"):
            with self.assertRaises(SystemExit):
                with redirect_stderr(io.StringIO()):
                    args.parse_args(["start", option, "nan"])

    def test_persisted_invalid_stop_timeout_fails_before_waiting(self):
        out = self.lifecycle.start(self.options())
        manifest = capture.read_json(out / "manifest.json")
        manifest["options"]["stop_timeout_s"] = float("nan")
        capture.atomic_write_json(out / "manifest.json", manifest)
        with self.assertRaises(capture.RecorderError):
            self.lifecycle.stop(directory=str(out), quiet=True)
        self.assertEqual(capture.read_json(out / "manifest.json")["phase"], "running")
        manifest["options"]["stop_timeout_s"] = 30.0
        capture.atomic_write_json(out / "manifest.json", manifest)
        self.lifecycle.stop(directory=str(out), quiet=True)

    def test_workspace_setup_is_quoted_and_rejects_shell_expression(self):
        runner = capture.DockerRunner(workspace_setup="/tmp/work space/setup.bash")
        prefix = runner._prefix()
        self.assertIn("workspace_setup_path='/tmp/work space/setup.bash';", prefix)
        home_runner = capture.DockerRunner(workspace_setup="$HOME/ws with space/setup.bash")
        home_prefix = home_runner._prefix()
        self.assertIn('workspace_setup_path="$HOME"', home_prefix)
        with self.assertRaises(capture.RecorderError):
            capture.DockerRunner(workspace_setup="$EVIL; touch /tmp/should-not-run")._prefix()

    def test_required_trace_validation_fails_closed_for_bad_pairs_and_copy_errors(self):
        trace = self.repo / "trace cases"
        trace.mkdir()
        (trace / "null.metadata.json").write_text("null\n")
        (trace / "null.jsonl").write_text("{}\n")
        (trace / "blank.metadata.json").write_text(json.dumps({"schema": "x2_inference_trace_v1"}) + "\n")
        (trace / "blank.jsonl").write_text("  \n\n")
        (trace / "orphan.jsonl").write_text("{}\n")
        result = self.lifecycle._trace_validate(trace, str(trace))
        self.assertNotEqual(result["status"], "validated")
        self.assertTrue(result["errors"])

        valid = self.repo / "valid trace"
        valid.mkdir()
        (valid / "one.metadata.json").write_text(json.dumps({"schema": "x2_inference_trace_v1"}) + "\n")
        (valid / "one.jsonl").write_text(json.dumps({"snapshot_id": 1}) + "\n")
        destination = self.repo / "capture"
        destination.mkdir()
        original_copy = self.runner.copy_trace
        def partial_copy(source, target):
            copied = original_copy(source, target)
            copied["error"] = "injected partial-copy failure"
            return copied
        self.runner.copy_trace = partial_copy
        errors = []
        result = self.lifecycle._capture_trace(
            destination,
            {"trace": {"source": str(valid), "before": {"files": {}}}},
            capture.CaptureOptions(require_trace=True),
            errors,
        )
        self.assertEqual(result["status"], "copy_failed")
        self.assertTrue(errors)

    def test_start_marker_warning_survives_stop(self):
        self.runner.marker_failure = True
        out = self.lifecycle.start(self.options())
        self.lifecycle.stop(directory=str(out), quiet=True)
        manifest = capture.read_json(out / "manifest.json")
        self.assertTrue(any("marker" in warning for warning in manifest.get("warnings", [])))
        self.assertEqual(manifest["phase"], "finalized")

    def test_hash_guard_detects_change_during_hashing(self):
        out = self.lifecycle.start(self.options())
        original_hash = self.lifecycle._hash_capture
        def mutate_then_hash(directory):
            (out / "bag" / "bag_0.db3").write_bytes(b"mutation during hash")
            return original_hash(directory)
        with patch.object(self.lifecycle, "_hash_capture", side_effect=mutate_then_hash):
            with self.assertRaises(capture.IncompleteCapture):
                self.lifecycle.stop(directory=str(out), quiet=True)
        manifest = capture.read_json(out / "manifest.json")
        self.assertEqual(manifest["phase"], "incomplete")
        self.assertTrue(any("changed during hashing" in error for error in manifest["errors"]))

    def test_old_timer_token_cannot_stop_newer_capture(self):
        old = self.lifecycle.start(self.options(label="old"))
        self.lifecycle.stop(directory=str(old), quiet=True)
        new = self.lifecycle.start(self.options(label="new"))
        old_id = capture.read_json(old / "manifest.json")["capture_id"]
        self.lifecycle.stop(directory=str(old), quiet=True, timer_token=old_id)
        self.assertEqual(capture.read_json(new / "manifest.json")["phase"], "running")
        self.lifecycle.stop(directory=str(new), quiet=True)

    def test_stability_requires_a_real_quiet_interval(self):
        out = self.repo / "stability"
        out.mkdir()
        (out / "file").write_text("stable")
        started = time.monotonic()
        self.assertTrue(self.lifecycle._stable_capture(out, timeout=0.4, quiet_interval=0.2))
        self.assertGreaterEqual(time.monotonic() - started, 0.18)

        unstable = self.repo / "disappearing"
        unstable.mkdir()
        victim = unstable / "file"
        victim.write_text("will disappear")
        original_signatures = capture.file_signatures
        calls = [0]
        def disappear_on_second_snapshot(root):
            calls[0] += 1
            if calls[0] == 2:
                victim.unlink()
            return original_signatures(root)
        with patch.object(capture, "file_signatures", side_effect=disappear_on_second_snapshot):
            self.assertFalse(self.lifecycle._stable_capture(unstable, timeout=0.4, quiet_interval=0.05))

    def test_stop_blocks_missing_or_invalid_core_identity_and_blocked_registry(self):
        for case_index, mutate in enumerate((
            lambda manifest: manifest["processes"].pop("watcher"),
            lambda manifest: manifest["processes"]["recorder"].update({"pid": 0}),
        )):
            with self.subTest(case_index=case_index):
                out = self.lifecycle.start(self.options(label=f"identity guard {case_index}"))
                manifest = capture.read_json(out / "manifest.json")
                mutate(manifest)
                capture.atomic_write_json(out / "manifest.json", manifest)
                registry_before = capture.read_json(self.root / ".running")
                mutate(registry_before)
                capture.atomic_write_json(self.root / ".running", registry_before)
                with self.assertRaises(capture.RecorderError):
                    self.lifecycle.stop(directory=str(out), quiet=True)
                blocked = capture.read_json(self.root / ".running")
                self.assertTrue(blocked["blocked"])
                self.assertTrue(blocked["unverified_process_files"])
                with self.assertRaises(capture.RecorderError):
                    self.lifecycle.stop(directory=str(out), quiet=True)
                for process in self.runner.processes:
                    if process.poll() is None:
                        process.kill()
                    process.wait(timeout=2)
                self.root.joinpath(".running").unlink()

    def test_conflicting_start_and_rollback_after_detached_helper_preserve_safety(self):
        out = self.lifecycle.start(self.options())
        with self.assertRaises(capture.RecorderError):
            self.lifecycle.start(self.options(label="second capture"))
        self.lifecycle.stop(directory=str(out), quiet=True)

        self.runner.fail_after_watcher = True
        with self.assertRaises(capture.RecorderError):
            self.lifecycle.start(self.options(label="rollback"))
        rollback = self.root / next(name for name in os.listdir(self.root) if "rollback" in name)
        manifest = capture.read_json(rollback / "manifest.json")
        self.assertEqual(manifest["phase"], "failed")
        for process in self.runner.processes:
            if process.poll() is None:
                process.kill()
            process.wait(timeout=2)
        self.assertFalse((self.root / ".running").exists())

    def test_final_unknown_probe_keeps_registry_and_cannot_claim_clean_stop(self):
        out = self.lifecycle.start(self.options())
        original_probe = self.lifecycle._probe_owned_processes
        calls = [0]
        def probe(identities, errors):
            calls[0] += 1
            states = original_probe(identities, errors)
            if calls[0] == 2 and "recorder" in states:
                states["recorder"] = "unknown"
                errors.append("injected final recorder probe failure")
            return states
        with patch.object(self.lifecycle, "_probe_owned_processes", side_effect=probe):
            with self.assertRaises(capture.IncompleteCapture):
                self.lifecycle.stop(directory=str(out), quiet=True)
        manifest = capture.read_json(out / "manifest.json")
        self.assertEqual(manifest["phase"], "incomplete")
        self.assertFalse(manifest["finalization"]["processes_stopped"])
        self.assertTrue((self.root / ".running").exists())
        with self.assertRaises(capture.RecorderError):
            self.lifecycle.start(self.options(label="blocked start"))
        self.root.joinpath(".running").unlink()

    def test_regex_excludes_all_and_delayed_required_channels_are_finally_checked(self):
        out = self.lifecycle.start(self.options())
        self.assertIn("--regex", self.runner.record_args)
        self.assertNotIn("--all", self.runner.record_args)
        self.assertNotIn("/not-in-regex", self.runner.record_args[ self.runner.record_args.index("--regex") + 1])
        time.sleep(0.2)
        self.lifecycle.stop(directory=str(out), quiet=True)
        manifest = capture.read_json(out / "manifest.json")
        self.assertEqual(manifest["phase"], "finalized")
        self.assertEqual(manifest["readiness"]["state"], "provisional")
        self.assertEqual(manifest["missing_required_topics"], [])
        self.assertEqual(self.runner.markers, ["capture:start"])

    def test_missing_required_channel_is_incomplete_and_raw_bag_is_retained(self):
        self.runner.missing_topic = "/aima/hal/joint/arm/state"
        out = self.lifecycle.start(self.options())
        time.sleep(0.15)
        with self.assertRaises(capture.IncompleteCapture):
            self.lifecycle.stop(directory=str(out), quiet=True)
        manifest = capture.read_json(out / "manifest.json")
        self.assertEqual(manifest["phase"], "incomplete")
        self.assertIn(self.runner.missing_topic, manifest["missing_required_topics"])
        self.assertTrue((out / "bag/metadata.yaml").exists())

    def test_force_never_deletes_an_existing_bag(self):
        out = self.repo / "existing capture"
        (out / "bag").mkdir(parents=True)
        sentinel = out / "bag/sentinel.db3"
        sentinel.write_bytes(b"keep this raw evidence")
        with self.assertRaises(capture.RecorderError):
            self.lifecycle.start(self.options(out_dir=str(out), force=True))
        self.assertEqual(sentinel.read_bytes(), b"keep this raw evidence")

    def test_metadata_trace_and_sidecar_stability_survive_repeated_stop(self):
        trace = self.repo / "controller trace"
        trace.mkdir()
        (trace / "old_trace.metadata.json").write_text(
            json.dumps({"schema": "x2_inference_trace_v1", "metadata": {}}) + "\n"
        )
        (trace / "old_trace.jsonl").write_text(json.dumps({"snapshot_id": 0}) + "\n")
        out = self.lifecycle.start(self.options(trace_path=str(trace), require_trace=True))
        (trace / "inference_trace_1.metadata.json").write_text(
            json.dumps({"schema": "x2_inference_trace_v1", "metadata": {}}) + "\n"
        )
        (trace / "inference_trace_1.jsonl").write_text(json.dumps({"snapshot_id": 1}) + "\n")
        time.sleep(0.2)
        self.lifecycle.stop(directory=str(out), quiet=True)
        manifest = capture.read_json(out / "manifest.json")
        self.assertEqual(manifest["label"], "label with 'quotes' and spaces")
        self.assertEqual(manifest["options"]["require_trace"], True)
        self.assertEqual(manifest["trace"]["validation"]["status"], "validated")
        self.assertGreater(manifest["harness_watch"]["samples"], 0)
        watch = out / capture.WATCH_FILE
        before = (watch.stat().st_size, capture.sha256_file(watch))
        self.lifecycle.stop(directory=str(out), quiet=True)
        after = (watch.stat().st_size, capture.sha256_file(watch))
        self.assertEqual(before, after)
        self.assertEqual(capture.read_json(out / "manifest.json")["phase"], "finalized")

    def test_unverified_optional_trace_is_honest_when_not_required(self):
        trace = self.repo / "old.csv"
        out = self.lifecycle.start(self.options(trace_path=str(trace), require_trace=False))
        trace.write_text("t,obs0\n0,1\n")
        time.sleep(0.15)
        self.lifecycle.stop(directory=str(out), quiet=True)
        manifest = capture.read_json(out / "manifest.json")
        self.assertEqual(manifest["trace"]["validation"]["status"], "unverified_file")
        self.assertEqual(manifest["phase"], "finalized")

    def test_process_identity_mismatch_is_not_killed(self):
        out = self.lifecycle.start(self.options())
        manifest = capture.read_json(out / "manifest.json")
        identity = manifest["processes"]["recorder"]
        # Replace only the recorded starttime.  The live child is deliberately left alone; stop
        # must report incomplete rather than signaling a PID whose identity no longer matches.
        identity["starttime"] += 1
        manifest["processes"]["recorder"] = identity
        capture.atomic_write_json(out / "manifest.json", manifest)
        time.sleep(0.1)
        with self.assertRaises(capture.IncompleteCapture):
            self.lifecycle.stop(directory=str(out), quiet=True)
        self.assertTrue(any(p.poll() is None for p in self.runner.processes))
        # Test cleanup owns these exact children; no broad process pattern is used.
        for process in self.runner.processes:
            if process.poll() is None:
                process.send_signal(signal.SIGTERM)
                process.wait(timeout=2)


if __name__ == "__main__":
    unittest.main(verbosity=2)
