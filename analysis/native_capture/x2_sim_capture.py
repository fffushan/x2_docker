#!/usr/bin/env python3
"""Host-side lifecycle for the X2 simulation recorder.

The host does not need ROS.  :class:`DockerRunner` executes every ROS operation in an
already-running container after sourcing both the Humble and built AimDK workspaces.  The
lifecycle is deliberately small, but owns the recorder, harness watcher and optional timer by
identity instead of by a bare PID.

The module is also imported by ``test_x2_sim_capture.py``.  Keep the runner boundary explicit:
tests can exercise start/stop, process identity and finalization without a ROS installation.
"""
from __future__ import annotations

import argparse
import base64
import contextlib
import datetime as _datetime
import fcntl
import hashlib
import json
import math
import os
import platform
import re
import shlex
import signal
import subprocess
import sys
import tempfile
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Iterable, Mapping, Sequence


SCHEMA = "x2_sim_capture/2"
MARKER_TOPIC = "/x2_capture/event"
WATCH_STATE_DEFAULT = "/tmp/x2_hook_state"
WATCH_FILE = "harness_watch.log"
RECORD_LOG = "logs/record.log"
WATCH_LOG = "logs/watcher.log"

GROUPS = ("leg", "waist", "arm", "head")
CORE_GROUPS = ("leg", "waist", "arm")
JOINT_COMMAND_TYPE = "aimdk_msgs/msg/JointCommandArray"
JOINT_STATE_TYPE = "aimdk_msgs/msg/JointStateArray"
DEFAULT_TOPIC_TYPES: dict[str, str] = {}
for _group in GROUPS:
    DEFAULT_TOPIC_TYPES[f"/aima/hal/joint/{_group}/command"] = JOINT_COMMAND_TYPE
    DEFAULT_TOPIC_TYPES[f"/aima/hal/joint/{_group}/state"] = JOINT_STATE_TYPE
DEFAULT_TOPIC_TYPES.update(
    {
        "/aima/hal/imu/torso/state": "sensor_msgs/msg/Imu",
        "/aima/hal/imu/chest/state": "sensor_msgs/msg/Imu",
        "/aima/hal/odom/state": "nav_msgs/msg/Odometry",
        "/aima/mc/common/state": "aimdk_msgs/msg/McCommonState",
        "/rosout": "rcl_interfaces/msg/Log",
        MARKER_TOPIC: "std_msgs/msg/String",
    }
)

# The simulator/controller contracts make limb joint state+command, pelvis IMU and odometry the
# required simulation evidence.  Head channels are intentionally optional: some simulator scenes
# do not publish them.  Chest/common state are also optional (the current x86 AimDK package does
# not carry McCommonState typesupport).
DEFAULT_REQUIRED_TOPICS = tuple(
    topic
    for group in CORE_GROUPS
    for topic in (
        f"/aima/hal/joint/{group}/command",
        f"/aima/hal/joint/{group}/state",
    )
) + ("/aima/hal/imu/torso/state", "/aima/hal/odom/state")
DEFAULT_OPTIONAL_TOPICS = tuple(
    topic
    for group in ("head",)
    for topic in (
        f"/aima/hal/joint/{group}/command",
        f"/aima/hal/joint/{group}/state",
    )
) + (
    "/aima/hal/imu/chest/state",
    "/aima/mc/common/state",
    "/rosout",
    MARKER_TOPIC,
)


class RecorderError(RuntimeError):
    """A CLI/configuration/ownership error, rather than an incomplete bag result."""


class IncompleteCapture(RecorderError):
    """The raw evidence was retained, but clean finalization could not be claimed."""


PROCESS_CONTRACTS = {
    "recorder": {"namespace": "container", "expected": "ros2 bag record"},
    "watcher": {"namespace": "container", "expected": "x2_sim_watch.py"},
    "timer": {"namespace": "host", "expected": "_timer"},
}


@dataclass(frozen=True)
class ProcessIdentity:
    namespace: str
    pid: int
    starttime: int
    expected: str
    role: str
    container_id: str = ""

    def as_dict(self) -> dict[str, Any]:
        return {
            "namespace": self.namespace,
            "pid": self.pid,
            "starttime": self.starttime,
            "expected": self.expected,
            "role": self.role,
            "container_id": self.container_id,
        }

    @classmethod
    def from_dict(cls, value: Mapping[str, Any]) -> "ProcessIdentity":
        return cls(
            namespace=str(value.get("namespace", "")),
            pid=int(value["pid"]),
            starttime=int(value["starttime"]),
            expected=str(value.get("expected", "")),
            role=str(value.get("role", "")),
            container_id=str(value.get("container_id", "")),
        )


def utc_now() -> str:
    return _datetime.datetime.now(_datetime.timezone.utc).isoformat(timespec="seconds").replace(
        "+00:00", "Z"
    )


def _proc_starttime(pid: int) -> int | None:
    """Return Linux process starttime (clock ticks), treating zombies as not alive."""
    try:
        text = Path(f"/proc/{pid}/stat").read_text()
        _comm, rest = text.rsplit(") ", 1)
        fields = rest.split()
        if not fields or fields[0] == "Z":
            return None
        # fields starts at proc stat field 3; starttime is field 22 => index 19.
        return int(fields[19])
    except FileNotFoundError:
        return None
    except PermissionError:
        raise
    except (IndexError, ValueError) as exc:
        raise ValueError(f"malformed /proc/{pid}/stat") from exc


def _proc_cmdline(pid: int) -> str:
    try:
        return Path(f"/proc/{pid}/cmdline").read_bytes().replace(b"\0", b" ").decode(errors="replace").strip()
    except (FileNotFoundError, PermissionError):
        return ""


def _host_process_state(identity: ProcessIdentity) -> str:
    if identity.namespace != "host":
        raise ValueError("host process state requested for non-host identity")
    try:
        actual = _proc_starttime(identity.pid)
    except (OSError, ValueError):
        return "unknown"
    if actual is None:
        return "dead"
    if actual != identity.starttime:
        return "mismatch"
    cmdline = _proc_cmdline(identity.pid)
    if identity.expected and identity.expected not in cmdline:
        return "mismatch"
    return "alive"


def _json_bytes(value: Any) -> bytes:
    return (json.dumps(value, sort_keys=True, separators=(",", ":")) + "\n").encode()


def atomic_write_json(path: Path, value: Any) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_name(f".{path.name}.tmp.{os.getpid()}")
    data = _json_bytes(value)
    with tmp.open("wb") as fh:
        fh.write(data)
        fh.flush()
        os.fsync(fh.fileno())
    os.replace(tmp, path)
    with contextlib.suppress(OSError):
        fd = os.open(path.parent, os.O_DIRECTORY)
        try:
            os.fsync(fd)
        finally:
            os.close(fd)


def atomic_write_text(path: Path, text: str) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_name(f".{path.name}.tmp.{os.getpid()}")
    with tmp.open("w", encoding="utf-8") as fh:
        fh.write(text)
        fh.flush()
        os.fsync(fh.fileno())
    os.replace(tmp, path)


def read_json(path: Path) -> dict[str, Any]:
    try:
        value = json.loads(path.read_text(encoding="utf-8"))
    except FileNotFoundError as exc:
        raise RecorderError(f"missing JSON metadata: {path}") from exc
    except json.JSONDecodeError as exc:
        raise RecorderError(f"invalid JSON metadata: {path}: {exc}") from exc
    if not isinstance(value, dict):
        raise RecorderError(f"JSON metadata is not an object: {path}")
    return value


def sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as fh:
        for chunk in iter(lambda: fh.read(1 << 20), b""):
            digest.update(chunk)
    return digest.hexdigest()


def file_signatures(root: Path) -> dict[str, tuple[int, int, int]]:
    """Snapshot regular files for post-finalization growth checks.

    A file disappearing between directory enumeration and stat is an instability/error, not a
    missing entry that can be mistaken for a new stable baseline.
    """
    if not root.exists():
        return {}
    if root.is_file():
        stat = root.stat()
        return {root.name: (stat.st_size, stat.st_mtime_ns, stat.st_ino)}
    result: dict[str, tuple[int, int, int]] = {}
    candidates = sorted(p for p in root.rglob("*") if p.is_file())
    for path in candidates:
        try:
            stat = path.stat()
        except FileNotFoundError as exc:
            raise FileNotFoundError(f"capture file disappeared while taking signatures: {path}") from exc
        result[str(path.relative_to(root))] = (stat.st_size, stat.st_mtime_ns, stat.st_ino)
    return result


def wait_until(predicate, timeout: float, interval: float = 0.1) -> bool:
    deadline = time.monotonic() + timeout
    while True:
        if predicate():
            return True
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            return False
        time.sleep(min(interval, remaining))


def wait_process_stopped(state_fn, timeout: float) -> str:
    last = "alive"
    deadline = time.monotonic() + timeout
    while True:
        last = state_fn()
        if last != "alive":
            return last
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            return last
        time.sleep(min(0.1, remaining))


def ensure_finite_positive(value: str | float, name: str) -> float:
    try:
        number = float(value)
    except (TypeError, ValueError) as exc:
        raise RecorderError(f"{name} must be a finite number greater than zero") from exc
    if not math.isfinite(number) or number <= 0:
        raise RecorderError(f"{name} must be a finite number greater than zero")
    return number


def ensure_finite_duration(value: str | float | None) -> float | None:
    if value is None:
        return None
    try:
        number = float(value)
    except (TypeError, ValueError) as exc:
        raise RecorderError("duration must be a finite number of seconds greater than zero") from exc
    if not math.isfinite(number) or number <= 0:
        raise RecorderError("duration must be a finite number of seconds greater than zero")
    return number


def timeout_argument(value: str) -> float:
    try:
        number = float(value)
    except ValueError as exc:
        raise argparse.ArgumentTypeError("timeout must be a finite number greater than zero") from exc
    if not math.isfinite(number) or number <= 0:
        raise argparse.ArgumentTypeError("timeout must be a finite number greater than zero")
    return number


def parse_topic_spec(spec: str) -> tuple[str, str]:
    spec = spec.strip()
    if not spec:
        raise RecorderError("topic specification must not be empty")
    if "=" in spec:
        topic, type_name = spec.split("=", 1)
        topic, type_name = topic.strip(), type_name.strip()
    else:
        topic, type_name = spec, DEFAULT_TOPIC_TYPES.get(spec, "")
    if not topic.startswith("/"):
        raise RecorderError(f"topic must start with '/': {topic}")
    if not type_name or "/" not in type_name:
        raise RecorderError(f"topic type is required for {topic}; use TOPIC=package/msg/Type")
    return topic, type_name


def normalize_topic_specs(values: Iterable[str], defaults: Iterable[str]) -> dict[str, str]:
    result = {topic: DEFAULT_TOPIC_TYPES[topic] for topic in defaults}
    for raw in values:
        topic, type_name = parse_topic_spec(raw)
        result[topic] = type_name
    return result


def regex_for_topics(topics: Iterable[str]) -> str:
    names = sorted(set(topics))
    if not names:
        raise RecorderError("no topics selected for rosbag2")
    # Use one anchored regex.  In particular, do not add --all: rosbag2 documents that --all
    # overrides/combines with regex and the previous recorder therefore captured the wrong set.
    return "^(?:" + "|".join(re.escape(name) for name in names) + ")$"


def parse_bag_info(text: str) -> dict[str, dict[str, Any]]:
    """Parse the stable, human-readable Humble ``ros2 bag info`` topic table."""
    result: dict[str, dict[str, Any]] = {}
    pattern = re.compile(
        r"Topic:\s*(?P<topic>\S+)\s*\|\s*Type:\s*(?P<type>\S+)\s*\|\s*Count:\s*(?P<count>\d+)"
    )
    for match in pattern.finditer(text):
        result[match.group("topic")] = {
            "type": match.group("type"),
            "count": int(match.group("count")),
        }
    return result


class DockerRunner:
    """ROS/container adapter with no container start, stop, restart or X11 mutation."""

    def __init__(
        self,
        *,
        container: str = "x2-humble",
        docker: str | Sequence[str] = "docker",
        container_repo: str = "/work/x2_docker",
        workspace_setup: str | None = None,
        user: str = "dev",
        workdir: str = "/work/x2_docker",
        ros_env: Mapping[str, str] | None = None,
    ) -> None:
        self.container = container
        self.docker = tuple(shlex.split(docker) if isinstance(docker, str) else docker)
        if not self.docker:
            raise RecorderError("X2_SIM_CAPTURE_DOCKER is empty")
        self.container_repo = container_repo.rstrip("/")
        self.workspace_setup = workspace_setup or "$HOME/ws/install/setup.bash"
        self.user = user
        self.workdir = workdir
        self.ros_env = dict(ros_env or {})
        self.container_id = ""

    def inspect_container(self) -> str:
        command = [*self.docker, "inspect", "-f", "{{.State.Running}} {{.Id}}", self.container]
        try:
            completed = subprocess.run(command, text=True, capture_output=True, timeout=10)
        except (OSError, subprocess.TimeoutExpired) as exc:
            raise RecorderError(f"cannot inspect configured container {self.container}: {exc}") from exc
        if completed.returncode != 0:
            detail = (completed.stderr or completed.stdout).strip()
            raise RecorderError(
                f"configured container {self.container!r} is unavailable; start it explicitly "
                f"(for example ./x2-dev.sh login) and retry; docker: {detail}"
            )
        fields = completed.stdout.strip().split()
        if len(fields) != 2 or fields[0].lower() != "true" or not fields[1]:
            state = completed.stdout.strip() or "unknown"
            raise RecorderError(
                f"configured container {self.container!r} is not running ({state}); "
                "the recorder will not start or restart it"
            )
        self.container_id = fields[1]
        return self.container_id

    def _workspace_setup_assignment(self) -> str:
        value = self.workspace_setup
        if not value:
            raise RecorderError("AimDK workspace setup path is empty")
        if value == "$HOME" or value.startswith("$HOME/"):
            suffix = value[len("$HOME"):]
            return 'workspace_setup_path="$HOME"' + shlex.quote(suffix) + "; "
        if value == "~" or value.startswith("~/"):
            suffix = value[1:]
            return 'workspace_setup_path="$HOME"' + shlex.quote(suffix) + "; "
        if value.startswith("$"):
            raise RecorderError(
                "X2_SIM_WORKSPACE_SETUP may use only $HOME or ~/ expansion; "
                "arbitrary shell expressions are rejected"
            )
        return "workspace_setup_path=" + shlex.quote(value) + "; "

    def _prefix(self) -> str:
        setup_assignment = self._workspace_setup_assignment()
        return (
            "set -e; "
            "[ -f /opt/ros/humble/setup.bash ] || "
            "{ echo 'ROS Humble setup missing: /opt/ros/humble/setup.bash' >&2; exit 70; }; "
            "source /opt/ros/humble/setup.bash; "
            + setup_assignment
            + "[ -f \"$workspace_setup_path\" ] || "
            "{ echo 'AimDK workspace setup missing; set X2_SIM_WORKSPACE_SETUP to a built setup.bash' >&2; exit 71; }; "
            "source \"$workspace_setup_path\"; "
            "export ROS_DISABLE_DAEMON=1; "
            + " ".join(
                "export " + key + "=" + shlex.quote(value) + ";"
                for key, value in sorted(self.ros_env.items())
                if re.fullmatch(r"[A-Za-z_][A-Za-z0-9_]*", key)
            )
        )

    def _exec(self, script: str, *, timeout: float = 20, check: bool = True) -> subprocess.CompletedProcess[str]:
        self.inspect_container()
        command = [
            *self.docker,
            "exec",
            "--user",
            self.user,
            "--workdir",
            self.workdir,
            self.container,
            "bash",
            "-lc",
            self._prefix() + script,
        ]
        try:
            completed = subprocess.run(command, text=True, capture_output=True, timeout=timeout)
        except subprocess.TimeoutExpired as exc:
            raise RecorderError(f"container command timed out after {timeout:g}s: {script[:160]}") from exc
        except OSError as exc:
            raise RecorderError(f"cannot execute docker for {self.container}: {exc}") from exc
        if check and completed.returncode != 0:
            detail = (completed.stderr or completed.stdout).strip()
            raise RecorderError(f"container ROS command failed (exit {completed.returncode}): {detail}")
        return completed

    def _exec_detached(self, script: str) -> None:
        self.inspect_container()
        command = [
            *self.docker,
            "exec",
            "-d",
            "--user",
            self.user,
            "--workdir",
            self.workdir,
            self.container,
            "bash",
            "-lc",
            self._prefix() + script,
        ]
        try:
            completed = subprocess.run(command, text=True, capture_output=True, timeout=10)
        except (OSError, subprocess.TimeoutExpired) as exc:
            raise RecorderError(f"cannot launch detached process in {self.container}: {exc}") from exc
        if completed.returncode != 0:
            detail = (completed.stderr or completed.stdout).strip()
            raise RecorderError(f"container process launch failed (exit {completed.returncode}): {detail}")

    def check_environment(self, type_names: Iterable[str]) -> dict[str, Any]:
        unique = sorted(set(type_names))
        encoded = base64.b64encode(
            (
                "import json,sys\n"
                "from rosidl_runtime_py.utilities import get_message\n"
                "from rclpy.serialization import serialize_message\n"
                "out={}\n"
                "for name in sys.argv[1:]:\n"
                "  try:\n"
                "    cls=get_message(name); serialize_message(cls()); out[name]={'ok':True}\n"
                "  except Exception as exc: out[name]={'ok':False,'error':f'{type(exc).__name__}: {exc}'}\n"
                "print(json.dumps(out,sort_keys=True))\n"
            ).encode()
        ).decode()
        code = base64.b64decode(encoded).decode()
        command = "python3 -c " + shlex.quote(code) + " " + " ".join(shlex.quote(name) for name in unique)
        result = self._exec(command, timeout=20, check=False)
        if result.returncode != 0:
            detail = (result.stderr or result.stdout).strip()
            raise RecorderError(
                "AimDK/ROS runtime typesupport probe failed after sourcing "
                f"/opt/ros/humble and {self.workspace_setup}: {detail}"
            )
        try:
            types = json.loads(result.stdout.strip().splitlines()[-1])
        except (IndexError, json.JSONDecodeError) as exc:
            raise RecorderError(f"typesupport probe returned invalid JSON: {result.stdout!r}") from exc
        return {
            "container": self.container,
            "container_id": self.container_id,
            "workspace_setup": self.workspace_setup,
            "ros_distro": "humble",
            "rmw": self._exec("printf '%s' \"${RMW_IMPLEMENTATION:-<default>}\"", check=True).stdout.strip(),
            "types": types,
        }

    def topic_snapshot(self) -> list[str]:
        result = self._exec("ros2 topic list", timeout=15, check=True)
        return sorted(line.strip() for line in result.stdout.splitlines() if line.strip())

    def topic_types(self, topics: Iterable[str]) -> dict[str, str]:
        output: dict[str, str] = {}
        for topic in topics:
            result = self._exec("ros2 topic type " + shlex.quote(topic), timeout=10, check=False)
            if result.returncode == 0:
                values = [line.strip() for line in result.stdout.splitlines() if line.strip()]
                if values:
                    output[topic] = values[0]
        return output

    def _remote_probe(self, pid: int) -> dict[str, Any]:
        code = (
            "import json,sys\n"
            "p=sys.argv[1]\n"
            "try:\n"
            "  text=open('/proc/'+p+'/stat').read(); _comm,rest=text.rsplit(') ',1); f=rest.split(); state=f[0]\n"
            "  if state=='Z': raise FileNotFoundError()\n"
            "  start=int(f[19]); cmd=open('/proc/'+p+'/cmdline','rb').read().replace(b'\\0',b' ').decode(errors='replace').strip()\n"
            "  print(json.dumps({'alive':True,'starttime':start,'cmdline':cmd,'state':state}))\n"
            "except FileNotFoundError: print(json.dumps({'alive':False}))\n"
            "except PermissionError as exc: print(json.dumps({'alive':False,'error':f'permission: {exc}'}))\n"
            "except (IndexError,ValueError) as exc: print(json.dumps({'alive':False,'error':f'malformed: {exc}'}))\n"
        )
        result = self._exec("python3 -c " + shlex.quote(code) + " " + shlex.quote(str(pid)), check=False)
        if result.returncode != 0:
            return {"alive": False, "error": (result.stderr or result.stdout).strip()}
        try:
            return json.loads(result.stdout.strip().splitlines()[-1])
        except (IndexError, json.JSONDecodeError):
            return {"alive": False, "error": "invalid /proc probe output"}

    def process_state(self, identity: ProcessIdentity) -> str:
        current = self.inspect_container()
        if identity.container_id and current != identity.container_id:
            return "container_changed"
        probe = self._remote_probe(identity.pid)
        if not probe.get("alive"):
            return "unknown" if probe.get("error") else "dead"
        if int(probe.get("starttime", -1)) != identity.starttime:
            return "mismatch"
        if identity.expected and identity.expected not in str(probe.get("cmdline", "")):
            return "mismatch"
        return "alive"

    def signal_process(self, identity: ProcessIdentity, sig: int) -> None:
        if self.process_state(identity) != "alive":
            return
        self._exec(f"kill -{int(sig)} {int(identity.pid)}", timeout=10, check=False)

    def start_recorder(
        self,
        *,
        pid_file: str,
        output: str,
        log_file: str,
        regex: str,
        compressed: bool,
    ) -> list[str]:
        args = [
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
            args += ["--compression-mode", "file", "--compression-format", "zstd"]
        # The helper writes identity before exec so a later kill is sent to rosbag2 itself.  It
        # never uses --all; regex discovery remains active for publishers appearing after start.
        code = (
            "import json,os,sys,time\n"
            "pid_file,log_file="
            "sys.argv[1],sys.argv[2]\n"
            "fd=os.open(log_file,os.O_WRONLY|os.O_CREAT|os.O_APPEND,0o644); os.dup2(fd,1); os.dup2(fd,2); os.close(fd)\n"
            "stat=open('/proc/self/stat').read(); _comm,rest=stat.rsplit(') ',1); start=int(rest.split()[19])\n"
            "tmp=pid_file+'.tmp.'+str(os.getpid()); f=open(tmp,'w'); json.dump({'pid':os.getpid(),'starttime':start},f); f.flush(); os.fsync(f.fileno()); f.close(); os.replace(tmp,pid_file)\n"
            "os.execvp(sys.argv[3],sys.argv[3:])\n"
        )
        body = (
            "mkdir -p "
            + shlex.quote(str(Path(output).parent))
            + " "
            + shlex.quote(str(Path(log_file).parent))
            + "; python3 -c "
            + shlex.quote(code)
            + " "
            + " ".join(shlex.quote(value) for value in (pid_file, log_file, *args))
        )
        self._exec_detached(body)
        return args

    def start_watcher(
        self,
        *,
        pid_file: str,
        output: str,
        log_file: str,
        state_path: str,
        script: str,
        capture_id: str,
    ) -> None:
        body = (
            "mkdir -p "
            + shlex.quote(str(Path(output).parent))
            + " "
            + shlex.quote(str(Path(log_file).parent))
            + "; python3 "
            + shlex.quote(script)
            + " --pid-file "
            + shlex.quote(pid_file)
            + " --state-path "
            + shlex.quote(state_path)
            + " --output "
            + shlex.quote(output)
            + " --capture-id "
            + shlex.quote(capture_id)
            + " --interval 0.1 >>"
            + shlex.quote(log_file)
            + " 2>&1"
        )
        self._exec_detached(body)

    def read_identity(self, path: Path, *, role: str, expected: str) -> ProcessIdentity:
        value = read_json(path)
        return ProcessIdentity(
            namespace="container",
            pid=int(value["pid"]),
            starttime=int(value["starttime"]),
            expected=expected,
            role=role,
            container_id=self.container_id,
        )

    def publish_marker(self, message: str) -> bool:
        payload = json.dumps({"data": message}, separators=(",", ":"))
        result = self._exec(
            "timeout 8 ros2 topic pub --once "
            + shlex.quote(MARKER_TOPIC)
            + " std_msgs/msg/String "
            + shlex.quote(payload),
            timeout=12,
            check=False,
        )
        return result.returncode == 0

    def bag_info(self, bag_path: str) -> tuple[int, str]:
        result = self._exec("ros2 bag info " + shlex.quote(bag_path), timeout=30, check=False)
        return result.returncode, (result.stdout or "") + (result.stderr or "")

    @staticmethod
    def _trace_script() -> str:
        return (
            "import hashlib,json,os,sys\n"
            "from pathlib import Path\n"
            "p=Path(sys.argv[1])\n"
            "out={'exists':p.exists(),'kind':'missing','files':{}}\n"
            "if p.is_file(): roots=[(p,p.name)]; out['kind']='file'\n"
            "elif p.is_dir(): roots=[(q,str(q.relative_to(p))) for q in sorted(p.rglob('*')) if q.is_file()]; out['kind']='directory'\n"
            "for q,rel in roots:\n"
            "  h=hashlib.sha256();\n"
            "  with q.open('rb') as f:\n"
            "    for b in iter(lambda:f.read(1048576),b''): h.update(b)\n"
            "  s=q.stat(); out['files'][rel]={'bytes':s.st_size,'mtime_ns':s.st_mtime_ns,'sha256':h.hexdigest()}\n"
            "print(json.dumps(out,sort_keys=True))\n"
        )

    def trace_snapshot(self, source: str) -> dict[str, Any]:
        result = self._exec("python3 -c " + shlex.quote(self._trace_script()) + " " + shlex.quote(source), check=False)
        if result.returncode != 0:
            return {"exists": False, "kind": "error", "files": {}, "error": (result.stderr or result.stdout).strip()}
        try:
            return json.loads(result.stdout.strip().splitlines()[-1])
        except (IndexError, json.JSONDecodeError):
            return {"exists": False, "kind": "error", "files": {}, "error": "invalid trace snapshot"}

    def copy_trace(self, source: str, destination: str) -> dict[str, Any]:
        script = (
            "import json,os,shutil,sys\n"
            "from pathlib import Path\n"
            "src=Path(sys.argv[1]); dst=Path(sys.argv[2]); dst.mkdir(parents=True,exist_ok=True); copied=[]\n"
            "if src.is_file(): items=[(src,src.name)]\n"
            "elif src.is_dir(): items=[(p,str(p.relative_to(src))) for p in sorted(src.rglob('*')) if p.is_file()]\n"
            "else: items=[]\n"
            "for p,rel in items:\n"
            "  q=dst/rel; q.parent.mkdir(parents=True,exist_ok=True); shutil.copy2(p,q); copied.append(rel)\n"
            "print(json.dumps({'copied':copied},sort_keys=True))\n"
        )
        result = self._exec(
            "python3 -c " + shlex.quote(script) + " " + shlex.quote(source) + " " + shlex.quote(destination),
            timeout=30,
            check=False,
        )
        if result.returncode != 0:
            return {"copied": [], "error": (result.stderr or result.stdout).strip()}
        try:
            return json.loads(result.stdout.strip().splitlines()[-1])
        except (IndexError, json.JSONDecodeError):
            return {"copied": [], "error": "invalid trace copy output"}


class RegistryLock:
    def __init__(self, root: Path) -> None:
        self.root = root
        self.path = root / ".running.lock"
        self.handle = None

    def __enter__(self) -> "RegistryLock":
        self.root.mkdir(parents=True, exist_ok=True)
        self.handle = self.path.open("a+")
        fcntl.flock(self.handle.fileno(), fcntl.LOCK_EX)
        return self

    def __exit__(self, _type, _value, _traceback) -> None:
        if self.handle is not None:
            fcntl.flock(self.handle.fileno(), fcntl.LOCK_UN)
            self.handle.close()
            self.handle = None


@dataclass
class CaptureOptions:
    label: str = ""
    out_dir: str | None = None
    duration: float | None = None
    compressed: bool = False
    force: bool = False
    quiet: bool = False
    trace_path: str | None = None
    require_trace: bool = False
    required_specs: tuple[str, ...] = ()
    optional_specs: tuple[str, ...] = ()
    startup_timeout: float = 20.0
    stop_timeout: float = 30.0


class CaptureLifecycle:
    """Capture lifecycle independent of the ROS runner implementation."""

    def __init__(self, *, repo: Path, capture_root: Path, runner: Any, watcher_script: Path) -> None:
        self.repo = repo.resolve()
        self.capture_root = capture_root.resolve()
        self.runner = runner
        self.watcher_script = watcher_script.resolve()
        self.registry_path = self.capture_root / ".running"

    def _under_repo(self, path: Path, what: str) -> Path:
        try:
            path.relative_to(self.repo)
        except ValueError as exc:
            raise RecorderError(f"{what} must be inside the repository mount {self.repo}: {path}") from exc
        return path

    def resolve_output(self, value: str | None, label: str = "") -> Path:
        if value:
            path = Path(value)
            if not path.is_absolute():
                path = self.repo / path
            return self._under_repo(path.resolve(strict=False), "output path")
        stamp = _datetime.datetime.now(_datetime.timezone.utc).strftime("%Y%m%dT%H%M%SZ")
        suffix = f"_{label}" if label else ""
        return self._under_repo((self.capture_root / f"{stamp}{suffix}").resolve(strict=False), "capture root")

    def resolve_info_path(self, value: str) -> Path:
        path = Path(value)
        if not path.is_absolute():
            path = self.repo / path
        return path.resolve(strict=False)

    def container_path(self, path: Path) -> str:
        path = path.resolve(strict=False)
        self._under_repo(path, "container-visible path")
        container_repo = getattr(self.runner, "container_repo", str(self.repo))
        rel = path.relative_to(self.repo)
        return str(Path(container_repo) / rel)

    def source_container_path(self, value: str) -> str:
        path = Path(value)
        if not path.is_absolute():
            path = self.repo / path
        path = path.resolve(strict=False)
        try:
            return self.container_path(path)
        except RecorderError:
            # Trace directories such as /logs/inference_traces may be explicitly named in the
            # container.  They are read-only inputs; output paths remain strictly repo-bound.
            return str(path)

    def _load_registry(self) -> dict[str, Any] | None:
        if not self.registry_path.exists():
            return None
        try:
            return read_json(self.registry_path)
        except RecorderError:
            raise RecorderError(f"running-capture registry is corrupt: {self.registry_path}")

    def _write_registry(self, value: Mapping[str, Any]) -> None:
        atomic_write_json(self.registry_path, dict(value))

    def _remove_registry_if(self, capture_id: str) -> None:
        current = self._load_registry()
        if current and current.get("capture_id") == capture_id:
            with contextlib.suppress(FileNotFoundError):
                self.registry_path.unlink()

    def _write_manifest(self, capture_dir: Path, updates: Mapping[str, Any]) -> dict[str, Any]:
        path = capture_dir / "manifest.json"
        current = read_json(path) if path.exists() else {}
        current.update(updates)
        current["updated_at_utc"] = utc_now()
        atomic_write_json(path, current)
        return current

    def _base_manifest(
        self,
        *,
        capture_id: str,
        capture_dir: Path,
        options: CaptureOptions,
        required: Mapping[str, str],
        optional: Mapping[str, str],
        regex: str,
        environment: Mapping[str, Any],
        trace_source: str | None,
    ) -> dict[str, Any]:
        started_wall_ns = time.time_ns()
        started_mono_ns = time.monotonic_ns()
        return {
            "schema": SCHEMA,
            "phase": "starting",
            "capture_id": capture_id,
            "label": options.label,
            "host": platform.node(),
            "host_arch": platform.machine(),
            "started_at_utc": utc_now(),
            "started_wall_ns": started_wall_ns,
            "started_monotonic_ns": started_mono_ns,
            "container": environment.get("container", ""),
            "container_id_at_start": environment.get("container_id", ""),
            "container_repo": getattr(self.runner, "container_repo", ""),
            "ros_distro": environment.get("ros_distro", ""),
            "rmw": environment.get("rmw", ""),
            "workspace_setup": environment.get("workspace_setup", ""),
            "runtime_typesupport": environment.get("types", {}),
            "topic_regex": regex,
            "record_command": [],
            "required_topics": [{"name": t, "type": y, "role": "required"} for t, y in required.items()],
            "optional_topics": [{"name": t, "type": y, "role": "optional"} for t, y in optional.items()],
            "optional_topic_status": {},
            "start_graph_topics": [],
            "start_graph_missing_required": list(required),
            "readiness": {"state": "not_started", "required_publishers_may_be_delayed": True},
            "options": {
                "compressed": options.compressed,
                "duration_s": options.duration,
                "trace_path": trace_source,
                "require_trace": options.require_trace,
                "startup_timeout_s": options.startup_timeout,
                "stop_timeout_s": options.stop_timeout,
            },
            "marker_topic": MARKER_TOPIC,
            "imu_notes": {
                "chest": (
                    "sensor_msgs/msg/Imu is copied as raw CDR; prior analysis found all 17607 "
                    "chest gyro/accel triplets equal quaternion [w,x,y], semantics unvalidated; "
                    "the recorder does not synthesize or repair fields"
                )
            },
            "markers": [],
            "harness_watch": {"path": WATCH_FILE, "status": "not_started"},
            "trace": {"requested": bool(trace_source), "source": trace_source, "status": "not_requested" if not trace_source else "pending"},
            "processes": {},
            "actual_topics": {},
            "missing_required_topics": [],
            "errors": [],
            "warnings": [],
            "capture_dir": str(capture_dir),
        }

    def _state(self, identity: ProcessIdentity) -> str:
        if identity.namespace == "host":
            return _host_process_state(identity)
        return self.runner.process_state(identity)

    def _signal(self, identity: ProcessIdentity, sig: int) -> None:
        state = self._state(identity)
        if state != "alive":
            return
        if identity.namespace == "host":
            os.kill(identity.pid, sig)
        else:
            self.runner.signal_process(identity, sig)

    def _stop_owned(
        self,
        identity: ProcessIdentity | None,
        *,
        initial_signal: int,
        timeout: float,
        role: str,
        errors: list[str],
    ) -> str:
        if identity is None:
            return "dead"
        try:
            state = self._state(identity)
        except Exception as exc:
            errors.append(f"could not inspect owned {role}: {exc}")
            return "unknown"
        if state == "dead":
            return "dead"
        if state == "container_changed":
            errors.append(f"{role} container identity changed; refused to signal pid {identity.pid}")
            return "container_changed"
        if state == "mismatch":
            errors.append(f"{role} pid {identity.pid} no longer has the recorded identity; refused to signal it")
            return "mismatch"
        if state != "alive":
            errors.append(f"{role} has unverified process state {state!r}; refused to signal it")
            return "unknown"
        try:
            self._signal(identity, initial_signal)
        except Exception as exc:
            errors.append(f"could not signal owned {role}: {exc}")
            return "unknown"
        try:
            state = wait_process_stopped(lambda: self._state(identity), timeout)
        except Exception as exc:
            errors.append(f"could not observe owned {role} after signal: {exc}")
            return "unknown"
        if state == "dead":
            return "dead"
        if state in ("container_changed", "mismatch"):
            errors.append(f"{role} identity changed while stopping ({state}); no escalation")
            return state
        # Escalation remains ownership-checked and bounded.  KILL is evidence-incomplete, never
        # reported as a clean stop.
        try:
            self._signal(identity, signal.SIGTERM)
            state = wait_process_stopped(lambda: self._state(identity), min(5.0, timeout))
            if state != "dead":
                self._signal(identity, signal.SIGKILL)
                state = wait_process_stopped(lambda: self._state(identity), 2.0)
        except Exception as exc:
            errors.append(f"could not escalate {role}: {exc}")
            return "unknown"
        if state != "dead":
            errors.append(f"{role} did not terminate within bounded cleanup")
            return state
        errors.append(f"{role} required escalation after graceful signal")
        return "dead"

    def _validate_process_identity(self, role: str, identity: ProcessIdentity) -> None:
        contract = PROCESS_CONTRACTS.get(role)
        if contract is None:
            raise RecorderError(f"unknown owned process role: {role!r}")
        if identity.role != role:
            raise RecorderError(f"process identity role mismatch for {role!r}: {identity.role!r}")
        if identity.namespace != contract["namespace"]:
            raise RecorderError(
                f"process identity namespace mismatch for {role!r}: {identity.namespace!r}"
            )
        if identity.pid <= 0 or identity.starttime <= 0:
            raise RecorderError(f"process identity for {role!r} has non-positive pid/starttime")
        if identity.expected != contract["expected"]:
            raise RecorderError(
                f"process identity command mismatch for {role!r}: {identity.expected!r}"
            )

    def _require_capture_processes(self, identities: Mapping[str, ProcessIdentity]) -> None:
        missing = [role for role in ("recorder", "watcher") if role not in identities]
        if missing:
            raise RecorderError(
                "capture recorder/watcher identities are missing or unverified: "
                + ", ".join(missing)
            )

    def _read_processes(self, manifest: Mapping[str, Any]) -> dict[str, ProcessIdentity]:
        raw = manifest.get("processes", {})
        if not isinstance(raw, Mapping):
            raise RecorderError("capture process identities are not a mapping")
        result: dict[str, ProcessIdentity] = {}
        for role, value in raw.items():
            if not isinstance(role, str) or not isinstance(value, Mapping):
                raise RecorderError(f"malformed process identity for role {role!r}")
            try:
                identity = ProcessIdentity.from_dict(value)
                self._validate_process_identity(role, identity)
            except (KeyError, TypeError, ValueError) as exc:
                raise RecorderError(f"malformed process identity for role {role!r}") from exc
            result[role] = identity
        return result

    def _wait_identity(self, path: Path, role: str, expected: str, timeout: float) -> ProcessIdentity:
        holder: dict[str, ProcessIdentity] = {}

        def ready() -> bool:
            try:
                identity = self.runner.read_identity(path, role=role, expected=expected)
                if self._state(identity) == "alive":
                    holder["identity"] = identity
                    return True
            except (FileNotFoundError, KeyError, TypeError, ValueError, RecorderError):
                pass
            return False

        if not wait_until(ready, timeout):
            raise RecorderError(f"{role} did not become ready with an owned process identity: {path}")
        return holder["identity"]

    def _recover_start_identities(
        self,
        capture_dir: Path,
        identities: dict[str, ProcessIdentity],
        launched_roles: Iterable[str] = (),
    ) -> list[str]:
        """Recover helper identities written just before a startup exception.

        A detached helper can publish its identity and then fail before ``start`` assigns the
        object to ``identities``. Recover only exact role files; malformed/unreadable files are
        returned so rollback can retain a blocked registry instead of silently forgetting them.
        """
        unverified: list[str] = []
        launched = set(launched_roles)
        for role, expected in (("recorder", "ros2 bag record"), ("watcher", "x2_sim_watch.py")):
            if role in identities:
                continue
            path = capture_dir / "process" / f"{role}.json"
            if not path.exists():
                if role in launched:
                    unverified.append(f"missing process identity file for {role}: {path}")
                continue
            try:
                identity = self.runner.read_identity(path, role=role, expected=expected)
            except (OSError, RecorderError, KeyError, TypeError, ValueError):
                unverified.append(str(path))
                continue
            identities[role] = identity
        return unverified

    def _rollback_start(
        self,
        *,
        capture_dir: Path,
        capture_id: str,
        manifest: dict[str, Any],
        identities: Mapping[str, ProcessIdentity],
        reason: str,
        unverified_files: Sequence[str] = (),
    ) -> None:
        cleanup_errors: list[str] = []
        cleanup_states: dict[str, str] = {}
        # Timer first prevents a pending timer from racing a failed startup cleanup.
        cleanup_states["timer"] = self._stop_owned(
            identities.get("timer"), initial_signal=signal.SIGTERM, timeout=2.0, role="timer", errors=cleanup_errors
        )
        cleanup_states["watcher"] = self._stop_owned(
            identities.get("watcher"), initial_signal=signal.SIGTERM, timeout=5.0, role="watcher", errors=cleanup_errors
        )
        cleanup_states["recorder"] = self._stop_owned(
            identities.get("recorder"), initial_signal=signal.SIGINT, timeout=5.0, role="recorder", errors=cleanup_errors
        )
        errors = [reason, *cleanup_errors]
        if unverified_files:
            errors.extend(f"unverified detached helper identity: {path}" for path in unverified_files)
        blocked = any(state != "dead" for state in cleanup_states.values()) or bool(unverified_files)
        updates = {
            "phase": "failed",
            "errors": list(dict.fromkeys([*manifest.get("errors", []), *errors])),
            "finalization": {
                "status": "incomplete",
                "clean": False,
                "errors": list(dict.fromkeys(errors)),
                "processes_stopped": not blocked,
            },
            "processes": {role: identity.as_dict() for role, identity in identities.items()},
        }
        self._write_manifest(capture_dir, updates)
        if blocked:
            self._write_registry(
                {
                    "schema": "x2_sim_capture/blocked/1",
                    "capture_id": capture_id,
                    "dir": str(capture_dir),
                    "blocked": True,
                    "processes": {role: identity.as_dict() for role, identity in identities.items()},
                    "unverified_process_files": list(unverified_files),
                }
            )
        else:
            self._remove_registry_if(capture_id)

    def _schedule_timer(self, capture_dir: Path, capture_id: str, duration: float) -> ProcessIdentity:
        command = [
            sys.executable,
            str(Path(__file__).resolve()),
            "_timer",
            "--dir",
            str(capture_dir),
            "--capture-id",
            capture_id,
            "--duration",
            str(duration),
        ]
        try:
            process = subprocess.Popen(
                command,
                stdin=subprocess.DEVNULL,
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
                start_new_session=True,
            )
        except OSError as exc:
            raise RecorderError(f"could not schedule auto-stop timer: {exc}") from exc
        starttime = _proc_starttime(process.pid)
        if starttime is None:
            with contextlib.suppress(OSError):
                process.terminate()
            raise RecorderError("auto-stop timer exited before its owned identity could be recorded")
        return ProcessIdentity(
            namespace="host",
            pid=process.pid,
            starttime=starttime,
            expected="_timer",
            role="timer",
        )

    def _prepare_specs(self, options: CaptureOptions) -> tuple[dict[str, str], dict[str, str]]:
        required_values = options.required_specs
        if not required_values and os.environ.get("X2_SIM_REQUIRED_TOPICS"):
            required_values = tuple(
                item.strip() for item in os.environ["X2_SIM_REQUIRED_TOPICS"].split(",") if item.strip()
            )
        optional_values = options.optional_specs
        if not optional_values and os.environ.get("X2_SIM_OPTIONAL_TOPICS"):
            optional_values = tuple(
                item.strip() for item in os.environ["X2_SIM_OPTIONAL_TOPICS"].split(",") if item.strip()
            )
        required = normalize_topic_specs(required_values, DEFAULT_REQUIRED_TOPICS)
        optional = normalize_topic_specs(optional_values, DEFAULT_OPTIONAL_TOPICS)
        for topic in list(optional):
            if topic in required:
                optional.pop(topic)
        return required, optional

    def _preflight(
        self, required: Mapping[str, str], optional: Mapping[str, str]
    ) -> tuple[dict[str, Any], list[str], dict[str, str], dict[str, str], str]:
        environment = self.runner.check_environment([*required.values(), *optional.values()])
        type_results = environment.get("types", {})
        missing_required_types = [
            type_name
            for type_name in required.values()
            if not bool(dict(type_results).get(type_name, {}).get("ok"))
        ]
        if missing_required_types:
            details = [f"{name}: {type_results.get(name, {}).get('error', 'unavailable')}" for name in missing_required_types]
            raise RecorderError("required ROS runtime typesupport is unavailable: " + "; ".join(details))
        selected_optional: dict[str, str] = {}
        optional_status: dict[str, str] = {}
        for topic, type_name in optional.items():
            if bool(dict(type_results).get(type_name, {}).get("ok")):
                selected_optional[topic] = type_name
                optional_status[topic] = "selected"
            else:
                optional_status[topic] = "unavailable_typesupport"
        regex = regex_for_topics([*required, *selected_optional])
        graph = self.runner.topic_snapshot()
        graph_types = self.runner.topic_types([topic for topic in [*required, *selected_optional] if topic in graph])
        mismatches = [
            f"{topic}: expected {type_name}, graph reports {graph_types.get(topic)}"
            for topic, type_name in required.items()
            if topic in graph and topic in graph_types and graph_types[topic] != type_name
        ]
        if mismatches:
            raise RecorderError("required topic type mismatch: " + "; ".join(mismatches))
        return environment, graph, graph_types, optional_status, regex

    def start(self, options: CaptureOptions) -> Path:
        options.startup_timeout = ensure_finite_positive(options.startup_timeout, "startup timeout")
        options.stop_timeout = ensure_finite_positive(options.stop_timeout, "stop timeout")
        if options.require_trace and not options.trace_path:
            raise RecorderError("--require-trace requires --trace-dir/--trace-path")
        if options.duration is not None:
            options.duration = ensure_finite_duration(options.duration)
        if os.sep in options.label or (os.altsep and os.altsep in options.label) or "\0" in options.label:
            raise RecorderError("label must be a directory suffix, not a path")
        capture_dir = self.resolve_output(options.out_dir, options.label)
        self.capture_root.mkdir(parents=True, exist_ok=True)
        with RegistryLock(self.capture_root):
            registry = self._load_registry()
            if registry:
                active_dir = Path(str(registry.get("dir", "")))
                if registry.get("blocked") or registry.get("unverified_process_files"):
                    raise RecorderError(
                        f"capture registry at {active_dir} is blocked by unverified process cleanup; "
                        "run stop --dir to reconcile it before starting another capture"
                    )
                try:
                    active_processes = self._read_processes({"processes": registry.get("processes", {})})
                except RecorderError as exc:
                    raise RecorderError(
                        f"capture registry is malformed or blocked at {active_dir}; "
                        "refusing to clear it: " + str(exc)
                    ) from exc
                if not active_processes:
                    raise RecorderError(
                        f"capture registry at {active_dir} has no owned process identities; refusing to clear it"
                    )
                self._require_capture_processes(active_processes)
                states: dict[str, str] = {}
                probe_errors: list[str] = []
                for role, identity in active_processes.items():
                    try:
                        states[role] = self._state(identity)
                    except Exception as exc:
                        states[role] = "unknown"
                        probe_errors.append(f"{role}: process identity probe failed: {exc}")
                blocked = [
                    f"{role}={state}" for role, state in states.items() if state != "dead"
                ]
                if blocked or probe_errors:
                    detail = "; ".join([*blocked, *probe_errors])
                    raise RecorderError(
                        f"capture registry at {active_dir} is still owned or unverified ({detail}); "
                        "stop/finalize it before starting another capture"
                    )
                # Clearing a registry is allowed only after every recorded identity was proven dead.
                self._remove_registry_if(str(registry.get("capture_id", "")))

            if capture_dir.exists():
                if (capture_dir / "bag").exists():
                    raise RecorderError(f"capture directory already contains bag data; --force never deletes it: {capture_dir / 'bag'}")
                if not options.force:
                    raise RecorderError(f"capture directory already exists (use a new path or --force without bag/): {capture_dir}")
                if (capture_dir / "manifest.json").exists() or any(capture_dir.iterdir()):
                    raise RecorderError(f"--force only accepts an empty directory without bag/: {capture_dir}")
            capture_dir.mkdir(parents=True, exist_ok=True)
            (capture_dir / "logs").mkdir(parents=True, exist_ok=True)
            (capture_dir / "process").mkdir(parents=True, exist_ok=True)
            capture_id = f"{time.time_ns()}-{os.getpid()}"
            required, optional = self._prepare_specs(options)
            trace_source = self.source_container_path(options.trace_path) if options.trace_path else None
            manifest: dict[str, Any] = {}
            identities: dict[str, ProcessIdentity] = {}
            launched_roles: set[str] = set()
            try:
                environment, graph, graph_types, optional_status, regex = self._preflight(required, optional)
                selected_optional = {topic: optional[topic] for topic in optional if optional_status[topic] == "selected"}
                manifest = self._base_manifest(
                    capture_id=capture_id,
                    capture_dir=capture_dir,
                    options=options,
                    required=required,
                    optional=selected_optional,
                    regex=regex,
                    environment=environment,
                    trace_source=trace_source,
                )
                manifest["optional_topic_status"] = optional_status
                manifest["start_graph_topics"] = graph
                manifest["start_graph_types"] = graph_types
                manifest["start_graph_missing_required"] = [topic for topic in required if topic not in graph]
                if trace_source:
                    manifest["trace"]["before"] = self.runner.trace_snapshot(trace_source)
                atomic_write_json(capture_dir / "manifest.json", manifest)

                output_container = self.container_path(capture_dir)
                bag_container = output_container + "/bag"
                record_pid = output_container + "/process/recorder.json"
                watch_pid = output_container + "/process/watcher.json"
                record_args = self.runner.start_recorder(
                    pid_file=record_pid,
                    output=bag_container,
                    log_file=output_container + "/" + RECORD_LOG,
                    regex=regex,
                    compressed=options.compressed,
                )
                launched_roles.add("recorder")
                manifest["record_command"] = list(record_args)
                recorder = self._wait_identity(
                    capture_dir / "process/recorder.json",
                    "recorder",
                    "ros2 bag record",
                    options.startup_timeout,
                )
                identities["recorder"] = recorder
                def storage_ready() -> bool:
                    bag_dir = capture_dir / "bag"
                    # Humble writes metadata.yaml on clean recorder shutdown, so startup
                    # readiness is the opened SQLite storage file plus the owned live recorder;
                    # finalization below requires metadata.yaml and ros2 bag info.
                    return bag_dir.is_dir() and any(path.suffix == ".db3" for path in bag_dir.iterdir())

                if not wait_until(storage_ready, options.startup_timeout):
                    raise RecorderError(
                        "rosbag2 process exists but did not open SQLite storage; "
                        f"PID is not readiness ({capture_dir / 'bag'})"
                    )
                manifest["readiness"]["recorder_ready_wall_ns"] = time.time_ns()
                manifest["readiness"]["recorder_ready_monotonic_ns"] = time.monotonic_ns()
                atomic_write_json(capture_dir / "manifest.json", manifest)

                self.runner.start_watcher(
                    pid_file=watch_pid,
                    output=output_container + "/" + WATCH_FILE,
                    log_file=output_container + "/" + WATCH_LOG,
                    state_path=os.environ.get("X2_SIM_HARNESS_STATE", WATCH_STATE_DEFAULT),
                    script=str(Path(getattr(self.runner, "container_repo", str(self.repo))) / "analysis/native_capture/x2_sim_watch.py"),
                    capture_id=capture_id,
                )
                launched_roles.add("watcher")
                watcher = self._wait_identity(
                    capture_dir / "process/watcher.json",
                    "watcher",
                    "x2_sim_watch.py",
                    options.startup_timeout,
                )
                identities["watcher"] = watcher
                manifest["processes"] = {role: identity.as_dict() for role, identity in identities.items()}
                manifest["harness_watch"] = {
                    "path": WATCH_FILE,
                    "state_source": os.environ.get("X2_SIM_HARNESS_STATE", WATCH_STATE_DEFAULT),
                    "status": "running",
                    "clock_fields": ["wall_time_ns", "monotonic_ns", "wall_time_utc"],
                    "raw_state_field": "raw_state",
                }
                manifest["readiness"] = {
                    "state": "provisional",
                    "recorder_process_ready": True,
                    "storage_ready": True,
                    "recorder_ready_wall_ns": manifest.get("readiness", {}).get("recorder_ready_wall_ns"),
                    "recorder_ready_monotonic_ns": manifest.get("readiness", {}).get("recorder_ready_monotonic_ns"),
                    "required_publishers_may_be_delayed": True,
                    "required_topics_pending_final_counts": list(manifest["start_graph_missing_required"]),
                }
                marker_ok = bool(self.runner.publish_marker("capture:start"))
                manifest["markers"].append({"message": "capture:start", "delivered": marker_ok, "at_utc": utc_now()})
                if not marker_ok:
                    manifest.setdefault("warnings", []).append("capture:start marker was not delivered (marker is optional evidence)")
                manifest["phase"] = "running"
                atomic_write_json(capture_dir / "manifest.json", manifest)

                registry_value = {
                    "schema": "x2_sim_capture/running/1",
                    "capture_id": capture_id,
                    "dir": str(capture_dir),
                    "container": environment.get("container", ""),
                    "container_id": environment.get("container_id", ""),
                    "processes": {role: identity.as_dict() for role, identity in identities.items()},
                }
                self._write_registry(registry_value)
                if options.duration is not None:
                    timer = self._schedule_timer(capture_dir, capture_id, options.duration)
                    identities["timer"] = timer
                    manifest["processes"]["timer"] = timer.as_dict()
                    registry_value["processes"]["timer"] = timer.as_dict()
                    self._write_registry(registry_value)
                    atomic_write_json(capture_dir / "manifest.json", manifest)
                if not options.quiet:
                    print(f"[sim-capture] recording to {capture_dir / 'bag'}")
                    print(f"[sim-capture] marker: {Path(__file__).with_name('x2_sim_capture.sh')} mark 'event:name'")
                    print(f"[sim-capture] stop:   {Path(__file__).with_name('x2_sim_capture.sh')} stop --dir {shlex.quote(str(capture_dir))}")
                return capture_dir
            except Exception as exc:
                if not manifest:
                    # Preserve a diagnostic artifact even when environment setup failed before
                    # the normal base manifest could be built.
                    manifest = {
                        "schema": SCHEMA,
                        "phase": "failed",
                        "capture_id": capture_id,
                        "label": options.label,
                        "capture_dir": str(capture_dir),
                        "started_at_utc": utc_now(),
                        "errors": [],
                    }
                    atomic_write_json(capture_dir / "manifest.json", manifest)
                unverified_files = self._recover_start_identities(capture_dir, identities, launched_roles)
                self._rollback_start(
                    capture_dir=capture_dir,
                    capture_id=capture_id,
                    manifest=manifest,
                    identities=identities,
                    reason=str(exc),
                    unverified_files=unverified_files,
                )
                if isinstance(exc, RecorderError):
                    raise
                raise RecorderError(f"capture startup failed: {exc}") from exc

    def mark(self, message: str, *, quiet: bool = False) -> None:
        if not message:
            raise RecorderError("mark requires a non-empty message")
        with RegistryLock(self.capture_root):
            registry = self._load_registry()
            if not registry:
                raise RecorderError("no running simulation capture")
            capture_dir = Path(str(registry["dir"]))
            manifest = read_json(capture_dir / "manifest.json")
            if manifest.get("phase") != "running":
                raise RecorderError(f"capture is not running: {capture_dir} ({manifest.get('phase')})")
            recorder = self._read_processes(manifest).get("recorder")
            if recorder is None or self._state(recorder) != "alive":
                raise RecorderError("recorder is not alive; marker was not sent")
            if not self.runner.publish_marker(message):
                raise RecorderError("marker was not delivered; rosbag2 did not acknowledge the one-shot publisher")
            manifest.setdefault("markers", []).append({"message": message, "delivered": True, "at_utc": utc_now()})
            atomic_write_json(capture_dir / "manifest.json", manifest)
            if not quiet:
                print(f"[sim-capture] marked {message}")

    def _trace_validate(self, trace_dir: Path, source: str) -> dict[str, Any]:
        if not trace_dir.exists():
            return {"status": "unavailable", "source": source, "files": []}
        try:
            files = sorted(p for p in trace_dir.rglob("*") if p.is_file())
        except OSError as exc:
            return {"status": "unavailable", "source": source, "files": [], "errors": [str(exc)]}
        try:
            sizes = [(path, path.stat().st_size) for path in files]
        except OSError as exc:
            return {"status": "unavailable", "source": source, "files": [], "errors": [str(exc)]}
        if not files or not any(size for _path, size in sizes):
            return {"status": "empty", "source": source, "files": [str(p.relative_to(trace_dir)) for p in files]}
        metadata = [p for p in files if p.name.endswith(".metadata.json")]
        records = [p for p in files if p.name.endswith(".jsonl")]
        if not metadata and not records:
            return {
                "status": "unverified_file",
                "source": source,
                "files": [str(p.relative_to(trace_dir)) for p in files],
                "note": "explicit trace input was copied but is not the controller x2_inference_trace JSONL format",
            }
        invalid: list[str] = []
        metadata_names = {p.name for p in metadata}
        for record_path in records:
            expected_meta = record_path.with_name(record_path.name[: -len(".jsonl")] + ".metadata.json").name
            if expected_meta not in metadata_names:
                invalid.append(f"{record_path.name}: orphan JSONL without metadata")
        valid_pairs = 0
        for meta in metadata:
            try:
                value = json.loads(meta.read_text(encoding="utf-8"))
                if not isinstance(value, Mapping):
                    invalid.append(f"{meta.name}: metadata JSON is not an object")
                    continue
                schema = value.get("schema")
                if not isinstance(schema, str) or not schema.startswith("x2_inference_trace_"):
                    invalid.append(f"{meta.name}: unexpected schema {schema!r}")
                    continue
                record_path = meta.with_name(meta.name[: -len(".metadata.json")] + ".jsonl")
                if not record_path.exists() or record_path.stat().st_size == 0:
                    invalid.append(f"{meta.name}: paired non-empty JSONL is missing")
                    continue
                lines = record_path.read_text(encoding="utf-8").splitlines()
                nonblank = [line for line in lines if line.strip()]
                if not nonblank:
                    invalid.append(f"{record_path.name}: JSONL has no nonblank records")
                    continue
                row_invalid = False
                for line_no, line in enumerate(nonblank, 1):
                    try:
                        row = json.loads(line)
                    except json.JSONDecodeError:
                        invalid.append(f"{record_path.name}:{line_no}: invalid JSON (possible truncation)")
                        row_invalid = True
                        break
                    if not isinstance(row, Mapping) or "snapshot_id" not in row:
                        invalid.append(f"{record_path.name}:{line_no}: trace row has inappropriate shape")
                        row_invalid = True
                        break
                if not row_invalid:
                    valid_pairs += 1
            except (OSError, UnicodeDecodeError, json.JSONDecodeError) as exc:
                invalid.append(f"{meta.name}: {exc}")
        status = "validated" if valid_pairs and not invalid else ("truncated_or_mismatched" if invalid else "partial_schema")
        return {
            "status": status,
            "source": source,
            "files": [str(p.relative_to(trace_dir)) for p in files],
            "validated_pairs": valid_pairs,
            "errors": invalid,
        }

    def _capture_trace(
        self, capture_dir: Path, manifest: Mapping[str, Any], options: CaptureOptions, errors: list[str]
    ) -> dict[str, Any]:
        source = manifest.get("trace", {}).get("source")
        if not source:
            return {"requested": False, "status": "not_requested", "source": None, "files": []}
        try:
            before = manifest.get("trace", {}).get("before", {})
            after = self.runner.trace_snapshot(str(source))
        except (OSError, RecorderError) as exc:
            result = {"requested": True, "status": "unavailable", "source": source, "error": str(exc)}
            if options.require_trace:
                errors.append("required inference trace could not be inspected")
            return result
        destination_host = capture_dir / "trace"
        destination_container = self.container_path(destination_host)
        try:
            copy_result = self.runner.copy_trace(str(source), destination_container)
            after_copy = self.runner.trace_snapshot(str(source))
        except (OSError, RecorderError) as exc:
            result = {"requested": True, "status": "unavailable", "source": source, "error": str(exc)}
            if options.require_trace:
                errors.append("required inference trace could not be copied")
            return result
        copy_error = copy_result.get("error") if isinstance(copy_result, Mapping) else "trace copy result is not a mapping"
        stable = after == after_copy
        before_files = dict(before.get("files", {})) if isinstance(before, Mapping) else {}
        after_exists = bool(after.get("exists")) if isinstance(after, Mapping) else False
        after_files = dict(after.get("files", {})) if isinstance(after, Mapping) else {}
        rotated = []
        changed_existing = []
        for name, value in after_files.items():
            prior = before_files.get(name)
            if prior and int(value.get("bytes", 0)) < int(prior.get("bytes", 0)):
                rotated.append(name)
            elif prior and value != prior:
                changed_existing.append(name)
        source_kind = str(after.get("kind", "missing")) if isinstance(after, Mapping) else "error"
        # A trace directory contains unique controller trace files in the supported format. Do
        # not silently mix prior trials: remove files whose names existed at start. A single
        # explicitly supplied file is retained as a complete snapshot and marked unsliced.
        removed_prior = []
        if source_kind == "directory" and destination_host.is_dir():
            for path in sorted(p for p in destination_host.rglob("*") if p.is_file()):
                rel = str(path.relative_to(destination_host))
                if rel in before_files:
                    path.unlink()
                    removed_prior.append(rel)
        scope = "new_files_only" if source_kind == "directory" else "explicit_file_snapshot_unsliced"
        if copy_error:
            result = {
                "requested": True,
                "status": "copy_failed",
                "source": source,
                "before": before,
                "after": after,
                "copy": copy_result,
                "scope": scope,
            }
        elif not after_exists or not after_files:
            result = {
                "requested": True,
                "status": "unavailable",
                "source": source,
                "before": before,
                "after": after,
                "scope": scope,
            }
        elif not stable:
            result = {"requested": True, "status": "unstable", "source": source, "before": before, "after": after_copy, "copy": copy_result, "scope": scope}
        elif rotated or (source_kind == "directory" and changed_existing):
            result = {
                "requested": True,
                "status": "rotated_or_truncated",
                "source": source,
                "before": before,
                "after": after,
                "rotated_files": rotated,
                "changed_existing_files": changed_existing,
                "copy": copy_result,
                "scope": scope,
            }
        else:
            result = {
                "requested": True,
                "status": "copied",
                "source": source,
                "before": before,
                "after": after,
                "copy": copy_result,
                "scope": scope,
                "excluded_prior_files": removed_prior,
            }
        validation = self._trace_validate(destination_host, str(source))
        result["validation"] = validation
        if options.require_trace and (
            result.get("status") != "copied" or validation.get("status") != "validated"
        ):
            errors.append(
                "required inference trace was not validated: "
                f"copy={result.get('status')} schema={validation.get('status')}"
            )
        return result

    def _watch_summary(self, capture_dir: Path, errors: list[str]) -> dict[str, Any]:
        path = capture_dir / WATCH_FILE
        if not path.is_file():
            errors.append("harness watcher sidecar is missing")
            return {"path": WATCH_FILE, "status": "missing", "samples": 0, "state_present_samples": 0, "state_absent_samples": 0}
        samples = 0
        present = 0
        absent = 0
        invalid = 0
        for line in path.read_text(encoding="utf-8", errors="replace").splitlines():
            if not line.strip():
                continue
            try:
                value = json.loads(line)
                samples += 1
                if value.get("raw_state") is None:
                    absent += 1
                else:
                    present += 1
            except json.JSONDecodeError:
                invalid += 1
        if invalid:
            errors.append(f"harness watcher sidecar contains {invalid} invalid JSON lines")
        if samples == 0:
            errors.append("harness watcher sidecar has no samples")
        return {
            "path": WATCH_FILE,
            "status": "ok" if samples and not invalid else "incomplete",
            "samples": samples,
            "state_present_samples": present,
            "state_absent_samples": absent,
            "clock_fields": ["wall_time_ns", "monotonic_ns", "wall_time_utc"],
            "raw_state_field": "raw_state",
            "note": "raw simulator state only; no contact/slip or policy identity is inferred",
        }

    def _hash_capture(self, capture_dir: Path) -> tuple[dict[str, dict[str, Any]], int]:
        files: dict[str, dict[str, Any]] = {}
        total = 0
        for path in sorted(p for p in capture_dir.rglob("*") if p.is_file()):
            rel = path.relative_to(capture_dir)
            if rel == Path("manifest.json") or path.name.startswith(".manifest.json.tmp"):
                continue
            digest = sha256_file(path)
            size = path.stat().st_size
            files[str(rel)] = {"sha256": digest, "bytes": size}
            total += size
        return files, total

    def _probe_owned_processes(
        self, identities: Mapping[str, ProcessIdentity], errors: list[str]
    ) -> dict[str, str]:
        states: dict[str, str] = {}
        for role, identity in identities.items():
            try:
                state = self._state(identity)
            except Exception as exc:
                state = "unknown"
                errors.append(f"could not verify {role} termination: {exc}")
            states[role] = state
            if state != "dead":
                errors.append(f"{role} termination is unconfirmed ({state})")
        return states

    def _stable_capture(
        self, capture_dir: Path, timeout: float = 3.0, quiet_interval: float = 0.25
    ) -> bool:
        timeout = ensure_finite_positive(timeout, "stability timeout")
        quiet_interval = ensure_finite_positive(quiet_interval, "stability quiet interval")
        if quiet_interval > timeout:
            quiet_interval = timeout
        try:
            previous = file_signatures(capture_dir)
        except (OSError, IOError):
            return False
        deadline = time.monotonic() + timeout
        while True:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                return False
            time.sleep(min(quiet_interval, remaining))
            try:
                current = file_signatures(capture_dir)
            except (OSError, IOError):
                return False
            if current != previous:
                return False
            return True

    def _retain_blocked_registry(
        self,
        capture_dir: Path,
        capture_id: str,
        registry: Mapping[str, Any] | None,
        manifest: Mapping[str, Any],
        reason: str,
    ) -> None:
        raw_processes: Any = registry.get("processes", {}) if registry else manifest.get("processes", {})
        if not isinstance(raw_processes, Mapping):
            raw_processes = {}
        try:
            self._write_registry(
                {
                    "schema": "x2_sim_capture/blocked/1",
                    "capture_id": capture_id,
                    "dir": str(capture_dir),
                    "blocked": True,
                    "unverified_process_files": [reason],
                    "processes": dict(raw_processes),
                }
            )
        except Exception as exc:
            raise RecorderError(f"{reason}; could not preserve blocked registry: {exc}") from exc

    def stop(self, *, directory: str | None = None, quiet: bool = False, timer_token: str | None = None) -> Path:
        with RegistryLock(self.capture_root):
            registry = self._load_registry()
            if directory:
                capture_dir = self.resolve_info_path(directory)
            elif registry:
                capture_dir = Path(str(registry.get("dir", ""))).resolve(strict=False)
            else:
                raise RecorderError("no running capture; pass --dir DIR")
            if not capture_dir.is_dir():
                raise RecorderError(f"capture directory does not exist: {capture_dir}")
            manifest_path = capture_dir / "manifest.json"
            if not manifest_path.exists():
                raise RecorderError(f"capture manifest is missing: {manifest_path}")
            manifest = read_json(manifest_path)
            capture_id = str(manifest.get("capture_id", ""))
            if timer_token and capture_id != timer_token:
                # Old timers are harmless no-ops; they must never touch a newer capture.
                return capture_dir
            if registry and (registry.get("blocked") or registry.get("unverified_process_files")):
                raise RecorderError(
                    f"capture registry at {capture_dir} contains unverified cleanup state; "
                    "refusing to clear it"
                )
            if manifest.get("phase") == "finalized":
                if not quiet:
                    print(f"[sim-capture] already finalized: {capture_dir}")
                return capture_dir
            if registry and str(registry.get("dir")) != str(capture_dir):
                raise RecorderError(
                    f"running registry names a different capture ({registry.get('dir')}); "
                    "refusing to stop it through another --dir"
                )
            if timer_token and registry and registry.get("capture_id") != timer_token:
                return capture_dir
            if registry and registry.get("capture_id") not in (None, capture_id):
                raise RecorderError(
                    "running-capture registry identity does not match manifest; refusing to stop"
                )
            options_value = manifest.get("options", {})
            if not isinstance(options_value, Mapping):
                raise RecorderError("capture options are malformed; refusing unbounded cleanup")
            stop_timeout = ensure_finite_positive(
                options_value.get("stop_timeout_s", 30.0), "stop timeout"
            )
            try:
                identities = self._read_processes(manifest)
                if registry:
                    registry_processes = self._read_processes(
                        {"processes": registry.get("processes", {})}
                    )
                    for role, identity in registry_processes.items():
                        identities.setdefault(role, identity)
                self._require_capture_processes(identities)
            except RecorderError as exc:
                self._retain_blocked_registry(capture_dir, capture_id, registry, manifest, str(exc))
                raise
            cleanup_identities = {
                role: identity for role, identity in identities.items()
                if not (timer_token and role == "timer")
            }
            updates = {"phase": "stopping"}
            manifest = self._write_manifest(capture_dir, updates)
            errors_raw = manifest.get("errors", [])
            errors: list[str] = list(errors_raw) if isinstance(errors_raw, list) else ["manifest errors field is malformed"]

            # The timer has no ROS state and is stopped first; holding RegistryLock prevents it
            # from entering a concurrent stop until this finalization owns the capture.
            self._stop_owned(identities.get("timer") if not timer_token else None, initial_signal=signal.SIGTERM, timeout=2.0, role="timer", errors=errors)
            self._stop_owned(
                cleanup_identities.get("recorder"), initial_signal=signal.SIGINT, timeout=stop_timeout, role="recorder", errors=errors
            )
            self._stop_owned(cleanup_identities.get("watcher"), initial_signal=signal.SIGTERM, timeout=5.0, role="watcher", errors=errors)
            for role, identity in cleanup_identities.items():
                if role not in {"timer", "recorder", "watcher"}:
                    self._stop_owned(identity, initial_signal=signal.SIGTERM, timeout=2.0, role=role, errors=errors)

            bag = capture_dir / "bag"
            bag_info_text = ""
            if not bag.is_dir() or not (bag / "metadata.yaml").is_file():
                errors.append("rosbag2 metadata is missing after recorder termination")
            else:
                try:
                    rc, bag_info_text = self.runner.bag_info(self.container_path(bag))
                except (OSError, RecorderError) as exc:
                    rc, bag_info_text = 1, f"bag info unavailable: {exc}\n"
                atomic_write_text(capture_dir / "bag_info.txt", bag_info_text)
                if rc != 0:
                    errors.append("ros2 bag info failed after recorder termination")
            actual_topics = parse_bag_info(bag_info_text)
            required = {
                str(item["name"]): str(item["type"])
                for item in manifest.get("required_topics", [])
                if isinstance(item, Mapping) and item.get("name")
            }
            missing: list[str] = []
            for topic, expected_type in required.items():
                value = actual_topics.get(topic)
                if value is None:
                    missing.append(topic)
                    errors.append(f"required topic has no recorded messages: {topic}")
                elif int(value.get("count", 0)) <= 0:
                    missing.append(topic)
                    errors.append(f"required topic recorded zero messages: {topic}")
                elif value.get("type") != expected_type:
                    missing.append(topic)
                    errors.append(f"required topic type in bag differs for {topic}: {value.get('type')} != {expected_type}")

            trace = self._capture_trace(capture_dir, manifest, options=CaptureOptions(
                require_trace=bool(options_value.get("require_trace")),
            ), errors=errors)
            watch = self._watch_summary(capture_dir, errors)
            manifest = self._write_manifest(
                capture_dir,
                {
                    "processes": {role: identity.as_dict() for role, identity in identities.items()},
                    "actual_topics": actual_topics,
                    "missing_required_topics": missing,
                    "trace": trace,
                    "harness_watch": watch,
                    "bag_info_exit_status": 0 if bag_info_text and not any("bag info failed" in e for e in errors) else 1,
                },
            )

            cleanup_states = self._probe_owned_processes(cleanup_identities, errors)
            all_cleanup_dead = all(state == "dead" for state in cleanup_states.values())

            if all_cleanup_dead:
                if not self._stable_capture(capture_dir):
                    errors.append("capture files did not become stable during the required quiet interval")
                try:
                    pre_hash_signatures = file_signatures(capture_dir)
                except (OSError, IOError) as exc:
                    pre_hash_signatures = {}
                    errors.append(f"capture signature probe before hashing failed: {exc}")
                try:
                    files, total = self._hash_capture(capture_dir)
                except (OSError, IOError) as exc:
                    files, total = {}, 0
                    errors.append(f"capture hashing failed: {exc}")
                try:
                    post_hash_signatures = file_signatures(capture_dir)
                except (OSError, IOError) as exc:
                    post_hash_signatures = {}
                    errors.append(f"capture signature probe after hashing failed: {exc}")
                if post_hash_signatures != pre_hash_signatures:
                    errors.append("capture files changed during hashing; finalization is incomplete")
            else:
                files, total = {}, 0
                errors.append("capture files were not hashed because owned process termination is unconfirmed")

            # Probe every owned identity again after hashing and before deciding success. This
            # catches a late PID/container identity change and ensures no error can be appended
            # after success/phase has been computed.
            cleanup_states = self._probe_owned_processes(cleanup_identities, errors)
            all_cleanup_dead = all(state == "dead" for state in cleanup_states.values())
            registry_needed = not all_cleanup_dead
            registry_error = None
            if registry_needed:
                try:
                    self._write_registry(
                        {
                            "schema": "x2_sim_capture/blocked/1",
                            "capture_id": capture_id,
                            "dir": str(capture_dir),
                            "container": manifest.get("container", ""),
                            "blocked": True,
                            "processes": {role: identity.as_dict() for role, identity in identities.items()},
                        }
                    )
                except Exception as exc:
                    registry_error = f"could not preserve blocked running-capture registry: {exc}"
                    errors.append(registry_error)
            else:
                try:
                    self._remove_registry_if(capture_id)
                except Exception as exc:
                    registry_error = f"could not clear confirmed-dead running-capture registry: {exc}"
                    errors.append(registry_error)

            success = not errors
            final_phase = "finalized" if success else "incomplete"
            timer_self_exempted = bool(timer_token and "timer" in identities)
            finalization = {
                "status": "complete" if success else "incomplete",
                "clean": success,
                "errors": list(dict.fromkeys(errors)),
                "required_topics_satisfied": not missing,
                "processes_stopped": all_cleanup_dead,
                "process_states": {
                    **cleanup_states,
                    **({"timer": "self-exempted"} if timer_self_exempted else {}),
                },
                "timer_self_exempted": timer_self_exempted,
                "registry_retained": registry_needed,
                "storage_stable": not any("stable" in error or "changed during hashing" in error for error in errors),
            }
            manifest = self._write_manifest(
                capture_dir,
                {
                    "phase": final_phase,
                    "stopped_at_utc": utc_now(),
                    "stopped_wall_ns": time.time_ns(),
                    "stopped_monotonic_ns": time.monotonic_ns(),
                    "files": files,
                    "bytes": total,
                    "errors": list(dict.fromkeys(errors)),
                    "finalization": finalization,
                },
            )
            if not quiet:
                if success:
                    print(f"[sim-capture] finalized {capture_dir}")
                else:
                    print(f"[sim-capture] incomplete capture retained at {capture_dir}", file=sys.stderr)
                    for error in list(dict.fromkeys(errors)):
                        print(f"  - {error}", file=sys.stderr)
            if not success:
                raise IncompleteCapture(f"capture did not finalize cleanly: {capture_dir}")
            return capture_dir

    def info(self, directory: str | None = None) -> None:
        registry = self._load_registry()
        if directory:
            capture_dir = self.resolve_info_path(directory)
        elif registry:
            capture_dir = Path(str(registry.get("dir", ""))).resolve(strict=False)
        else:
            raise RecorderError("pass a capture directory")
        manifest_path = capture_dir / "manifest.json"
        if not manifest_path.exists():
            raise RecorderError(f"manifest missing: {manifest_path}")
        print(json.dumps(read_json(manifest_path), indent=2, sort_keys=True))
        bag_info = capture_dir / "bag_info.txt"
        if bag_info.exists():
            print("\n--- bag_info.txt ---")
            print(bag_info.read_text(encoding="utf-8", errors="replace"), end="")
        record_log = capture_dir / RECORD_LOG
        if record_log.exists():
            print("\n--- record log tail ---")
            lines = record_log.read_text(encoding="utf-8", errors="replace").splitlines()
            print("\n".join(lines[-20:]))


def _env_path(name: str, default: str) -> str:
    value = os.environ.get(name)
    return value if value is not None and value != "" else default


def build_runner(repo: Path) -> DockerRunner:
    return DockerRunner(
        container=_env_path("X2_CONTAINER", "x2-humble"),
        docker=_env_path("X2_SIM_CAPTURE_DOCKER", "docker"),
        container_repo=_env_path("X2_SIM_CONTAINER_REPO", "/work/x2_docker"),
        workspace_setup=os.environ.get("X2_SIM_WORKSPACE_SETUP") or "$HOME/ws/install/setup.bash",
        user=_env_path("X2_SIM_CONTAINER_USER", "dev"),
        workdir=_env_path("X2_SIM_CONTAINER_WORKDIR", "/work/x2_docker"),
        ros_env={
            key: value
            for key, value in {
                "ROS_LOCALHOST_ONLY": os.environ.get("X2_SIM_ROS_LOCALHOST_ONLY"),
                "ROS_DOMAIN_ID": os.environ.get("X2_SIM_ROS_DOMAIN_ID"),
            }.items()
            if value is not None
        },
    )


def _build_options(args: argparse.Namespace) -> CaptureOptions:
    required = tuple(args.required_topic or ())
    optional = tuple(args.optional_topic or ())
    trace = args.trace_dir or args.trace_path
    if args.require_trace and not trace:
        raise RecorderError("--require-trace requires --trace-dir/--trace-path")
    return CaptureOptions(
        label=args.label or "",
        out_dir=args.out_dir,
        duration=ensure_finite_duration(args.duration),
        compressed=bool(args.compress),
        force=bool(args.force),
        quiet=bool(args.quiet),
        trace_path=trace,
        require_trace=bool(args.require_trace),
        required_specs=required,
        optional_specs=optional,
        startup_timeout=ensure_finite_positive(args.startup_timeout, "startup timeout"),
        stop_timeout=ensure_finite_positive(args.stop_timeout, "stop timeout"),
    )


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Record X2 simulation HAL streams through an already-running ROS 2 container.",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=(
            "Relative output/info paths are resolved from the repository root. The default runner\n"
            "uses docker exec only; it never starts, stops, rebuilds or restarts x2-humble.\n"
            "Required channels are checked from final ros2 bag info counts, not recorder PID presence."
        ),
    )
    sub = parser.add_subparsers(dest="command", required=True)
    sub.add_parser("check", help="verify container, sourced AimDK typesupport and graph snapshot")
    start = sub.add_parser("start", help="start a regex-discovery capture")
    start.add_argument("--label", default="")
    start.add_argument("--out-dir", "--dir", dest="out_dir")
    start.add_argument("--duration")
    start.add_argument("--compress", action="store_true")
    start.add_argument("--force", action="store_true", help="only reuse an empty directory without bag/")
    start.add_argument("--quiet", action="store_true")
    start.add_argument("--trace-dir", help="explicit controller diagnostic-trace directory/file in the container")
    start.add_argument("--trace-path", help=argparse.SUPPRESS)
    start.add_argument("--require-trace", action="store_true")
    start.add_argument("--required-topic", action="append", help="TOPIC or TOPIC=package/msg/Type; repeatable")
    start.add_argument("--optional-topic", action="append", help="TOPIC or TOPIC=package/msg/Type; repeatable")
    start.add_argument("--startup-timeout", default=20.0, type=timeout_argument)
    start.add_argument("--stop-timeout", default=30.0, type=timeout_argument)
    stop = sub.add_parser("stop", help="stop owned processes and finalize, or report incomplete")
    stop.add_argument("--dir")
    stop.add_argument("--quiet", action="store_true")
    info = sub.add_parser("info", help="show manifest, bag info and recorder log tail")
    info.add_argument("directory", nargs="?")
    info.add_argument("--dir", dest="directory_option")
    mark = sub.add_parser("mark", help="publish an event marker through the container")
    mark.add_argument("message")
    mark.add_argument("--quiet", action="store_true")
    timer = sub.add_parser("_timer", help=argparse.SUPPRESS)
    timer.add_argument("--dir", required=True)
    timer.add_argument("--capture-id", required=True)
    timer.add_argument("--duration", required=True, type=float)
    return parser


def _check_command(lifecycle: CaptureLifecycle, quiet: bool) -> int:
    required, optional = lifecycle._prepare_specs(CaptureOptions())
    environment, graph, graph_types, optional_status, regex = lifecycle._preflight(required, optional)
    if not quiet:
        print(f"container: {environment.get('container')} ({environment.get('container_id')})")
        print(f"workspace setup: {environment.get('workspace_setup')}")
        print("runtime typesupport: verified JointCommandArray/JointStateArray via import + serialization")
        print(f"topic regex (no --all): {regex}")
        missing = [topic for topic in required if topic not in graph]
        if missing:
            print("required topics currently absent (allowed to appear after start):")
            for topic in missing:
                print(f"  - {topic}")
        else:
            print("all required topics are currently visible")
        mismatches = [topic for topic in required if topic in graph_types and graph_types[topic] != required[topic]]
        if mismatches:
            raise RecorderError("required topic type mismatch: " + ", ".join(mismatches))
        print("optional topic status:")
        for topic, status in optional_status.items():
            print(f"  {status:24s} {topic}")
        print("check complete; no simulator/controller was launched")
    return 0


def _timer_main(args: argparse.Namespace, lifecycle: CaptureLifecycle) -> int:
    # time.sleep is inside the bounded, owned application timer; it does not poll a shell process.
    time.sleep(ensure_finite_duration(args.duration) or 0.0)
    try:
        lifecycle.stop(directory=args.dir, quiet=True, timer_token=args.capture_id)
    except IncompleteCapture:
        return 1
    except RecorderError:
        return 1
    return 0


def main(argv: Sequence[str] | None = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    repo = Path(os.environ.get("X2_SIM_REPO", Path(__file__).resolve().parents[2])).resolve()
    capture_root = Path(os.environ.get("X2_SIM_CAPTURE_ROOT", str(repo / "logs/sim_capture"))).resolve()
    runner = build_runner(repo)
    lifecycle = CaptureLifecycle(repo=repo, capture_root=capture_root, runner=runner, watcher_script=Path(__file__).with_name("x2_sim_watch.py"))
    try:
        if args.command == "check":
            return _check_command(lifecycle, quiet=False)
        if args.command == "start":
            options = _build_options(args)
            lifecycle.start(options)
            return 0
        if args.command == "mark":
            lifecycle.mark(args.message, quiet=args.quiet)
            return 0
        if args.command == "stop":
            lifecycle.stop(directory=args.dir, quiet=args.quiet)
            return 0
        if args.command == "info":
            lifecycle.info(args.directory_option or args.directory)
            return 0
        if args.command == "_timer":
            return _timer_main(args, lifecycle)
        parser.error(f"unknown command {args.command}")
    except IncompleteCapture as exc:
        if not getattr(args, "quiet", False):
            print(f"[sim-capture] error: {exc}", file=sys.stderr)
        return 1
    except RecorderError as exc:
        print(f"[sim-capture] error: {exc}", file=sys.stderr)
        return 2
    except KeyboardInterrupt:
        print("[sim-capture] interrupted; use stop --dir to finalize the owned capture", file=sys.stderr)
        return 130
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
