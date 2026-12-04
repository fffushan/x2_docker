#!/usr/bin/env python3
"""Timestamp the simulator harness state without interpreting it.

This process intentionally records wall and monotonic clocks plus the raw contents of the shim's
state file.  It does not infer contact, slip, policy identity or any controller event from that
text.  SIGINT/SIGTERM handlers are real Python handlers so a container signal reaches the owned
watcher even when a shell launcher inherited an ignored SIGINT disposition.
"""
from __future__ import annotations

import argparse
import datetime as dt
import json
import os
import signal
import sys
import time
from pathlib import Path


stopping = False


def _stop(_signum, _frame) -> None:
    global stopping
    stopping = True


def _starttime(pid: int) -> int:
    text = Path(f"/proc/{pid}/stat").read_text()
    _comm, rest = text.rsplit(") ", 1)
    return int(rest.split()[19])


def _atomic_identity(path: Path, capture_id: str) -> None:
    value = {"pid": os.getpid(), "starttime": _starttime(os.getpid()), "capture_id": capture_id}
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_name(f".{path.name}.tmp.{os.getpid()}")
    with temporary.open("w", encoding="utf-8") as fh:
        json.dump(value, fh, sort_keys=True)
        fh.write("\n")
        fh.flush()
        os.fsync(fh.fileno())
    os.replace(temporary, path)


def _utc() -> str:
    return dt.datetime.now(dt.timezone.utc).isoformat(timespec="milliseconds").replace("+00:00", "Z")


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--pid-file", required=True)
    parser.add_argument("--state-path", required=True)
    parser.add_argument("--output", required=True)
    parser.add_argument("--capture-id", required=True)
    parser.add_argument("--interval", type=float, default=0.1)
    args = parser.parse_args(argv)
    if args.interval <= 0:
        parser.error("--interval must be greater than zero")
    signal.signal(signal.SIGINT, _stop)
    signal.signal(signal.SIGTERM, _stop)
    output = Path(args.output)
    output.parent.mkdir(parents=True, exist_ok=True)
    _atomic_identity(Path(args.pid_file), args.capture_id)
    try:
        with output.open("a", encoding="utf-8") as stream:
            while not stopping:
                wall_ns = time.time_ns()
                mono_ns = time.monotonic_ns()
                state_file = Path(args.state_path)
                try:
                    raw = state_file.read_text(encoding="utf-8", errors="replace").rstrip("\n")
                except FileNotFoundError:
                    raw = None
                except OSError as exc:
                    raw = f"<read-error:{type(exc).__name__}:{exc}>"
                row = {
                    "wall_time_utc": _utc(),
                    "wall_time_ns": wall_ns,
                    "monotonic_ns": mono_ns,
                    "state_path": args.state_path,
                    "raw_state": raw,
                }
                stream.write(json.dumps(row, sort_keys=True) + "\n")
                stream.flush()
                time.sleep(args.interval)
    except OSError as exc:
        print(f"watcher output failed: {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
