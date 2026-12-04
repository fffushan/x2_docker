#!/usr/bin/env python3
"""Simulator-shim heartbeat probe (read-only).

What this measures
------------------
The bandhook shim writes /tmp/x2_hook_state from inside the simulator's mj_step path at about
20 Hz (shim/bandhook.c: STATE_HZ 20, write_state).  This probe samples that file and records:

  * the file's mtime_ns and the complete state line, when a complete line is visible;
  * the interval between two consecutive state-file updates;
  * an open silence: how long the file has stayed unmodified;
  * when the file is absent or unreadable.

Claim limits
------------
A record here describes this file only.  It is NOT a publisher-timing measurement, NOT a
DDS/transport measurement, and NOT proof of a root cause.  A STALE record is a gap in the
shim's heartbeat; it does not show that the machine paused, that the simulator stalled, or
why any sensor was late.  A MISSING record means no heartbeat was visible at that sample,
i.e. unknown / not measured.

Read-only and bounded
---------------------
The state file is opened read-only and is never written, truncated, or renamed.  The probe
never signals or kills a process.  Its own output is created with O_EXCL, so an earlier
session's log is never reused, and logging stops at MAX_RECORDS, MAX_BYTES or MAX_SECONDS,
whichever comes first; STOP carries the reason.

Record format
-------------
    <epoch .3f> mono=<.3f> utc8=<UTC+8 ISO-8601 ms> <KIND> key=value ...
    mtime_ns=<ns|-> state="<line>"

Kinds: START, HEARTBEAT, MISSING, STALE, STOP, ERROR.

  START     the probe began: poll period, gap threshold and run limit.
  HEARTBEAT a complete state line was read (changed=1, with interval_ms when a previous
            update exists), or the unchanged state was re-emitted (changed=0).
  MISSING   no complete state line at this sample: reason=absent|unreadable|empty|incomplete.
            This is unknown/not measured, never a harness error and never a fault claim.
  STALE     reason=interval  the completed interval between two updates is above the
            threshold; reason=no_update  the file has stayed unmodified past the threshold.
  STOP      normal end: signal, record limit, byte limit or time limit.
  ERROR     the probe itself failed.

The output path and the state path can be overridden with --out and --state.  The self-test
(--selftest) uses no clock and no running simulator; it tests the parser, the UTC+8
timestamp, the record format and the heartbeat-gap logic against a committed fixture.
"""
import argparse
import datetime
import os
import signal
import sys
import tempfile
import time

STATE_PATH = "/tmp/x2_hook_state"
DEFAULT_NAME = "hook.log"
SAMPLE_S = 0.02              # 50 Hz polling: two samples per nominal 20 Hz shim update
GAP_THRESH_MS = 150.0        # three nominal 50 ms periods; see the comment in HeartbeatTracker
REEMIT_S = 1.0               # re-emit an unchanged state, so a silent log is unambiguous
MISSING_REPEAT_S = 5.0       # rate limit for one absence streak
MAX_RECORDS = 100_000
MAX_BYTES = 8 * 1024 * 1024
MAX_SECONDS = 3600.0
MAX_STATE_BYTES = 4096
# Fields the shim always writes (write_state in shim/bandhook.c).  Extra fields are accepted,
# so a newer shim does not break the parser.
REQUIRED_STATE_FIELDS = ("time", "step", "mode", "ready")
MANDATORY_FIELDS = ("mtime_ns", "state")
UTC8 = datetime.timezone(datetime.timedelta(hours=8))
STOP = {"reason": None}


def utc8_text(epoch):
    """UTC+8 display time with millisecond resolution, from a wall-clock epoch."""
    return datetime.datetime.fromtimestamp(epoch, UTC8).isoformat(timespec="milliseconds")


def parse_state_line(text):
    """Return the key=value fields of one complete shim state line, else None.

    The shim truncates the file with fopen("w") and writes one buffered line before fclose,
    so a reader can catch an empty file or a partial line.  A line is complete only when it
    ends with a newline, every token is key=value, and the fields the shim always writes are
    present and numeric where they must be.
    """
    if not text or not text.endswith("\n"):
        return None
    fields = {}
    for token in text.split():
        name, sep, value = token.partition("=")
        if not sep or not name:
            return None
        fields[name] = value
    if any(name not in fields for name in REQUIRED_STATE_FIELDS):
        return None
    try:
        float(fields["time"])
        int(fields["step"])
    except ValueError:
        return None
    return fields


def state_field(text):
    """The complete state line as one quoted record field."""
    return '"%s"' % " ".join(text.split())


def record_state(line):
    """Return the state field of a record, or None.  Used by the self-test."""
    _, sep, tail = line.partition(' state="')
    if not sep:
        return None
    state, sep, _ = tail.rpartition('"\n')
    return state if sep else None


def record_line(epoch, mono, kind, fields):
    """One record line.  mtime_ns and the state field are always present and always last."""
    parts = ["%.3f" % epoch, "mono=%.3f" % mono, "utc8=%s" % utc8_text(epoch), kind]
    for name, value in fields.items():
        if name not in MANDATORY_FIELDS:
            parts.append("%s=%s" % (name, value))
    for name in MANDATORY_FIELDS:
        parts.append("%s=%s" % (name, fields.get(name, "-")))
    return " ".join(parts) + "\n"


def classify_interval(interval_ms, threshold_ms=GAP_THRESH_MS):
    """HEARTBEAT for an interval at or below the threshold, STALE above it."""
    return "STALE" if interval_ms > threshold_ms else "HEARTBEAT"


def read_state(path, attempts=3):
    """Read one snapshot of the state file: (mtime_ns, size, text, reason).

    reason is None when the file was read, else "absent" or "unreadable".  A concurrent shim
    write can change the file between the stat and the read, so the snapshot is retried when
    the change key moves mid-read.
    """
    before = None
    after = None
    text = ""
    for _ in range(attempts):
        try:
            before = os.stat(path)
            with open(path, "rb") as handle:      # read-only: never truncates the shim file
                text = handle.read(MAX_STATE_BYTES).decode("utf-8", "replace")
                after = os.fstat(handle.fileno())
        except FileNotFoundError:
            return None, 0, None, "absent"
        except OSError:
            return None, 0, None, "unreadable"
        if (before.st_mtime_ns, before.st_size) == (after.st_mtime_ns, after.st_size):
            return after.st_mtime_ns, after.st_size, text, None
    return after.st_mtime_ns, after.st_size, text, None


class HeartbeatTracker:
    """Turn successive state-file samples into records.

    observe() takes the monotonic sample time and one read_state() result and returns a list
    of (kind, fields).  It holds no clock and touches no file, so the self-test can drive it
    with fixed values.

    The gap threshold is 150 ms: three nominal 50 ms periods.  That is above ordinary
    container scheduling jitter and below the multi-hundred-millisecond gaps this evidence
    targets.  The comparison is strict (>), so an interval of exactly 150 ms is not a gap.
    A gap above the threshold is a fact about this file's update interval.  It is not called
    a pause, a stall, or a root cause.  Shorter intervals are still visible as interval_ms
    on the HEARTBEAT record, so the threshold changes only which records say STALE.
    """

    def __init__(self, gap_threshold_ms=GAP_THRESH_MS, reemit_s=REEMIT_S,
                 missing_repeat_s=MISSING_REPEAT_S):
        self.gap_threshold_ms = gap_threshold_ms
        self.reemit_s = reemit_s
        self.missing_repeat_s = missing_repeat_s
        self.prev_mtime_ns = None
        self.last_change_mono = None
        self.last_emit_mono = None
        self.no_update_reported = False
        self.missing_reason = None
        self.missing_at = None
        self.missing_emitted_at = None
        self.observations = 0

    def observe(self, mono, mtime_ns, size, text, reason):
        if reason is not None:
            return self._missing(mono, reason)
        if parse_state_line(text) is None:
            return self._missing(mono, "empty" if not text else "incomplete")
        return self._state(mono, mtime_ns, size, text)

    def _missing(self, mono, reason):
        if self.missing_reason is None:
            # A new absence streak starts here.  Drop the interval baseline: the time the
            # file was not readable is unknown, not a measured heartbeat interval.
            self.missing_reason = reason
            self.missing_at = mono
            self.prev_mtime_ns = None
            self.last_change_mono = None
            self.no_update_reported = False
            emit = True
        elif reason != self.missing_reason:
            self.missing_reason = reason
            emit = True
        else:
            emit = (self.missing_emitted_at is None or
                    mono - self.missing_emitted_at >= self.missing_repeat_s)
        if not emit:
            return []
        self.missing_emitted_at = mono
        self.last_emit_mono = mono
        return [("MISSING", {
            "reason": reason,
            "missing_ms": "%.1f" % ((mono - self.missing_at) * 1000.0),
        })]

    def _state(self, mono, mtime_ns, size, text):
        recovered = self.missing_reason is not None
        self.missing_reason = None
        self.missing_at = None
        self.missing_emitted_at = None
        changed = self.prev_mtime_ns is None or mtime_ns != self.prev_mtime_ns
        if changed:
            interval_ms = None
            if self.prev_mtime_ns is not None and mtime_ns > self.prev_mtime_ns:
                interval_ms = (mtime_ns - self.prev_mtime_ns) / 1e6
            self.prev_mtime_ns = mtime_ns
            self.last_change_mono = mono
            self.last_emit_mono = mono
            self.no_update_reported = False
            self.observations += 1
            fields = {
                "n": self.observations,
                "changed": 1,
                "mtime_ns": mtime_ns,
                "size": size,
                "interval_ms": "-" if interval_ms is None else "%.1f" % interval_ms,
                "state": state_field(text),
            }
            if recovered:
                fields["after_missing"] = 1
            if interval_ms is not None and \
                    classify_interval(interval_ms, self.gap_threshold_ms) == "STALE":
                fields["reason"] = "interval"
                fields["threshold_ms"] = "%.1f" % self.gap_threshold_ms
                return [("STALE", fields)]
            return [("HEARTBEAT", fields)]
        silent_ms = (mono - self.last_change_mono) * 1000.0
        if not self.no_update_reported and \
                classify_interval(silent_ms, self.gap_threshold_ms) == "STALE":
            self.no_update_reported = True
            self.last_emit_mono = mono
            return [("STALE", {
                "reason": "no_update",
                "n": self.observations,
                "mtime_ns": mtime_ns,
                "size": size,
                "silent_ms": "%.1f" % silent_ms,
                "threshold_ms": "%.1f" % self.gap_threshold_ms,
                "state": state_field(text),
            })]
        if self.last_emit_mono is None or mono - self.last_emit_mono >= self.reemit_s:
            self.last_emit_mono = mono
            return [("HEARTBEAT", {
                "n": self.observations,
                "changed": 0,
                "mtime_ns": mtime_ns,
                "size": size,
                "interval_ms": "-",
                "silent_ms": "%.1f" % silent_ms,
                "state": state_field(text),
            })]
        return []


class Log:
    """Line-buffered evidence file.  Created O_EXCL: an old file is never reused."""

    def __init__(self, path):
        fd = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o644)
        self.path = path
        self.handle = os.fdopen(fd, "w", buffering=1)
        self.records = 0
        self.bytes_written = 0

    def write(self, kind, fields):
        """Write one record.  True means a bound was reached and the probe should stop."""
        line = record_line(time.time(), time.monotonic(), kind, fields)
        self.handle.write(line)
        self.records += 1
        self.bytes_written += len(line)
        return self.records >= MAX_RECORDS or self.bytes_written >= MAX_BYTES

    def close(self):
        self.handle.close()


def flat(text, limit=240):
    """One whitespace-free token, so an error stays on one parseable record."""
    return "_".join(str(text).split())[:limit]


def run(log, tracker, state_path, max_seconds):
    deadline = time.monotonic() + max_seconds
    mtime_ns, size, text, reason = read_state(state_path)
    complete = reason is None and parse_state_line(text) is not None
    log.write("START", {
        "path": state_path,
        "out": log.path,
        "poll_ms": "%.0f" % (SAMPLE_S * 1000.0),
        "gap_threshold_ms": "%.1f" % tracker.gap_threshold_ms,
        "reemit_ms": "%.0f" % (tracker.reemit_s * 1000.0),
        "max_seconds": "%.1f" % max_seconds,
        "note": "read_only_simulator_shim_heartbeat",
        "mtime_ns": mtime_ns if mtime_ns is not None else "-",
        "state": state_field(text) if complete else "-",
    })
    last_mtime_ns = mtime_ns
    last_state = text if complete else None
    stop_reason = None
    while stop_reason is None and STOP["reason"] is None:
        started = time.monotonic()
        mtime_ns, size, text, reason = read_state(state_path)
        for kind, fields in tracker.observe(started, mtime_ns, size, text, reason):
            if log.write(kind, fields):
                stop_reason = "record_limit"
                break
        if stop_reason is not None:
            break
        if reason is None and parse_state_line(text) is not None:
            last_mtime_ns, last_state = mtime_ns, text
        if time.monotonic() >= deadline:
            stop_reason = "duration_limit"
            break
        delay = SAMPLE_S - (time.monotonic() - started)
        if delay > 0:
            time.sleep(delay)
    if stop_reason is None:
        stop_reason = STOP["reason"] or "duration_limit"
    log.write("STOP", {
        "reason": stop_reason,
        "observations": tracker.observations,
        "records": log.records,
        "bytes": log.bytes_written,
        "mtime_ns": last_mtime_ns if last_mtime_ns is not None else "-",
        "state": state_field(last_state) if last_state else "-",
    })


def fixture_path():
    return os.path.join(os.path.dirname(os.path.abspath(__file__)),
                        "fixtures", "x2_hook_state.txt")


def selftest():
    """Deterministic checks of the parser, timestamps, record format and gap logic."""
    failures = 0

    def check(name, ok, detail=""):
        nonlocal failures
        if ok:
            print("selftest PASS: %s" % name)
        else:
            failures += 1
            suffix = " (%s)" % detail if detail else ""
            print("selftest FAIL: %s%s" % (name, suffix), file=sys.stderr)

    with open(fixture_path(), "r", encoding="utf-8") as handle:
        lines = handle.read().splitlines(keepends=True)
    check("fixture holds two complete state lines",
          len(lines) == 2 and all(line.endswith("\n") for line in lines), lines)
    hold = parse_state_line(lines[0]) if lines else None
    check("hold line parses",
          hold is not None and hold.get("mode") == "hold" and hold.get("ready") == "1"
          and hold.get("step", "").isdigit(),
          hold)
    check("release line parses",
          len(lines) > 1 and parse_state_line(lines[1]) is not None
          and parse_state_line(lines[1]).get("mode") == "release")
    check("a line without its trailing newline is not complete",
          parse_state_line(lines[0].rstrip("\n")) is None)
    check("a truncated line is not complete",
          parse_state_line(lines[0][:40]) is None)
    check("an empty read is not a state line", parse_state_line("") is None)
    check("a line without a required field is not complete",
          parse_state_line(lines[0].replace("ready=1 ", "")) is None)
    check("UTC+8 display time of epoch 0",
          utc8_text(0.0) == "1970-01-01T08:00:00.000+08:00", utc8_text(0.0))
    check("UTC+8 display time of a fractional epoch",
          utc8_text(1700000000.5) == "2023-11-15T06:13:20.500+08:00", utc8_text(1700000000.5))
    check("an interval below the threshold is a heartbeat",
          classify_interval(50.0, GAP_THRESH_MS) == "HEARTBEAT")
    check("an interval at the threshold is not a gap",
          classify_interval(GAP_THRESH_MS, GAP_THRESH_MS) == "HEARTBEAT")
    check("an interval above the threshold is stale",
          classify_interval(GAP_THRESH_MS + 0.1, GAP_THRESH_MS) == "STALE")

    record = record_line(1700000000.5, 12.5, "HEARTBEAT", {
        "n": 1, "changed": 1, "mtime_ns": 1700000000500000000,
        "state": state_field(lines[0]),
    })
    check("a record carries epoch, mono, utc8, mtime_ns and the state line",
          "1700000000.500 mono=12.500 utc8=2023-11-15T06:13:20.500+08:00 HEARTBEAT " in record
          and "mtime_ns=1700000000500000000 " in record
          and record_state(record) == " ".join(lines[0].split()),
          record)

    with tempfile.TemporaryDirectory() as tmp:
        state = os.path.join(tmp, "x2_hook_state")
        with open(state, "w", encoding="utf-8") as handle:
            handle.write(lines[0])
        before = os.stat(state)
        mtime_ns, size, text, reason = read_state(state)
        after = os.stat(state)
        check("read_state returns the complete line",
              reason is None and text == lines[0] and mtime_ns == before.st_mtime_ns, reason)
        check("read_state does not modify the file",
              (before.st_mtime_ns, before.st_size) == (after.st_mtime_ns, after.st_size))
        missing = os.path.join(tmp, "absent")
        check("read_state reports an absent file",
              read_state(missing) == (None, 0, None, "absent"))

    tracker = HeartbeatTracker(gap_threshold_ms=150.0, reemit_s=1.0, missing_repeat_s=5.0)
    kinds = lambda events: [kind for kind, _ in events]
    first = tracker.observe(0.00, 1000000000, len(lines[0]), lines[0], None)
    check("the first complete state is a heartbeat",
          kinds(first) == ["HEARTBEAT"] and first[0][1]["changed"] == 1
          and first[0][1]["interval_ms"] == "-", first)
    check("an unchanged sample emits nothing",
          tracker.observe(0.02, 1000000000, len(lines[0]), lines[0], None) == [])
    silent = tracker.observe(0.20, 1000000000, len(lines[0]), lines[0], None)
    check("an open silence past the threshold is one stale no_update",
          kinds(silent) == ["STALE"] and silent[0][1]["reason"] == "no_update"
          and silent[0][1]["silent_ms"] == "200.0", silent)
    reemit = tracker.observe(1.30, 1000000000, len(lines[0]), lines[0], None)
    check("the unchanged state is re-emitted after a silent second",
          kinds(reemit) == ["HEARTBEAT"] and reemit[0][1]["changed"] == 0, reemit)
    gap = tracker.observe(1.34, 1340000000, len(lines[0]), lines[0], None)
    check("a 340 ms interval is stale",
          kinds(gap) == ["STALE"] and gap[0][1]["reason"] == "interval"
          and gap[0][1]["interval_ms"] == "340.0", gap)
    nominal = tracker.observe(1.36, 1390000000, len(lines[1]), lines[1], None)
    check("a nominal 50 ms update is a heartbeat",
          kinds(nominal) == ["HEARTBEAT"] and nominal[0][1]["interval_ms"] == "50.0", nominal)
    silent = tracker.observe(1.60, 1390000000, len(lines[1]), lines[1], None)
    check("a second open silence is reported once",
          kinds(silent) == ["STALE"] and silent[0][1]["silent_ms"] == "240.0", silent)
    check("the same silence is not reported twice",
          tracker.observe(1.62, 1390000000, len(lines[1]), lines[1], None) == [])
    absent = tracker.observe(1.70, None, 0, None, "absent")
    check("an absent file is missing",
          kinds(absent) == ["MISSING"] and absent[0][1]["reason"] == "absent", absent)
    check("a repeated absence is rate limited",
          tracker.observe(1.72, None, 0, None, "absent") == [])
    repeat = tracker.observe(6.71, None, 0, None, "absent")
    check("a five-second absence repeats",
          kinds(repeat) == ["MISSING"] and float(repeat[0][1]["missing_ms"]) >= 5000.0,
          repeat)
    recovered = tracker.observe(6.80, 2000000000, len(lines[1]), lines[1], None)
    check("recovery after an absence has no invented interval",
          kinds(recovered) == ["HEARTBEAT"] and recovered[0][1]["interval_ms"] == "-"
          and recovered[0][1]["after_missing"] == 1, recovered)
    incomplete = tracker.observe(6.82, 2000000000, 40, lines[0][:40], None)
    check("a partial write is missing, not a heartbeat",
          kinds(incomplete) == ["MISSING"] and incomplete[0][1]["reason"] == "incomplete",
          incomplete)

    with tempfile.TemporaryDirectory() as tmp:
        out = os.path.join(tmp, "hook.log")
        log = Log(out)
        log.write("START", {"mtime_ns": "-", "state": "-"})
        log.close()
        try:
            Log(out)
        except FileExistsError:
            check("the output file is created with O_EXCL", True)
        else:
            check("the output file is created with O_EXCL", False, "second open succeeded")

    if failures:
        print("selftest FAIL: %d check(s) failed" % failures, file=sys.stderr)
        return 1
    print("selftest PASS: hook probe parser, timestamps, records and gap logic")
    return 0


def build_parser():
    parser = argparse.ArgumentParser(description="Read-only simulator-shim heartbeat probe.")
    parser.add_argument("--state", default=STATE_PATH,
                        help="shim state file to read (default: %(default)s)")
    parser.add_argument("--out", default=None,
                        help="output log (default: $X2_PROBE_DIR/hook.log)")
    parser.add_argument("--gap-threshold-ms", type=float, default=GAP_THRESH_MS,
                        help="report an interval above this as STALE (default: %(default)s)")
    parser.add_argument("--max-seconds", type=float, default=MAX_SECONDS,
                        help="stop after this many seconds (default: %(default)s)")
    parser.add_argument("--selftest", action="store_true",
                        help="run the deterministic self-test and exit")
    return parser


def on_signal(signum, _frame):
    STOP["reason"] = "signal_%d" % signum


def main(argv):
    args = build_parser().parse_args(argv)
    if args.selftest:
        return selftest()
    out = args.out or os.path.join(os.environ.get("X2_PROBE_DIR", "/tmp"), DEFAULT_NAME)
    try:
        log = Log(out)
    except FileExistsError:
        sys.stderr.write("x2_hook_probe: refusing to overwrite existing file: %s\n" % out)
        return 2
    except OSError as exc:
        sys.stderr.write("x2_hook_probe: cannot create %s: %s\n" % (out, exc))
        return 2
    signal.signal(signal.SIGTERM, on_signal)
    signal.signal(signal.SIGINT, on_signal)
    tracker = HeartbeatTracker(gap_threshold_ms=args.gap_threshold_ms)
    try:
        run(log, tracker, args.state, args.max_seconds)
    except Exception as exc:
        # The session script discards this probe's stderr, so keep the failure in the
        # evidence file as well.
        log.write("ERROR", {"err": flat("%s: %s" % (type(exc).__name__, exc))})
        log.close()
        raise
    log.close()
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
