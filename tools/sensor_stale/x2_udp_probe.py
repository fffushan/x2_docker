#!/usr/bin/env python3
"""Controller-scoped UDP socket probe.  Reads /proc only; needs no tools.

Scope: which sockets the records describe
-----------------------------------------
The probe finds the controller process, reads the socket inodes it has open
(/proc/<pid>/fd), joins them against the UDP tables of the controller's own
network namespace (/proc/<pid>/net/udp, /proc/<pid>/net/udp6), and reports
those sockets only.  It never reports sockets of other processes.  A
namespace-wide socket list mixes the simulator's sockets and the sockets of
this probe with the controller's sockets, so it cannot answer the question.

What the numbers mean
---------------------
* `rxq_bytes`, `txq_bytes` are socket receive and transmit queue *memory in
  bytes*, exactly as /proc/net/udp prints them.  They are NOT datagram counts.
  The kernel prints no datagram queue length.  A rising `rxq_bytes` on a
  controller socket means datagrams arrived and wait in the socket.
* `drops` is the drop counter of that UDP socket.  `drops=-1` means this
  kernel prints no drops column for the socket.
* `NS ... scope=netns` records come from /proc/<pid>/net/snmp and
  /proc/<pid>/net/netstat.  Those counters are *network-namespace wide*: every
  process in the namespace adds to them.  They are context, not attribution.

Claim limits
------------
/proc exposes no socket-to-thread relation, so this probe cannot say which
thread read a socket, and it does not claim one.  Per-thread `rchar`
(/proc/<tid>/io) would be only an indirect consumption measure: it counts
bytes the thread read with the read-family calls, it cannot be split per
socket, and a recvmsg path need not add to it.

How the records are read
------------------------
  * `drops` grows on a controller socket: the kernel discarded datagrams for
    that socket because its receive buffer was full, so the consumer did not
    read in time.
  * `Udp.RcvbufErrors` grows: a socket in the network namespace discarded
    datagrams for that reason.  The counter is namespace wide, so it does not
    say which socket.
  * no drop and `rxq_bytes` rises: datagrams arrived and wait in the socket, so
    the consumer did not read in time.
  * `rxq_bytes` is 0 in every sample: no data waited in the socket at those
    instants.  That is NOT proof that no datagram arrived: an arrival and its
    consumption can both fall between two samples.
  * the NS counters move for the whole namespace.  A still NS counter is not
    proof that the controller received nothing either: other processes add to
    the same counters, and a counter that did not move between two samples says
    nothing about the traffic inside those samples.

Record kinds: START, TARGET, JOIN, SAMPLE, SOCK, DROPS, CLOSED, RXQ, NS, ERR,
LOST, STOP, FATAL.  Each record carries the wall-clock epoch, `mono` (monotonic
seconds) and `utc8` (UTC+8 display time).

Sampling interval
-----------------
`--interval-ms` sets the socket table sampling period.  The default is 100 ms;
`x2_stale_session.sh` uses 10 ms, because the 100 ms default cannot resolve a
~100 ms queue excursion: the excursion and the sample period are the same size,
so one sample can land outside it.

Every sample writes one record for each mapped controller UDP socket, whether
its queue changed or not:

    SAMPLE seq=<pass> pid=<pid> fd=<fd[,fd]> inode=<inode> lport=<port>
           txq_bytes=<n> rxq_bytes=<n> drops=<n>

`seq` counts sampling passes, so all sockets of one pass share a value.
`lport` is the local port of the socket.  The change-triggered SOCK record, and
the DROPS, JOIN, CLOSED, RXQ, NS, ERR, LOST and STOP records, are unchanged.

A nonzero `rxq_bytes` shows that data waited in a socket.  It does not count
datagrams, and it does not name a cause.

Bounds and size caps
--------------------
The output file is created with O_EXCL, so a file from an earlier session is
never overwritten or appended to.  An existing path stops the probe with a
message on stderr.  Logging is bounded by a record count (MAX_RECORDS) and a
byte count (MAX_BYTES).  One sampling pass writes at most 3 * CAP_SOCKETS + 1
records: a SAMPLE, a SOCK and a DROPS record per socket, plus one RXQ record.
The caps must cover CAP_SECONDS of that worst case, and CAP_SECONDS is the whole
probe lifetime in one session, not only the OBS observation window.  At 10 ms with
four sockets the requirement is 234000 records and 57 MiB, against caps of 400000
records and 96 MiB.

A cap that ends the run is never silent: the probe writes STOP
reason=record_limit or STOP reason=byte_limit with `truncated=1` and exits.  Such
a log covers only part of the session, so the maxima it holds are partial and are
not complete-session evidence.

An interval the caps cannot cover stops the probe before it creates the log,
with a message on stderr and exit code 2.  The probe never signals a process.

The self-test (`--selftest`) needs no simulator, no container and no /proc: it
drives the sampling code with synthetic socket tables and a synthetic 100 ms
queue excursion, and covers both cap stops and the interval refusal.
"""
import argparse
import contextlib
import datetime
import io
import os
import re
import signal
import socket
import sys
import tempfile
import time

UDP_TABLES = (("udp", socket.AF_INET), ("udp6", socket.AF_INET6))
NS_TABLES = ("snmp", "netstat")
# Namespace-wide UDP counters that matter for this question.  Udp.* is in
# /proc/net/snmp; the list is fixed so the log stays predictable.
NS_WATCH = (
    "Udp.InDatagrams",
    "Udp.InErrors",
    "Udp.RcvbufErrors",
    "Udp.NoPorts",
    "Udp.InCsumErrors",
    "Udp.OutDatagrams",
)
SAMPLE_S = 0.1           # default socket table sampling period
SESSION_SAMPLE_S = 0.010 # interval x2_stale_session.sh asks for; resolves a 100 ms excursion
HEARTBEAT_S = 2.0        # re-emit unchanged socket state, so silence is unambiguous
ERROR_REPEAT_S = 5.0     # rate limit for one repeated error record
MAX_RECORDS = 400_000    # bounded logging: stop after this many records
MAX_BYTES = 96 * 1024 * 1024
CAP_SECONDS = 180.0      # probe lifetime the caps must cover; see cap_requirement
CAP_SOCKETS = 4          # controller UDP sockets the caps must cover
RECORD_BYTES_CAP = 256   # worst-case length of one record line
# STOP reasons that mean a cap ended the run before the session did.
CAP_REASONS = ("record_limit", "byte_limit")
UTC8 = datetime.timezone(datetime.timedelta(hours=8))
DEFAULT_PATH = "/tmp/udp_probe.log"
PROC = "/proc"
STOP = {"reason": None}
# The RXQ summary token is a contract with stale-test.sh: the driver reports the largest
# `max` token of a session's udp.log, and the self-test checks this exact shape.
RXQ_TOKEN_RE = re.compile(r"RXQ total=[0-9]+ max=[0-9]+")
RECORD_RE = re.compile(r"^(?P<epoch>[0-9.]+) mono=(?P<mono>[0-9.]+) utc8=(?P<utc8>\S+) "
                       r"(?P<kind>[A-Z]+)(?P<fields>.*)$")


def utc8_text(epoch):
    return datetime.datetime.fromtimestamp(epoch, UTC8).isoformat(timespec="milliseconds")


def cap_requirement(interval_s):
    """(records, bytes) a CAP_SECONDS probe lifetime needs with CAP_SOCKETS sockets.

    The worst case of one sampling pass is a SAMPLE, a SOCK and a DROPS record for
    each socket, plus one RXQ record: 3 * CAP_SOCKETS + 1 = 13 records at four
    sockets.  CAP_SECONDS is the probe lifetime, not the OBS window: the session
    script starts the probe 3 s before the controller, waits up to 60 s for the
    controller menu, spends 8 s on the protocol steps and then observes for
    OBS=60 s, which is 132 s of probe lifetime at the default settings.

    JOIN, CLOSED, NS, ERR, LOST and the change-triggered records that repeat a
    pass's records fit in the margin between this requirement and the caps.  The
    bound is checked before the log exists, so an interval the caps cannot cover
    is refused instead of being truncated.
    """
    passes = CAP_SECONDS / interval_s
    records = int(passes * (3 * CAP_SOCKETS + 1))
    return records, records * RECORD_BYTES_CAP


def interval_fits(interval_s):
    """(records, bytes, fits): whether the caps cover a CAP_SECONDS run at this interval."""
    records, nbytes = cap_requirement(interval_s)
    return records, nbytes, records <= MAX_RECORDS and nbytes <= MAX_BYTES


def flat(text, limit=240):
    """One whitespace-free token, so `key=value` fields stay parseable."""
    return "_".join(str(text).split())[:limit]


def netaddr(field, family):
    """Decode a /proc/net/udp address field into (text address, port number)."""
    addr, _, port = field.partition(":")
    try:
        raw = b"".join(bytes.fromhex(addr[i:i + 8])[::-1] for i in range(0, len(addr), 8))
        text = socket.inet_ntop(family, raw)
    except (ValueError, OSError):
        text = addr
    try:
        number = int(port, 16)
    except ValueError:
        number = -1
    return text, number


def find_controller(proc_root=PROC):
    """Controller process, by the exact executable/cmdline rule x2_schedprobe.py uses."""
    for pid in os.listdir(proc_root):
        if not pid.isdigit():
            continue
        try:
            with open(os.path.join(proc_root, pid, "cmdline"), "rb") as handle:
                args = handle.read().replace(b"\0", b" ").decode(errors="replace")
            exe = os.readlink(os.path.join(proc_root, pid, "exe"))
        except OSError:
            continue
        if "x2_rl_deploy_controller" in exe and "/bin/ros2" not in exe and "--config" in args:
            return pid, exe, args.strip()
    return None


def socket_fds(pid, proc_root=PROC):
    """inode -> [fd, ...] for the socket files this process has open."""
    owned = {}
    fd_dir = os.path.join(proc_root, pid, "fd")
    for name in os.listdir(fd_dir):
        try:
            target = os.readlink(os.path.join(fd_dir, name))
        except FileNotFoundError:
            continue        # fd closed between listdir and readlink; the next sample sees it
        if target.startswith("socket:[") and target.endswith("]"):
            owned.setdefault(int(target[8:-1]), []).append(int(name))
    return owned


def udp_table(netdir):
    """inode -> socket record, from the UDP tables of one network namespace.

    Columns of /proc/net/udp: sl local rem st tx_queue:rx_queue tr:tm->when
    retrnsmt uid timeout inode ref pointer drops.  tx_queue and rx_queue are
    socket memory in bytes.
    """
    table = {}
    for name, family in UDP_TABLES:
        try:
            with open(os.path.join(netdir, name), "r") as handle:
                lines = handle.read().splitlines()
        except FileNotFoundError:
            if name == "udp6":
                continue    # IPv6 disabled: no table, and that is not an error
            raise
        for line in lines:
            fields = line.split()
            if len(fields) < 10 or not fields[0].endswith(":"):
                continue    # header line
            txq, _, rxq = fields[4].partition(":")
            if not txq or not rxq:
                continue
            try:
                inode = int(fields[9])
                txq_bytes, rxq_bytes = int(txq, 16), int(rxq, 16)
            except ValueError:
                continue
            local, lport = netaddr(fields[1], family)
            table[inode] = dict(
                proto=name,
                local=local,
                lport=lport,
                state=fields[3],
                txq_bytes=txq_bytes,
                rxq_bytes=rxq_bytes,
                drops=int(fields[12]) if len(fields) > 12 and fields[12].isdigit() else -1,
            )
    return table


def ns_counters(netdir):
    """counter -> total from /proc/<pid>/net/snmp and netstat.

    Both files are header/value line pairs, for example
    `Udp: InDatagrams NoPorts ...` then `Udp: 12 0 ...`.  A line is a value
    line when all its fields after the section name are integers; otherwise it
    is the header for that section.  Pairing lines by index is wrong: the
    files hold one header/value pair per section, and reading them alternating
    from index 0 mixes header and values.
    """
    counters = {}
    for name in NS_TABLES:
        headers = {}
        with open(os.path.join(netdir, name), "r") as handle:
            lines = handle.read().splitlines()
        for line in lines:
            fields = line.split()
            if len(fields) < 2 or not fields[0].endswith(":"):
                continue
            section, values = fields[0][:-1], fields[1:]
            if not all(value.isdigit() for value in values):
                headers[section] = values
                continue
            columns = headers.get(section)
            if not columns or len(columns) != len(values):
                continue
            for column, value in zip(columns, values):
                counters["%s.%s" % (section, column)] = int(value)
    return counters


def owned_sockets(fds, table):
    """Join the process's socket inodes with the namespace UDP table."""
    owned = {inode: table[inode] for inode in fds if inode in table}
    other = sorted(set(fds) - set(owned))
    return owned, other


class Log:
    """Line-buffered evidence file.  Created O_EXCL: an old file is never reused.

    The caps are per instance so the self-test can drive a cap stop with a few
    records; production always uses the module caps.
    """

    def __init__(self, path, max_records=MAX_RECORDS, max_bytes=MAX_BYTES):
        fd = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o644)
        self.handle = os.fdopen(fd, "w", buffering=1)
        self.max_records = max_records
        self.max_bytes = max_bytes
        self.records = 0
        self.bytes = 0

    def record(self, kind, **fields):
        """Write one record.  The result names the cap reached, or None.

        "record_limit" and "byte_limit" mean the log stops there and covers only
        part of the run.
        """
        epoch = time.time()
        parts = ["%.3f" % epoch, "mono=%.3f" % time.monotonic(), "utc8=%s" % utc8_text(epoch), kind]
        parts.extend("%s=%s" % (name, value) for name, value in fields.items())
        line = " ".join(parts) + "\n"
        self.handle.write(line)
        self.records += 1
        self.bytes += len(line)
        if self.records >= self.max_records:
            return "record_limit"
        if self.bytes >= self.max_bytes:
            return "byte_limit"
        return None

    def close(self):
        self.handle.close()


class Probe:
    def __init__(self, log, interval_s=SAMPLE_S):
        self.log = log
        self.interval_s = interval_s
        self.pid = None
        self.stop_reason = None
        self.seq = 0            # sampling pass counter; all sockets of one pass share it
        self.prev_sock = {}     # inode -> (drops, rxq_bytes, txq_bytes)
        self.prev_ns = {}       # counter -> total
        self.prev_join = None
        self.prev_rxq_max = None
        self.last_heartbeat = 0.0
        self.err_at = {}

    def emit(self, kind, **fields):
        cap = self.log.record(kind, **fields)
        if cap is not None:
            self.stop_reason = cap
        return self.stop_reason is None

    def start_fields(self):
        """START fields: the sampling mode, and the caps the run was accepted under."""
        return dict(
            interval_ms=int(round(self.interval_s * 1000.0)),
            heartbeat_ms=int(HEARTBEAT_S * 1000),
            scope="controller_sockets", ns_scope="netns",
            rxq_unit="socket_memory_bytes",
            sample_records="one_per_mapped_socket_per_pass",
            max_records=MAX_RECORDS, max_bytes=MAX_BYTES,
            cap_horizon_s=CAP_SECONDS, cap_records_per_pass=3 * CAP_SOCKETS + 1,
            pid_rule="exe_contains_x2_rl_deploy_controller_and_cmdline_has_--config",
            thread_note="proc_has_no_socket_to_thread_map")

    def run(self):
        self.emit("START", **self.start_fields())
        while self.stop_reason is None and STOP["reason"] is None:
            started = time.monotonic()
            self.step()
            if self.stop_reason is not None:
                break
            delay = self.interval_s - (time.monotonic() - started)
            if delay > 0:
                time.sleep(delay)
        if self.stop_reason is None:
            self.stop_reason = STOP["reason"]
        self.finish()

    def finish(self):
        """Write the STOP record and close the log.

        `truncated=1` means a cap ended the run: the log covers only part of the
        session, so the maxima it holds are partial, not a session measurement.
        """
        self.log.record("STOP", reason=self.stop_reason, pid=self.pid or "-",
                        records=self.log.records, bytes=self.log.bytes,
                        truncated=1 if self.stop_reason in CAP_REASONS else 0)
        self.log.close()

    def step(self):
        if self.pid is None:
            try:
                if not self.discover():
                    return
            except OSError as exc:
                self.error("discover", exc)
                return
        pid = self.pid
        try:
            fds = socket_fds(pid, PROC)
        except FileNotFoundError:
            self.lost("fd_dir_missing")
            return
        except OSError as exc:
            # No fallback to the namespace table: unattributed sockets are not evidence.
            self.error("fd_list", exc)
            return
        netdir = os.path.join(PROC, pid, "net")
        try:
            table = udp_table(netdir)
        except FileNotFoundError:
            self.lost("net_dir_missing")
            return
        except OSError as exc:
            self.error("udp_table", exc)
            return
        owned, other = owned_sockets(fds, table)
        heartbeat = time.monotonic() - self.last_heartbeat >= HEARTBEAT_S
        self.sample_sockets(pid, fds, owned, other, heartbeat)
        if self.stop_reason is not None:
            return
        self.sample_ns(netdir, heartbeat)
        if self.stop_reason is not None:
            return
        if heartbeat:
            self.last_heartbeat = time.monotonic()

    def sample_sockets(self, pid, fds, owned, other, heartbeat):
        join_key = (len(fds), len(owned))
        if join_key != self.prev_join:
            self.prev_join = join_key
            if not self.emit("JOIN", pid=pid, socket_inodes=len(fds), udp_inodes=len(owned),
                             non_udp_inodes=len(other)):
                return
        self.seq += 1
        for inode in sorted(owned):
            record = owned[inode]
            fd_list = ",".join(str(fd) for fd in sorted(fds[inode]))
            previous = self.prev_sock.get(inode)
            if previous is not None and previous[0] >= 0 and record["drops"] > previous[0]:
                if not self.emit("DROPS", pid=pid, inode=inode, fd=fd_list,
                                 proto=record["proto"], lport=record["lport"],
                                 delta=record["drops"] - previous[0], drops=record["drops"],
                                 rxq_bytes=record["rxq_bytes"]):
                    return
            key = (record["drops"], record["rxq_bytes"], record["txq_bytes"])
            if key != previous or heartbeat:
                if not self.emit("SOCK", pid=pid, inode=inode, fd=fd_list,
                                 proto=record["proto"], local=record["local"],
                                 lport=record["lport"], state=record["state"],
                                 txq_bytes=record["txq_bytes"], rxq_bytes=record["rxq_bytes"],
                                 drops=record["drops"]):
                    return
            # One record per mapped socket per pass: a short queue excursion must be
            # visible sample by sample, not only as the one change record it produces.
            if not self.emit("SAMPLE", seq=self.seq, pid=pid, fd=fd_list, inode=inode,
                             lport=record["lport"], txq_bytes=record["txq_bytes"],
                             rxq_bytes=record["rxq_bytes"], drops=record["drops"]):
                return
            self.prev_sock[inode] = key
        for inode in sorted(set(self.prev_sock) - set(owned)):
            del self.prev_sock[inode]
            if not self.emit("CLOSED", pid=pid, inode=inode):
                return
        rxq_total = sum(record["rxq_bytes"] for record in owned.values())
        rxq_max, top_inode, top_lport = 0, "-", "-"
        for inode, record in owned.items():
            if record["rxq_bytes"] > rxq_max:
                rxq_max, top_inode, top_lport = record["rxq_bytes"], inode, record["lport"]
        if heartbeat or rxq_max != self.prev_rxq_max:
            # `total` and `max` are socket memory bytes over the controller's sockets only.
            if not self.emit("RXQ", total=rxq_total, max=rxq_max,
                             unit="socket_memory_bytes", scope="controller_sockets",
                             sockets=len(owned), max_inode=top_inode, max_lport=top_lport):
                return
        self.prev_rxq_max = rxq_max

    def sample_ns(self, netdir, heartbeat):
        try:
            counters = ns_counters(netdir)
        except FileNotFoundError:
            self.lost("ns_table_missing")
            return
        except OSError as exc:
            self.error("ns_table", exc)
            return
        # One record per counter per heartbeat window: these counters are namespace wide
        # context, not the controller's own evidence, and the totals are cumulative.  The
        # stored total moves only when a record is written, so `delta` covers the window.
        for name in NS_WATCH:
            total = counters.get(name)
            if total is None:
                continue
            previous = self.prev_ns.get(name)
            if previous is not None and not heartbeat:
                continue
            if previous is None:
                if not self.emit("NS", scope="netns", counter=name, total=total):
                    return
            elif total < previous:
                if not self.emit("NS", scope="netns", counter=name, total=total,
                                 note="counter_reset"):
                    return
            elif total > previous:
                if not self.emit("NS", scope="netns", counter=name, delta=total - previous,
                                 total=total):
                    return
            self.prev_ns[name] = total

    def discover(self):
        found = find_controller(PROC)
        if found is None:
            return False
        self.pid, exe, args = found
        self.prev_sock.clear()
        self.prev_ns.clear()
        self.prev_join = None
        self.prev_rxq_max = None
        self.emit("TARGET", pid=self.pid, exe=flat(exe), cmdline=flat(args))
        return True

    def lost(self, reason):
        self.emit("LOST", pid=self.pid or "-", reason=reason)
        self.pid = None
        self.prev_sock.clear()
        self.prev_ns.clear()
        self.prev_join = None
        self.prev_rxq_max = None

    def error(self, step, exc):
        key = (step, type(exc).__name__, str(exc))
        now = time.monotonic()
        last = self.err_at.get(key)
        if last is not None and now - last < ERROR_REPEAT_S:
            return
        self.err_at[key] = now
        self.emit("ERR", step=step, pid=self.pid or "-",
                  err=flat("%s: %s" % (type(exc).__name__, exc)))


# Self-test fixtures.  The values are the shape udp_table() returns for the four controller
# sockets measured in stale-test/20261018-034645/s1/udp.log, so the test drives the same
# record fields a session drives.
EXCURSION_INODE = 1444914
EXCURSION_LPORT = 51136
EXCURSION_RXQ_BYTES = 2304
EXCURSION_START_MS = 100.0
EXCURSION_END_MS = 200.0


def synthetic_sockets(rxq_bytes):
    """The four controller UDP sockets, with `rxq_bytes` on the first one."""
    ports = (EXCURSION_LPORT, 7400, 7401, 51250)
    sockets = {}
    for index, lport in enumerate(ports):
        sockets[EXCURSION_INODE + index] = dict(
            proto="udp", local="0.0.0.0", lport=lport, state="07", txq_bytes=0,
            rxq_bytes=rxq_bytes if index == 0 else 0, drops=0)
    return sockets


def excursion_rxq_bytes(t_ms):
    """A synthetic 100 ms queue excursion on one controller socket."""
    return EXCURSION_RXQ_BYTES if EXCURSION_START_MS <= t_ms < EXCURSION_END_MS else 0


def drive_pass(probe, fds, owned):
    """One sampling pass of synthetic socket tables: no clock and no /proc."""
    probe.sample_sockets("4242", fds, owned, [], heartbeat=False)


def parse_records(path):
    """[(kind, fields)] of a log written by Log, fields as key -> value text."""
    records = []
    with open(path, "r", encoding="utf-8") as handle:
        for line in handle.read().splitlines():
            match = RECORD_RE.match(line)
            if match is None:
                records.append((None, {}))
                continue
            fields = dict(token.split("=", 1) for token in match.group("fields").split()
                          if "=" in token)
            records.append((match.group("kind"), fields))
    return records


def selftest():
    """Deterministic checks of the sampling records, the RXQ token and the cap guard."""
    failures = 0

    def check(name, ok, detail=""):
        nonlocal failures
        if ok:
            print("selftest PASS: %s" % name)
        else:
            failures += 1
            suffix = " (%s)" % (detail,) if detail else ""
            print("selftest FAIL: %s%s" % (name, suffix), file=sys.stderr)

    records, nbytes, fits = interval_fits(SESSION_SAMPLE_S)
    check("the 10 ms session interval fits the caps for the probe lifetime with four sockets",
          fits, "%d records, %d bytes" % (records, nbytes))
    short_records, short_bytes, short_fits = interval_fits(0.001)
    check("a 1 ms interval does not fit the caps, so it is refused before a run",
          not short_fits, "%d records, %d bytes" % (short_records, short_bytes))

    fds = {inode: [index] for index, inode in enumerate(sorted(synthetic_sockets(0)), start=4)}
    interval_ms = SESSION_SAMPLE_S * 1000.0
    with tempfile.TemporaryDirectory() as tmp:
        path = os.path.join(tmp, "udp.log")
        log = Log(path)
        probe = Probe(log, SESSION_SAMPLE_S)
        start = probe.start_fields()
        check("START records the sampling interval and the caps",
              start["interval_ms"] == 10 and start["max_records"] == MAX_RECORDS
              and start["max_bytes"] == MAX_BYTES, start)
        t_ms = 0.0
        passes = 0
        while t_ms <= 600.0:
            drive_pass(probe, fds, synthetic_sockets(excursion_rxq_bytes(t_ms)))
            passes += 1
            t_ms += interval_ms
        log.close()

        records = parse_records(path)
        check("every record line carries epoch, mono, utc8 and a kind",
              all(kind is not None for kind, _ in records), len(records))
        samples = [fields for kind, fields in records if kind == "SAMPLE"]
        check("one SAMPLE record per mapped socket per pass, changed or not",
              len(samples) == passes * 4, "%d records for %d passes" % (len(samples), passes))
        check("a SAMPLE record carries pid, fd, inode, port, txq_bytes, rxq_bytes, drops",
              all(all(name in fields for name in ("seq", "pid", "fd", "inode", "lport",
                                                 "txq_bytes", "rxq_bytes", "drops"))
                  for fields in samples))
        check("one pass writes one seq value, shared by its four sockets",
              len({fields["seq"] for fields in samples}) == passes
              and all(len([1 for fields in samples if fields["seq"] == seq]) == 4
                      for seq in {fields["seq"] for fields in samples}),
              len(samples))
        held = [fields for fields in samples if fields["rxq_bytes"] == str(EXCURSION_RXQ_BYTES)]
        check("the 100 ms queue excursion is observed by several 10 ms samples",
              len(held) >= 5, "%d samples" % len(held))
        check("the excursion is observed on every sample it covers, and only there",
              len(held) == 10 and {fields["inode"] for fields in held} == {str(EXCURSION_INODE)}
              and {fields["seq"] for fields in held} == {str(seq) for seq in range(11, 21)},
              [(fields["seq"], fields["rxq_bytes"]) for fields in samples[:12]])
        check("the three sockets that hold no data report rxq_bytes=0 in every pass",
              len([fields for fields in samples if fields["inode"] != str(EXCURSION_INODE)
                   and fields["rxq_bytes"] == "0"]) == passes * 3)
        measured = os.path.getsize(path) / passes * (CAP_SECONDS / SESSION_SAMPLE_S)
        check("the measured per-pass log size fits the caps over the probe lifetime",
              measured <= MAX_BYTES, "%.0f bytes projected of %d" % (measured, MAX_BYTES))
        repeated = [line for line in open(path, encoding="utf-8").read().splitlines()
                    if " SAMPLE " in line or " SOCK " in line or " RXQ " in line]
        check("the longest repeated record stays below the per-record byte cap of the bound",
              bool(repeated) and max(len(line) for line in repeated) <= RECORD_BYTES_CAP,
              max(len(line) for line in repeated) if repeated else "no record")
        with open(path, "r", encoding="utf-8") as handle:
            compressed = [RXQ_TOKEN_RE.search(line) for line in handle.read().splitlines()]
        tokens = [match.group(0) for match in compressed if match]
        maxima = [int(token.split("max=")[1]) for token in tokens]
        check("the RXQ summary token stale-test.sh reads is unchanged",
              bool(tokens) and all(re.fullmatch(r"RXQ total=[0-9]+ max=[0-9]+", token)
                                   for token in tokens), tokens)
        check("the RXQ token carries the excursion peak",
              bool(maxima) and max(maxima) == EXCURSION_RXQ_BYTES, maxima)

        drops_path = os.path.join(tmp, "udp_drops.log")
        drops_log = Log(drops_path)
        drops_probe = Probe(drops_log, SESSION_SAMPLE_S)
        drive_pass(drops_probe, fds, synthetic_sockets(0))
        dropped = synthetic_sockets(0)
        dropped[EXCURSION_INODE]["drops"] = 3
        drive_pass(drops_probe, fds, dropped)
        drops_log.close()
        kinds = parse_records(drops_path)
        drop_records = [fields for kind, fields in kinds if kind == "DROPS"]
        check("a growing drop counter is still reported as its own record",
              len(drop_records) == 1 and drop_records[0]["delta"] == "3"
              and drop_records[0]["inode"] == str(EXCURSION_INODE), drop_records)
        check("the per-sample record carries the drop total",
              [fields["drops"] for kind, fields in kinds if kind == "SAMPLE"]
              == ["0", "0", "0", "0", "3", "0", "0", "0"], kinds)

        try:
            Log(path)
        except FileExistsError:
            check("the output file is still created with O_EXCL", True)
        else:
            check("the output file is still created with O_EXCL", False, "second open succeeded")

        # A cap stop must name itself in STOP: the driver reads that marker to tell a
        # truncated log from a complete-session one.
        for reason, cap in (("record_limit", dict(max_records=6)),
                            ("byte_limit", dict(max_bytes=500))):
            cap_path = os.path.join(tmp, "udp_%s.log" % reason)
            cap_log = Log(cap_path, **cap)
            cap_probe = Probe(cap_log, SESSION_SAMPLE_S)
            cap_passes = 0
            while cap_probe.stop_reason is None and cap_passes < 10:
                drive_pass(cap_probe, fds, synthetic_sockets(0))
                cap_passes += 1
            cap_probe.finish()
            cap_records = parse_records(cap_path)
            stops = [fields for kind, fields in cap_records if kind == "STOP"]
            check("a cap-ended run stops with STOP reason=%s" % reason,
                  len(stops) == 1 and stops[0]["reason"] == reason, stops)
            check("the %s STOP marks the log as truncated" % reason,
                  bool(stops) and stops[0]["truncated"] == "1", stops)
            check("the %s STOP reports the partial record count" % reason,
                  bool(stops) and int(stops[0]["records"]) == len(cap_records) - 1,
                  stops)

        # main() must refuse an interval the caps cannot cover before any log exists.
        refused_path = os.path.join(tmp, "udp_refused.log")
        refused_err = io.StringIO()
        with contextlib.redirect_stderr(refused_err):
            refused_rc = main(["--interval-ms", "1", refused_path])
        check("main refuses a 1 ms interval with exit code 2 and creates no log file",
              refused_rc == 2 and not os.path.exists(refused_path), refused_rc)
        check("the refusal message names the requirement and the caps",
              "needs" in refused_err.getvalue() and "the caps allow" in refused_err.getvalue(),
              refused_err.getvalue())

    if failures:
        print("selftest FAIL: %d check(s) failed" % failures, file=sys.stderr)
        return 1
    print("selftest PASS: udp probe sampling records, RXQ token and cap guard")
    return 0


def build_parser():
    parser = argparse.ArgumentParser(
        description="Controller-scoped UDP socket probe.  Reads /proc only.")
    parser.add_argument("path", nargs="?", default=DEFAULT_PATH,
                        help="evidence log (default: %(default)s)")
    parser.add_argument("--interval-ms", type=float, default=SAMPLE_S * 1000.0,
                        help="socket table sampling period in ms (default: %(default)s)")
    parser.add_argument("--selftest", action="store_true",
                        help="run the deterministic self-test and exit")
    return parser


def on_signal(signum, _frame):
    STOP["reason"] = "signal_%d" % signum


def main(argv):
    args = build_parser().parse_args(argv)
    if args.selftest:
        return selftest()
    interval_s = args.interval_ms / 1000.0
    if interval_s <= 0:
        sys.stderr.write("x2_udp_probe: --interval-ms must be positive: %s\n" % args.interval_ms)
        return 2
    records, nbytes, fits = interval_fits(interval_s)
    if not fits:
        # Refuse before the log exists: a run stopped by a cap would hide the tail of the
        # evidence, and the interval (not the caps) is the wrong value here.
        sys.stderr.write(
            "x2_udp_probe: interval %g ms needs %d records and %d bytes for a %g s probe "
            "lifetime with %d sockets (%d records per pass); the caps allow %d records "
            "and %d bytes\n"
            % (args.interval_ms, records, nbytes, CAP_SECONDS, CAP_SOCKETS,
               3 * CAP_SOCKETS + 1, MAX_RECORDS, MAX_BYTES))
        return 2
    path = args.path
    try:
        log = Log(path)
    except FileExistsError:
        sys.stderr.write("x2_udp_probe: refusing to overwrite existing file: %s\n" % path)
        return 2
    except OSError as exc:
        sys.stderr.write("x2_udp_probe: cannot create %s: %s\n" % (path, exc))
        return 2
    signal.signal(signal.SIGTERM, on_signal)
    signal.signal(signal.SIGINT, on_signal)
    probe = Probe(log, interval_s)
    try:
        probe.run()
    except Exception as exc:
        # Record the failure in the evidence file as well as on stderr (the session keeps
        # stderr in udp_probe.err): a traceback alone leaves no record in the session log.
        log.record("FATAL", err=flat("%s: %s" % (type(exc).__name__, exc)))
        log.close()
        raise
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
