#!/usr/bin/env python3
"""Simulator-side probe: samples the sim process CPU time and thread count every 50 ms and
reports intervals where its CPU consumption jumps, so a publish stall can be tied to a
physics/contact burst.  Reads only /proc, needs no tools."""
import os
import sys
import time

OUT = os.path.join(os.environ.get("X2_PROBE_DIR", "/tmp"), "simprobe.log")
TICK = os.sysconf("SC_CLK_TCK")


def sim_pid():
    for pid in os.listdir("/proc"):
        if not pid.isdigit():
            continue
        try:
            args = open("/proc/%s/cmdline" % pid, "rb").read().replace(b"\0", b" ").decode()
        except OSError:
            continue
        if "aima-sim-app" in args:
            return pid
    return None


def cpu_ticks(pid):
    try:
        f = open("/proc/%s/stat" % pid).read().split()
        return int(f[13]) + int(f[14]), len(os.listdir("/proc/%s/task" % pid))
    except (OSError, IndexError, ValueError):
        return None, 0


def main():
    out = open(OUT, "w", buffering=1)
    pid = None
    prev = None
    prev_t = time.monotonic()
    out.write("%.3f START simprobe\n" % time.time())
    while True:
        if pid is None:
            pid = sim_pid()
        ticks, threads = cpu_ticks(pid) if pid else (None, 0)
        now = time.monotonic()
        if ticks is not None and prev is not None:
            dt = now - prev_t
            used = (ticks - prev) / TICK
            pct = 100.0 * used / dt if dt > 0 else 0.0
            out.write("%.3f CPU %s pid=%s pct=%.0f threads=%d dt=%.0fms\n" %
                      (time.time(), "sim", pid, pct, threads, dt * 1000))
        prev, prev_t = ticks, now
        time.sleep(0.05)


if __name__ == "__main__":
    try:
        main()
    except (KeyboardInterrupt, Exception):
        pass
