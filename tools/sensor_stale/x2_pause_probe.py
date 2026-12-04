#!/usr/bin/env python3
"""Pause probe: no DDS, no ROS.  Loops on the monotonic clock and reports every time the
loop itself was held off for longer than THRESH_MS.  Three instances on different cores tell
us whether a stall is system-wide (all instances stall together) or confined to DDS consumers.
Also samples the kernel's own view: PSI cpu pressure and /proc/stat steal."""
import sys
import time

THRESH_MS = 20.0
TAG = sys.argv[1] if len(sys.argv) > 1 else "p"
OUT = __import__("os").path.join(__import__("os").environ.get("X2_PROBE_DIR", "/tmp"), "pause_%s.log" % TAG)


def stat_cpu():
    line = open("/proc/stat").readline().split()
    # user nice system idle iowait irq softirq steal guest guest_nice
    return int(line[8]) if len(line) > 8 else 0


def psi_cpu():
    try:
        for line in open("/proc/pressure/cpu"):
            if line.startswith("some"):
                for f in line.split():
                    if f.startswith("total="):
                        return int(f.split("=")[1])
    except OSError:
        pass
    return 0


def main():
    out = open(OUT, "w", buffering=1)
    steal0, psi0 = stat_cpu(), psi_cpu()
    prev = time.monotonic()
    last_sample = prev
    out.write("%.3f START %s\n" % (time.time(), TAG))
    while True:
        now = time.monotonic()
        gap_ms = (now - prev) * 1000.0
        prev = now
        if gap_ms > THRESH_MS:
            out.write("%.3f HELD %s %.1f ms\n" % (time.time(), TAG, gap_ms))
        if now - last_sample >= 0.5:
            last_sample = now
            ds = stat_cpu() - steal0
            dp = psi_cpu() - psi0
            if ds or dp:
                out.write("%.3f KERNEL %s steal_ticks=%d psi_cpu_total_us=%d\n" %
                          (time.time(), TAG, ds, dp))
                steal0, psi0 = stat_cpu(), psi_cpu()
        time.sleep(0.001)


if __name__ == "__main__":
    try:
        main()
    except (KeyboardInterrupt, Exception):
        pass
