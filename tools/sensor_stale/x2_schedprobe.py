#!/usr/bin/env python3
"""Per-thread probe for the controller process.

schedstat runqueue wait only counts time the thread was runnable.  A thread blocked in the
kernel (futex/epoll) is invisible there, so this probe also samples per-thread state, wchan
(where the task sleeps) and context-switch counters.  That separates:
  * runqueue wait  -> CPU starvation;
  * non-R + wchan  -> blocking inside the kernel, with the wait site named;
  * voluntary ctxt switches -> it went to sleep on purpose (waiting), not preempted.
"""
import os
import sys
import time

OUT = os.path.join(os.environ.get("X2_PROBE_DIR", "/tmp"), "schedprobe.log")
STEP = 0.05
WARN_NS = 10_000_000
BLOCK_S = 0.15
# Threads that hand received datagrams to the executor: CycloneDDS delivery queues.
# The executor thread itself is tid == pid; `recv*` are the socket readers.
STATE_THREADS = ("dq.user", "dq.builtins")


def signed(value):
    return "%+d" % value


def ctrl_pid():
    for pid in os.listdir("/proc"):
        if not pid.isdigit():
            continue
        try:
            args = open("/proc/%s/cmdline" % pid, "rb").read().replace(b"\0", b" ").decode()
            exe = os.readlink("/proc/%s/exe" % pid)
        except OSError:
            continue
        if "x2_rl_deploy_controller" in exe and "/bin/ros2" not in exe and "--config" in args:
            return pid
    return None


def sample(pid):
    out = {}
    try:
        tids = os.listdir("/proc/%s/task" % pid)
    except OSError:
        return out
    for tid in tids:
        base = "/proc/%s/task/%s" % (pid, tid)
        try:
            ss = open(base + "/schedstat").read().split()
            st = open(base + "/stat").read().rsplit(")", 1)[1].split()
            wchan = open(base + "/wchan").read().strip()
            status = open(base + "/status").read()
            name = open(base + "/comm").read().strip()
        except OSError:
            continue
        vol = nonvol = 0
        for line in status.splitlines():
            if line.startswith("voluntary_ctxt_switches"):
                vol = int(line.split()[1])
            elif line.startswith("nonvoluntary_ctxt_switches"):
                nonvol = int(line.split()[1])
        out[tid] = dict(runtime=int(ss[0]), wait=int(ss[1]), state=st[0], wchan=wchan or "-",
                        vol=vol, nonvol=nonvol, name=name)
    return out


def main():
    out = open(OUT, "w", buffering=1)
    pid = None
    prev = {}
    worst = {}
    nonr_since = {}
    out.write("%.3f START schedprobe\n" % time.time())
    tick = 0
    while True:
        if pid is None or not os.path.exists("/proc/%s" % pid):
            pid = ctrl_pid()
            if pid:
                out.write("%.3f TARGET pid=%s exe=%s\n" %
                          (time.time(), pid, os.readlink("/proc/%s/exe" % pid)))
        now = time.time()
        calls = sample(pid) if pid else {}
        for tid, s in calls.items():
            p = prev.get(tid)
            if p is not None:
                dwait = s["wait"] - p["wait"]
                if dwait > WARN_NS:
                    out.write("%.3f WAIT tid=%s comm=%s wait_delta=%.1fms\n" %
                              (now, tid, s["name"], dwait / 1e6))
                if dwait > worst.get(tid, 0):
                    worst[tid] = dwait
                dvol = s["vol"] - p["vol"]
                if s["state"] not in ("R",) and p["state"] not in ("R",) and dvol > 5:
                    out.write("%.3f SLEPT tid=%s comm=%s state=%s wchan=%s vol_switches=+%d\n" %
                              (now, tid, s["name"], s["state"], s["wchan"], dvol))
            if s["state"] != "R":
                nonr_since.setdefault(tid, now)
                held = now - nonr_since[tid]
                if held > BLOCK_S and (s["state"] == "D" or held > 0.5) and int(held * 10) % 5 == 0:
                    out.write("%.3f BLOCKED tid=%s comm=%s state=%s wchan=%s held=%.0fms\n" %
                              (now, tid, s["name"], s["state"], s["wchan"], held * 1000))
            else:
                nonr_since.pop(tid, None)
        tick += 1
        if tick % 20 == 0:
            top = sorted(worst.items(), key=lambda kv: -kv[1])[:3]
            desc = ", ".join("%s(tid %s)=%.0fms" % (calls[t]["name"] if t in calls else "?", t, v / 1e6)
                             for t, v in top)
            out.write("%.3f SUM pid=%s threads=%d worst_runqueue_wait: %s\n" %
                      (now, pid, len(calls), desc))
            # State of the executor (tid == pid) and of the middleware threads that hand data
            # to it, so the timeline shows what they were doing at the moment of a stall.  The
            # deltas are against the previous sample, i.e. over the last 20 steps.
            for tid, s2 in calls.items():
                if tid == str(pid) or s2["name"].startswith("recv") or s2["name"] in STATE_THREADS:
                    p2 = prev.get(tid, s2)
                    out.write("%.3f STATE tid=%s comm=%s state=%s wchan=%s vol=%s nonvol=%s\n" %
                              (now, tid, s2["name"], s2["state"], s2["wchan"],
                               signed(s2["vol"] - p2["vol"]), signed(s2["nonvol"] - p2["nonvol"])))
        prev = calls
        time.sleep(STEP)


if __name__ == "__main__":
    try:
        main()
    except (KeyboardInterrupt, Exception):
        pass
