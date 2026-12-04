"""20 s software-only integration test. Mount this repo at /repo:ro and a scratch dir at /scratch:rw.
In a fresh x2-humble:latest --network none --ipc private container (Cyclone DDS):
source /opt/ros/humble/setup.bash; source /repo/install/local_setup.bash
ROS_DOMAIN_ID=91 ROS_LOCALHOST_ONLY=1 python3 /repo/tools/tests/smoke_joint_step.py /scratch/new-run
Never run on the robot. No service calls, state migration, physical plant or external peers.
"""
import csv
import json
import math
import multiprocessing as mp
import os
from pathlib import Path
import resource
import sys
import time
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import joint_step_test as step

NS = 10**9

def source(groups, out, stop, fault):
    import rclpy
    from aimdk_msgs.msg import JointState, JointStateArray
    from rclpy.qos import qos_profile_sensor_data
    from builtin_interfaces.msg import Time
    rclpy.init()
    node = rclpy.create_node('step_fixture')
    pubs = [node.create_publisher(JointStateArray, f'/aima/hal/joint/{g}/state', qos_profile_sensor_data)
            for g in step.GROUPS]
    msgs = [JointStateArray(joints=[JointState(name=n, position=q) for n, q in groups[g]])
            for g in step.GROUPS]
    def stamp(ns):
        sec, rem = divmod(ns, NS)
        return Time(sec=sec, nanosec=rem)
    ledger, seq = [], [0]*4
    try:
        limit = time.monotonic() + 5
        while not all(pub.get_subscription_count() for pub in pubs):
            if stop.wait(.01) or time.monotonic() > limit:
                raise RuntimeError('no isolated recorder discovery')
        due = [time.monotonic_ns()]*4
        while not stop.is_set():
            for i, (pub, msg, period) in enumerate(zip(pubs, msgs, (2000000, 3000000, 2000000, 2000000))):
                mono = time.monotonic_ns()
                if mono < due[i]:
                    continue
                bad = i == 0 and fault.is_set()
                t = node.get_clock().now().nanoseconds - int(bad)*100000000
                seq[i] += 1
                msg.header.stamp, msg.header.meas_stamp = stamp(t), stamp(t-123)
                msg.header.sequence = seq[i]
                pub.publish(msg)
                ledger.append((step.GROUPS[i], seq[i], mono, t, int(bad)))
                due[i] += max(1, (mono-due[i])//period+1)*period
            time.sleep(max(0, (min(due)-time.monotonic_ns())/NS))
    finally:
        with (out/'source.csv').open('w') as f:
            csv.writer(f).writerows(ledger)
        node.destroy_node()
        rclpy.shutdown()


def smoke(out):
    if (not Path('/.dockerenv').exists() or set(os.listdir('/sys/class/net')) != {'lo'}
            or os.environ.get('ROS_DOMAIN_ID') != '91' or os.environ.get('ROS_LOCALHOST_ONLY') != '1'):
        sys.exit('requires an isolated --network none container, domain 91, localhost only')
    from rclpy.publisher import Publisher
    config = step.resolve_config('x2_tennis.yaml')
    carry = step.carry_pose_from_config(config)
    groups = {g: [(n,q) for n,q in carry.items() if step.joint_group(n).split()[-1] == g] for g in step.GROUPS}
    out.mkdir(exist_ok=False)
    ctx = mp.get_context('spawn')
    stop, fault = ctx.Event(), ctx.Event()
    src = ctx.Process(target=source, args=(groups,out,stop,fault))
    ticks, active = [], []
    counts = dict.fromkeys(step.GROUPS, 0)
    raw_publish = Publisher.publish
    joint = groups['arm'][0][0]
    number = str(list(carry).index(joint)+1).replace('0', 'z')
    def tap(pub, msg):
        if not pub.topic_name.endswith('/command'):
            return raw_publish(pub, msg)
        g = pub.topic_name.split('/')[-2]
        t = time.monotonic_ns()
        raw_publish(pub, msg)
        counts[g] += 1
        if g == 'arm':
            ticks.append(t)
            active.append(any(j.stiffness for j in msg.joints))
    class Keys:
        first = True
        def close(self): pass
        def poll(self):
            if not ticks: return ''
            elapsed = (time.monotonic_ns()-ticks[0])/NS
            if elapsed > 20.8: return 'q'
            if elapsed > 20.4: fault.set()
            if elapsed > .5 and self.first:
                self.first = False
                return 'dr' + number + '\ra'
            return ''
    args = [step.__file__, '--publish', '--config', str(config), '--out', str(out/'recorder'),
            '--amplitudes-deg','1','-1','--settle-s','7','--ramp-s','0','--release-s','.05']
    src.start()
    rss0 = resource.getrusage(resource.RUSAGE_SELF).ru_maxrss
    try:
        with patch.object(step,'query_system_state',lambda:(None,None)), patch.object(step,'KeyReader',Keys), \
                patch.object(Publisher,'publish',tap), patch.object(sys,'argv',args):
            assert step.main() == 0
    finally:
        stop.set(); src.join(5)
        if src.is_alive(): src.terminate(); src.join(2)
    assert src.exitcode == 0
    rss_delta = resource.getrusage(resource.RUSAGE_SELF).ru_maxrss-rss0
    start, end = ticks[0]+NS//4, ticks[0]+NS//4+20*NS
    ledger = {}
    sent = dict.fromkeys(counts, 0)
    with (out/'source.csv').open() as f:
        for g, seq, mono, stamp, bad in csv.reader(f):
            in_window = start <= int(mono) < end
            ledger[g,int(seq)] = int(stamp), in_window, int(bad)
            sent[g] += in_window
    ages = {g: [] for g in counts}
    saved, stale_cb = dict.fromkeys(counts, 0), []
    with (out/'recorder/states.csv').open() as f:
        for r in csv.DictReader(f):
            g = r['group']; saved[g] += 1
            t, inside, bad = ledger.pop((g,int(r['header_sequence'])))
            assert (int(r['header_stamp_ns']), int(r['header_meas_stamp_ns'])) == (t,t-123)
            if inside: ages[g].append((int(r['cb_ros_ns'])-t)/1e6)
            if bad: stale_cb.append(int(r['cb_mono_ns']))
    meta = json.loads((out/'recorder/meta.json').read_text())
    assert meta['state_msgs_by_group'] == saved and len(set(counts.values())) == 1
    assert meta['cmd_msgs'] == len(ticks) and meta['step_gains'][joint] == list(step.VENDOR_GAINS[joint])
    with (out/'recorder/command_edges.csv').open() as f:
        assert [(r['joint'],r['phase']) for r in csv.DictReader(f)] == [(joint,'to'),(joint,'back'),(joint,'to')]
    with (out/'recorder/steps.csv').open() as f:
        assert [int(r['index']) for r in csv.DictReader(f)] == [0]
    assert stale_cb and any(on for t,on in zip(ticks,active) if stale_cb[0]-20_000_000 <= t < stale_cb[0])
    assert not any(on for t,on in zip(ticks,active) if t > stale_cb[0]+20_000_000)
    window = [t for t in ticks if start <= t < end]
    def pct(x,p): return sorted(x)[math.ceil(len(x)*p)-1]
    hz = len(window)/20
    p99 = pct([(b-a)/1e6 for a,b in zip(window,window[1:])],.99)
    stats = {g: dict(sent=sent[g], saved=len(a), coverage=len(a)/sent[g], p95_ms=pct(a,.95)) for g,a in ages.items()}
    result = dict(groups=stats, cycles_per_s=hz, p99_interval_ms=p99, rss_growth_MiB=rss_delta/1024)
    print(json.dumps(result,indent=2), flush=True)
    (out/'metrics.json').write_text(json.dumps(result,indent=2)+'\n')
    assert 495 <= hz <= 505 and p99 <= 4
    for g,s in stats.items():
        assert s['coverage'] >= .95 and s['p95_ms'] <= 5 and min(ages[g]) >= 0, g
        assert abs(sent[g]/20/(1000/3 if g=='head' else 500)-1) <= .02, 'fixture rate: '+g

if __name__ == '__main__':
    smoke(Path(sys.argv[1]))
