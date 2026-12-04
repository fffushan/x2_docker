# X2 joint command latency probe — runbook

Measures the **forward transport delay** of the joint command path
(controller publish → ROS 2/HAL → bus → the driver's control law), to check the
`0–10 ms` that mjlab models (`ActuatorCfg.delay_min_lag`/`delay_max_lag`).

Why a step and why torque: the only externally visible effect of that path is the
joint's own feedback, so we apply a small repeatable step to the ankle-pitch
position target and read the onset of the **measured torque**. The current loop
responds far faster than the joint accelerates, so the torque onset is the
arrival time and the mechanical/PD response does not contaminate it (which is
what made the earlier cross-correlation numbers unusable — they were mostly PD
dynamics, and the sim already reproduces those within ~20 ms).

Tools, both in this directory:
- `x2_joint_latency_probe.py` — the excitation. Command-only; does not record.
- `x2_joint_latency_analyze.py` — offline dead-time analysis + plot (laptop, `rosbags`).

## Preconditions

0. **Nobody else is using the robot.** It is shared. Check first, and coordinate with
   the owner of anything you find — a controller of theirs on the joint command topics
   will fight ours (and vice versa):
   ```bash
   pgrep -af "[x]2_rl_deploy_controller"   # other people's controllers
   pgrep -af "[x]2_joint_latency_probe"    # ours, must be empty before starting
   who                                     # other people logged in
   ```
   Note the brackets in the pgrep patterns so the check does not match its own shell.
1. **Robot suspended** on the harness, area clear, e-stop reachable.
2. **The RL controller must NOT be running.** The probe is the sole publisher on
   `/aima/hal/joint/*/command`; two publishers fight the joints.
   Confirm nothing is holding `bin/launch.sh` / the container.
3. **Develop_MC + IN_READY.** This is the same gate `launch.sh --hardware` applies
   (`require_develop_mc`). In `launch.hardware.sh` the migration is
   `ros2 run py_examples migrate_system_state Develop_MC`, then it polls
   `GetSystemState` until `cur_state == Develop_MC` and `curr_status.value == 1`.

## Steps

```bash
# 0. copy the probe to PC2 (analysis runs on the laptop)
scp analysis/native_capture/x2_joint_latency_probe.py agi@172.21.204.236:/home/agi/

# 1. on PC2 — verify the mode (read-only, changes nothing)
python3 /home/agi/x2_joint_latency_probe.py --check
#    expect: state='Develop_MC' status=1 (IN_READY)  -> SAFE
#    if not, either migrate with --migrate (runs the same command launch.sh uses)
#    or switch mode the way you normally do and re-check.

# 2. on PC2 — dry run: latch state, build messages, publish nothing
python3 /home/agi/x2_joint_latency_probe.py --dry-run --yes

# 3. on PC2 — start the capture in one shell (tool lives at ~/xyfff/native_capture/)
cd ~/xyfff/native_capture
./x2_capture.sh check
./x2_capture.sh start --label latency-ankle

# 4. on PC2 — in another shell, arm and run the pulse train
python3 /home/agi/x2_joint_latency_probe.py \
    --joints left_ankle_pitch_joint,right_ankle_pitch_joint \
    --amplitude 0.03 --hold-ms 500 --ramp-ms 400 --settle-ms 400 --pulses 20 \
    --rate-hz 200 --log /tmp/latency_schedule.jsonl
#    ~1.3 s per pulse, ~26 s total.  Longer periods cost only wall-clock: the
#    measurement needs ~20 pulses for a sub-ms mean, not a high pulse rate.
#    it prints the verdict, then asks for an explicit suspended confirmation
#    (--yes skips the prompt). Ctrl-C always commands the baseline hold first.

# 5. on PC2 — stop and finalize the capture
./x2_capture.sh stop

# 5b. on PC2 — RELEASE THE ROBOT (do not skip)
python3 /home/agi/x2_joint_latency_probe.py --passive --passive-seconds 6 --yes
#    The probe's last command is otherwise a BASELINE HOLD WITH THE STANDING GAINS,
#    so the robot keeps actively holding its pose (leg torques ~50-135 Nm) until
#    something else commands it.  --passive publishes the native DAMPING profile
#    (kp=0, native kd) on all 31 joints - exactly the controller's own DAMPING
#    state - after which measured torques fall to ~0.1-0.3 Nm and the joints move
#    freely.  The HAL keeps the last command, so this is what leaves it loose.
#    Make sure the robot is supported or on the ground before running it.

# 6. on the laptop — analyse
uv run --with rosbags python3 analysis/native_capture/x2_joint_latency_analyze.py \
    <pulled bag dir> --joint left_ankle_pitch_joint --amplitude 0.03 \
    --out /tmp/latency_analysis
```

## What it sends

* **All 31 joints** are published on the four groups every tick, held at the pose
  latched from the state topics (no initial motion), with the **measured native
  standing gains** (`x2_native_profile.yaml`) — so nothing goes limp.
* The selected joint(s) step `baseline → baseline + amplitude` **sharply**, hold, and
  return to baseline over a **ramp** (`--ramp-ms`), then stay quiet (`--settle-ms`).
  Only the *rising* edge is measured, so the ramped return removes one sharp
  excitation per pulse — and with it most of the vibration — at no cost to the
  measurement.  Keep the rise a true step: it is what makes the dead time read as
  a flat interval.
* `amplitude` is capped at 0.05 rad (2.9°); at the ankle's `kp = 40` that is a
  ~1.2 Nm torque step, comfortably above the ~0.04 Nm effort noise floor.
* Default target: **both ankle pitches together** (symmetric → no net roll/yaw
  moment). One joint works too (`--joints left_ankle_pitch_joint`).
* Every command is stamped with `header.stamp` at the publish call, exactly as the
  controller does, so the step instant is in the bag.

## What to report

Per pulse, `dead_time = (response onset) − (header.stamp of the stepped command)`.
The analyser reports three onsets (effort / velocity / position); **`effort` is the
transport estimate**.

Resolution: the HAL state topics run at ~500 Hz → 2 ms per sample; averaging ~20
pulses puts the *mean* well under 1 ms.  Measured 2026-09-30 on
`left_ankle_pitch_joint` (20 pulses, 0.03 rad, kp=40): **torque onset median 6.02 ms**
(IQR 5.11-6.17), velocity 8.02 ms, position 15.50 ms - the expected
cascade, against a commanded `kp*Δq = 1.2 Nm` step.  A few tenths of a degree of
joint motion is normal and sufficient: the timing is carried by the *measured
torque*, so the robot need not visibly move.

**Report the difference, not the absolute.** Replay the identical pulse in the
simulator (which has exactly 0–10 ms modelled transport and the *measured*
hardware PD gains) and quote `Δdead_time(sim vs hardware)`. That cancels the
mechanical/PD part that the absolute number still contains.

## Caveats

* This measures the **forward** path only. Loop stability also depends on the
  **observation** delay, a different axis (`sensor_age_us` in the controller
  evidence, ≤1 control step in the sim). Do not conflate them.
* If no onset is detected, the pulse is shorter than the dead time or the
  threshold is too high: raise `--hold-ms` (the pulse must outlast the dead time)
  or lower `--k`. The analyser treats a missing onset as censored, not as zero.
* Optionally try a dry run on a harmless joint (`--joints head_yaw_joint`) first:
  it is not load-bearing and validates the plumbing. Note the head/wrist groups
  may sit on a different bus, so keep the dry run and the real ankle measurement
  separate when reporting.
