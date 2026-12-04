# obs_compare — is the policy getting the same input in x2_docker as in mjlab?

Three tools that log the juggle policy's observation on both sides and compare them term by term.
They exist to separate a frame bug from a physics or actuator difference: if `ball_pos` matches, the
camera → pelvis → plate chain, the publish delay and the harness ball position are all sane, and a
remaining mismatch is elsewhere.

## 1. Record the mjlab reference

```bash
cd ~/projects/mjlab
.venv/bin/python ../x2_docker/tools/obs_compare/mjlab_obs_log.py \
  --checkpoint ~/data/tennis_a3_ckpt/model_10500.pt \
  --json-out ../x2_docker/tools/obs_compare/mjlab_obs.json \
  --steps 60
```

Use the checkpoint the deployed ONNX was exported from (`model_10500.pt` for
`x2_velocity_tennis.onnx`), so a difference cannot come from the weights. The log records the actor
observation (105 wide), the ball's plate-frame truth and the plate tilt per control tick.

`mjlab_obs.json` in this directory is that reference: 60 ticks at 20 ms, A3 10500.

## 2. Run the rehearsal

```bash
cd ~/projects/x2_docker
./start_harness.sh --tennis --no-sensors
./start_controller.sh --config x2_tennis.yaml     # press 2, then a t
```

The controller writes the observation of every control tick to
`x2_controller/logs/hardware_runs/samples_<run>.csv`, columns `obs0`..`obs104` for a 105-wide policy.

## 3. Compare

```bash
cd ~/projects/x2_docker
~/projects/mjlab/.venv/bin/python tools/obs_compare/compare_obs.py \
  --csv x2_controller/logs/hardware_runs \
  --reference tools/obs_compare/mjlab_obs.json \
  --ticks 40
```

A directory for `--csv` takes the newest `samples_*.csv`. Alignment is by tick index from the first
tick where `active_policy_identity` is `tennis`.

Read it like this:

| term | expected |
|---|---|
| `ball_pos` (102–104) | the one that matters: `(0, 0, 0.2337)` on the first tick, then the same fall. A constant offset points at the mount bias; a growing one points at the frame chain or the delay. |
| `joint_pos` (6–36) | differs by the PD sag, 0.05–0.1 rad on the arm. Not a frame error. |
| `base_ang_vel`, `projected_gravity` | differ because the base pose differs (harness band vs foot contact). |
| `command` | differs only by command sampling. |

## Known: training delays the ball by 120 ms

The observation's `ball_pos` is **6 policy ticks (120 ms) behind** the simulator's ground truth, and
the delay buffer starts filled with the spawn value, so the first 6 ticks read the spawn constant.
The shadow node publishes with 114 ms of delay against a 19 Hz estimate for the same reason. Compare
the shape of the fall, not tick-exact equality: a naive diff of the first ticks looks like a frame
error when it is the delay.

## Reading the live ball position

```bash
# inside the container, with the simulator running
cd /work/x2_docker/tools/obs_compare
python3 live_ball_world.py --json-out /tmp/live.json
```

Grabs odom, the four joint groups and `/x2/tennis/ball_plate_truth`, replays forward kinematics on
the overlay, and prints the plate centre, its tilt and the ball's world position. `BALL_WORLD_POS` in
`sim_model/build_overlay.py` was set from this output.
