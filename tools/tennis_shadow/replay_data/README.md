# Mocap replay-scatter fixture

Status: research prototype. The fixture is used only by the opt-in
`tools/tennis_shadow/publisher_mocap_replay.json` and
`x2_rl_deploy_controller/config/hardware/x2_tennis_mocap_replay.yaml`; it is not a harness,
controller, or physical-robot default.

`fixture.npz` is one compact recording of the motion-capture ball channel for playback. It carries
per-delivered-frame source time, delivery time, source frame id, both validity flags and a measured
free-flight residual. It contains **no ball position, no robot position and no donor trajectory**.
A consumer supplies its own base trajectory.

## Files

| file | role |
|---|---|
| `fixture.npz` | the fixture: 11 numeric arrays plus a `metadata_json` string |
| `build_fixture.py` | offline regeneration; reads the raw takes and the audit experiment (build only) |
| `check_fixture.py` | independent structural check; reads only `fixture.npz` and numpy |
| `fixture_format.py` | key names, dtypes, checksum rule and structural checks shared by both scripts |
| `SHA256SUMS` | sha256 of `fixture.npz` as built |

## Data dictionary

All time arrays share one origin and are in seconds. All residual values are in metres in the
motion-capture **world** frame.

| key | dtype | shape | unit | meaning |
|---|---|---|---|---|
| `capture_s` | float64 | (1862,) | s | Motive source capture time, `motive_s` shifted to the causal origin |
| `receipt_s` | float64 | (1862,) | s | recorded robot receipt time, `t_recv_ns` shifted to the same origin |
| `due_s` | float64 | (1862,) | s | monotone playback emission time, `maximum.accumulate(receipt_s)` |
| `lag_s` | float64 | (1862,) | s | `receipt_s - capture_s`; never negative |
| `frame_id` | int64 | (1862,) | - | numeric Motive source frame id, unchanged |
| `frame_id_rel` | int32 | (1862,) | - | `frame_id - frame_id[0]`; gaps and one inversion preserved |
| `ball_valid` | bool | (1862,) | - | recorded `ball_valid` |
| `robot_valid` | bool | (1862,) | - | recorded `robot_valid` |
| `residual_xyz_m` | float64 | (1862, 3) | m | measured world-frame residual; zero where unsupported |
| `residual_supported` | bool | (1862,) | - | true only for the 1,362 samples in the 34 selected flight windows |
| `window_id` | int16 | (1862,) | - | window index 0..33; `-1` where `residual_supported` is false |
| `metadata_json` | unicode | scalar | - | provenance, counts, time origin, per-window donor map, checksums |

Load with pickle disabled:

```python
import numpy as np
z = np.load("fixture.npz", allow_pickle=False)
capture_s = z["capture_s"]
```

## Time origin and causal lag

The two recorded clocks have no shared origin. `motive_s` is Motive uptime. `t_recv_ns` is the
robot's `CLOCK_MONOTONIC_RAW`. The fixture uses the audit experiment's clock convention:

```
offset_ns    = min_i(t_recv_ns_i - round(motive_s_i * 1e9))
capture_ns_i = round(motive_s_i * 1e9) + offset_ns
origin_ns    = min_i(capture_ns_i)
capture_s_i  = (capture_ns_i - origin_ns) / 1e9
receipt_s_i  = (t_recv_ns_i - origin_ns) / 1e9
lag_s_i      = (t_recv_ns_i - capture_ns_i) / 1e9
```

`origin_ns` is the earliest identified capture instant, 15651381408085 on the robot clock axis.
`origin_motive_s` is 71401.175. The first receipt is 35.445579 ms after the origin. Both stored
clocks use this one origin; they are not zeroed separately. The measured lag is:

| quantity | value |
|---|---:|
| minimum | 0.000 ms |
| median | 8.522 ms |
| p95 | 44.182 ms |
| maximum | 90.822 ms |

The absolute capture-to-receipt latency is not identified. Only the relative lag is. The offset is
chosen so the fastest observed delivery has zero lag. A playback may shift `capture_s`,
`receipt_s` and `due_s` by the same constant. It must not shift them independently.

`capture_s` is the true Motive source time, not the controller's `capture_stamp`. The controller's
mocap provider computes `capture_stamp = receipt - 0.020 s`. That is a controller convention and a
different quantity. Do not substitute one for the other.

## Delivery order and the recorded inversion

**Array order is the recorder's callback/file order. Do not sort by `receipt_s` or `frame_id`.**
The array index is the 0-based `mc_jug_2` CSV data-row index.
Frame ids normally increase. One inversion is present and is preserved:

| field | value |
|---|---|
| row | 1183 |
| previous row | 1182 |
| frame id before | 8569501 |
| frame id after | 8569500 |
| frame-id step | -1 |
| capture step | -8.333 ms |
| receipt step | -2.383 ms |
| `due_s` step | 0.000 ms |
| extra lag added by `due_s` | 2.383 ms |

The later callback carries the older frame. A controller store that requires a strictly newer
`frame_id` or receipt stamp rejects this row. `receipt_s` keeps the recorded backward step.
`due_s` holds the previous receipt at this row, so a monotone scheduler emits the events in the
recorded order without a negative wait.

`frame_id_rel` starts at 0 and ends at 2285. It retains the missing source ids. There are 424
missing unique ids in the 2,286-id range, and 1,862 delivered rows.

## Residual construction

The timing, frame ids, validity flags and the selected windows come from `mc_jug_2`. Its position
trajectory is not packaged. The residuals come only from accepted free-flight arcs of
`mc_jug_1`, `mc_jug_3`, `mc_jug_4` and `mc_jug_5`.

The construction reuses `reproduction/residual_order/compare_order.py` at seed 0:

* 34 target free-flight windows from `mc_jug_2`, 1,362 source samples, 654 policy reads.
* 131 eligible donor arcs across the four donor takes; 23 are used by this seed.
* One contiguous donor residual section per target window. Donor eligibility is by duration only.
  Physical source-time spacing is preserved. There is no stretching, amplitude scaling or speed
  matching.
* Linear interpolation is used only where a target slot falls inside the donor arc but has no
  donor measurement at that slot. 1,077 of 1,362 supported samples are direct donor measurements;
  285 are interpolated. This matches seed 0 of `by_seed.csv`.
* The RNG draw order matches `compare_order.main`: `choice`, `integers`, then the unused
  `permutation` that the shuffled arm consumes. Omitting the permutation changes later donors.

The fixture stores only the resulting world-frame residual vector per delivered row. It has no
donor arrays and no runtime donor-selection code.

### Support and the zero rule

`residual_supported` is true exactly for the 1,362 samples in the 34 selected windows. Every other
row, including contact and invalid rows, has `residual_xyz_m = [0, 0, 0]` and
`residual_supported = false`. Absent source ids are not represented. **Zero outside support
is a defined no-contribution placeholder, not a measured zero error.** A consumer must ignore
`residual_xyz_m` where `residual_supported` is false, or add zero, but must not read it as
accuracy.

Residual magnitudes over the supported samples:

| quantity | value |
|---|---:|
| radial RMS | 12.084 mm |
| axis RMS x / y / z | 6.016 / 6.438 / 8.270 mm |
| maximum absolute component | 40.754 mm |

The sign is `residual = measured_position - ballistic_fit`; add it to the base position. The values
are per-arc ballistic-fit residuals. The fit removes a constant and a linear component inside each
donor arc, so this is scatter, not absolute bias.

## Playback loop

Use `due_s` for the emission schedule and `capture_s` for the source time. The loop below keeps
the recorded delivery order and never emits before the capture:

```python
import time
import numpy as np

z = np.load("fixture.npz", allow_pickle=False)
due = z["due_s"]                 # monotone, same origin as capture_s
start = time.monotonic()
for i in range(len(due)):
    time.sleep(max(0.0, start + due[i] - time.monotonic()))
    capture_wall = start + z["capture_s"][i]       # capture is never after this instant
    residual = (z["residual_xyz_m"][i]
                if z["residual_supported"][i] else np.zeros(3))
    observed_world = base_position_at(z["capture_s"][i]) + residual
    # emit frame_id=int(z["frame_id"][i]), ball_valid=bool(z["ball_valid"][i]),
    #      robot_valid=bool(z["robot_valid"][i]), stamp=capture_wall, point=observed_world
```

`base_position_at` is the consumer's own trajectory in the consumer's own time base. Map
`capture_s` to that base with one offset. Do not re-zero `capture_s` and `due_s` separately.

For a loop that starts at the first delivery instead of the first capture, subtract one constant
from `capture_s`, `receipt_s` and `due_s`. That keeps `lag_s` and `due_s - capture_s` unchanged.

## Regeneration

The raw recording and the audit scripts are explicit **build-only** dependencies. The fixture has
no runtime dependency on either. Relative source paths in `metadata_json` are provenance strings;
no consumer opens them.

```sh
cd /home/agiuser/projects/x2_docker
python3 -B tools/tennis_shadow/replay_data/build_fixture.py \
  --audit-root /home/agiuser/data/robot234_runs/mocap_stream_audit_20261119
```

The builder asserts the sha256 of the five `mocap.csv` files and of `compare_order.py` and
`stream_store.py`. A changed input stops the build. It writes `fixture.npz` and `SHA256SUMS`.

The default output is `tools/tennis_shadow/replay_data/fixture.npz`.

## Verification

```sh
cd /home/agiuser/projects/x2_docker
python3 -B tools/tennis_shadow/replay_data/check_fixture.py
```

The checker verifies the schema, dtypes, lengths, counts, time causality, the one inversion, the
residual support rule and all array checksums. It reads no raw file and imports no audit code.

## Provenance

The numerical content depends only on these files:

| file | sha256 |
|---|---|
| `raw/mc_jug_1/mocap.csv` | `d779ed98342d3231a74415f50d7b6860b2f3e6a5f07093f92e3f655fed86b7fe` |
| `raw/mc_jug_2/mocap.csv` | `7be5f206a015de2102b326d976a30f399b285ee3dcb0d54e613a826d2e4b58ea` |
| `raw/mc_jug_3/mocap.csv` | `c455093e0b867944933e9298306cb0c0f04b8d987d08fd99782c56b3ae1c9016` |
| `raw/mc_jug_4/mocap.csv` | `5bca60a4d9c3bf305efb31147ee048dd8c7ffd2085131105db17004bda89eee8` |
| `raw/mc_jug_5/mocap.csv` | `257fa305d200931cb23988c5e68706e6af8d3b442d0475aea2f050c0e68d1bf5` |
| `reproduction/residual_order/compare_order.py` | `77b01b2b6688f38fc9749efad168d711e75e1e385f2d026528a120c35da02b55` |
| `reproduction/validation/stream_store.py` | `3dadc53637aca6260e31a3ff3eba3824339239dc02123b9f66966a53354753f7` |

`reproduction/residual_order/RESULT.md` (`48cac436...`) supplied the experiment design and the
reported medians. `RECORDING-SUMMARY.md` (`719e4817...`) supplied the recording format and clock
definitions. Both hashes are recorded in `metadata_json`.

## Counts and checksums

| quantity | value |
|---|---:|
| delivered rows | 1,862 |
| unique source ids | 1,862 |
| source-id range | 2,286 |
| missing unique source ids | 424 |
| ball-invalid rows | 7 |
| robot-invalid rows | 0 |
| flight windows | 34 |
| supported residual samples | 1,362 |
| unsupported residual samples | 500 |
| policy reads inside the windows | 654 |
| donor arcs available / used | 131 / 23 |
| NPZ bytes | 87,212 |
| NPZ sha256 | `3d91e63afcf31c79b48bc7787b28be1051ab9e52e0b48ad04a098626a629b950` |

`meta.ids_skipped` is 426, not 424: the one out-of-order pair appears in two delivered id gaps.
The unique missing-id count is 424.

Array checksums are stored in `metadata_json.array_sha256`. They cover dtype, shape and the
little-endian C-order bytes. The NPZ file hash is a build artifact; the array checksums are the
stable reproducibility check.

## Limitations

* **This first profile replays scatter by trace time, not live contact phase.** A residual block
  is attached to a fixed `mc_jug_2` free-flight window and applied at that row's `capture_s`.
  A playback ball in contact at a supported trace time still receives the free-flight residual.
  A playback ball in free flight at an unsupported trace time receives zero.
* Residual support is only the 34 selected windows. Contact and invalid rows receive zero;
  absent source ids are not rows. That zero is not an accuracy claim.
* The residual is per-arc ballistic-fit scatter from other takes. It carries no absolute bias and
  no capture-to-receipt latency.
* `mc_jug_2` supplied timing, ids and window selection only. It is not a second blind holdout; it
  was inspected in the prior experiment.
* No absolute capture-to-receipt latency is identified. All ages derived from this fixture are
  relative to the causal origin above.
* No mocap-world to simulator or robot transform is packaged. The consumer must express its base
  trajectory in the same motion-capture world frame as the residual.
* Only the opt-in simulation replay profile uses this fixture. The shipped stereo default is unchanged.
