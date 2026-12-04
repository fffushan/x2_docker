# Sensor-stale regression test

One test. N sessions. Fresh simulator each session. Fixed instrument set. Evidence kept.

## Run

```bash
cd /home/agiuser/projects/x2_docker
N=6 OBS=60 ./tools/sensor_stale/stale-test.sh
```

- `N` — number of sessions (default 6).
- `OBS` — observation seconds per session (default 60).

The driver restarts the simulator before each session, runs one controller session,
and writes results to `stale-test/<timestamp>/`. Every session sets
`X2_RECEIVE_DEBUG=1`, so the controller's receive-debug logger runs and its log is kept
with the session evidence.

## DDS interface (simulation only; default loopback)

Both simulation lanes pin CycloneDDS to `lo` by default. On the host Wi-Fi interface the
publisher's DDS threads block in `sendmsg` until socket send-buffer space frees. No
datagram exists during the block, all six sensor topics go silent together, and the
controller latches `sensor_stale`. Section 10 of
[`docs/reports/REPORT-sensor-stale.md`](../../docs/reports/REPORT-sensor-stale.md) records
the measured pair. The resolution lives in `tools/sensor_stale/dds_iface.sh`, and both
drivers use it.

| Setting | Effect |
|---|---|
| nothing set | pin `lo`: the driver writes `<run>/dds_cyclonedds.xml` for `ROS_DOMAIN_ID`, exports `CYCLONEDDS_URI=file://...`, and forwards it to the simulator, the controller and every probe |
| `X2_DDS_IFACE=<iface>` | pin that interface instead of `lo` |
| `X2_DDS_IFACE=host` | explicit opt-out: no pin, the host network |
| `X2_DDS_URI_ACCEPT=1` | accept an inherited `CYCLONEDDS_URI` in the `host` opt-out |

```bash
N=1 OBS=20 ./tools/sensor_stale/stale-test.sh                    # pins lo (default)
X2_DDS_IFACE=host N=1 OBS=20 ./tools/sensor_stale/stale-test.sh  # host network, opt-out
```

An unknown interface name is refused before anything starts, with the available list. A
conflicting inherited `CYCLONEDDS_URI` is refused, never ignored. `stale-test.sh` reads the
running simulator's `/proc/<pid>/environ` before each session and refuses the run when the
simulator does not carry the same value; that message names the `X2_DDS_IFACE=host` opt-out.
The value is recorded in `<run>/dds.json` and in the `dds_iface` column of `summary.csv`, and
per session in `sim_dds.txt` (simulator environment) and `dds.txt` (session environment).

A reader-only pin is not a fix. If the controller is pinned and the simulator is not, the
publisher stays on the host network and the reader receives no data, so that session has no
result.

`sim.sh` forwards an inherited `CYCLONEDDS_URI` to the simulator launch and to its own ROS
probes. It never sets a default: with the variable unset, its `docker exec` command lines are
unchanged.

## Verdict

| Result | Meaning |
|---|---|
| any session emits `LATCH: sensor_stale` | the defect is observable — test is valid |
| `0/N` sessions latch, with `gap_us` still ~100 ms | a candidate fix suppressed the latch without removing the stall |
| `0/N` sessions latch, with `gap_us` small | the stall is gone |
| `error` sessions | harness fault, not a result |

A `sensor_stale` latch is a result even when an unrelated evidence-copy failure also makes
the same session exit `3`. The driver counts that session as `STALE` and counts the
harness fault separately in `harness_errors`.

A session is an `error` when it produced no latch and did not produce both its own
finalized `events_<run>.jsonl` and the receive-debug log from the controller started for
that session. Such a session also increments `harness_errors`, which counts every `rc=3`
session. If no session latches and at least one session has a harness error, the driver
prints `VERDICT: INVALID`, not `FAIL`, because the negative result is not established.

The per-session `gap_us` max in `summary.csv` is read from `evidence.jsonl`. A session
without current evidence has no gap measurement, so its `gap_max_us` column is `-` and
the session is also a harness error. A `sensor_stale` latch in that session still counts
as `STALE`. The console carries `receive_diagnostics` only when a latch occurs, so a
console-derived maximum reads 0 for a clean session and says nothing about the stall.

`hook_gap_max_ms` is different: `/tmp/x2_hook_state` is the simulator shim's own ~20 Hz
`mj_step` heartbeat, not a publisher-timing measurement. A missing or gapped hook log means
that heartbeat was not measured (`-`); it never changes the result class, the verdict, or
`harness_errors`, and it does not identify a pause or a root cause. The session cleanup stops
its probes with SIGKILL, so a session `hook.log` normally ends without a `STOP` record;
`STOP` appears when the probe ends on SIGTERM/SIGINT, a time limit or a record limit.

## Preconditions

1. `sim.sh` works for robot `x2_suspended`.
2. The controller is installed at `/tmp/final-install` (the session script sets
   `X2_WORKSPACE_SETUP=/tmp/final-install/setup.bash`). The install must include the
   receive-debug logger (`receive_debug.cc`), or every session exits `3`. Rebuild that
   install after any source change, or the test measures the previous build.
3. `/work` in container `x2-humble` is the parent of the repository, so this repository
   appears at `/work/x2_docker`.

Rebuild the install:

```bash
docker exec --user dev --workdir /work x2-humble bash -lc '
  set +u; . /opt/ros/humble/setup.bash; set -u
  export AMENT_PREFIX_PATH=/home/dev/union_aimdk_msgs/prebuilt_x86_64:${AMENT_PREFIX_PATH:-}
  export CMAKE_PREFIX_PATH=/home/dev/union_aimdk_msgs/prebuilt_x86_64:/usr/local
  cd /work/x2_docker/x2_controller
  colcon build --build-base /tmp/fix-build --install-base /tmp/final-install \
    --packages-select x2_rl_deploy_controller'
```

## One session

```bash
docker exec --user dev --env OBS=60 x2-humble bash \
  /work/x2_docker/tools/sensor_stale/x2_stale_session.sh /tmp/one
```

Exit codes: `0` sensor_stale, `1` another latch (tilt), `2` timeout, `3` harness error.
A missing current-session events file or receive-debug file also returns `3`.

Protocol inside a session: `2` (JOINT_DEFAULT), then `a+3` (standing), then `a+6`
(tracking). Standing alone falls within seconds in this harness, and a tilt latch stops
the sensor watchdog for the rest of the run.

## Evidence integrity

The session script records a wall-clock session start epoch in `session_start.txt` before
it launches the controller. It first removes any previous `evidence.jsonl`,
`receive-debug.log`, `latch.txt`, `session_start.txt`, `udp.log`, `udp_probe.err` and
`hook.log` from the output directory. `udp.log` matters because `x2_udp_probe.py` creates
it with `O_EXCL`: a stale file would stop the probe before the new session starts. The
controller writes `events_<run>.jsonl` only when it finalizes evidence on shutdown, so the
script stops the controller first. It then accepts an events file only if the file is
newer than the start marker and the first event's `t` is not earlier than the recorded
session start. A rejected file leaves no `evidence.jsonl`, and the session exits `3`. The
receive-debug log is selected from the exact path the controller prints, not from a
directory scan; its header `start_system_us` must also belong to the current session.

## Self-tests

The console-line parser, the session classifier, the `udp.log` status rule (`ok`,
`truncated`, `fatal`, `no_socket`, `no_rxq`, `missing`), the UDP-probe sampling records, cap
stops and interval refusal, the probe cleanup pattern, the hook-probe logic, and the DDS
interface resolution have host-side self-tests. They need no container, ROS, or controller:

```bash
bash tools/sensor_stale/x2_stale_session.sh --selftest
bash tools/sensor_stale/stale-test.sh --selftest
python3 tools/sensor_stale/x2_hook_probe.py --selftest
python3 tools/sensor_stale/x2_udp_probe.py --selftest
python3 tools/sensor_stale/dds_config.py --iface lo --domain 0 | head -3
```

The DDS self-tests in `stale-test.sh --selftest` cover the resolution rules (default `lo`,
explicit interface, `host` opt-out, accepted and refused inherited `CYCLONEDDS_URI`), the
refusal message that names the opt-out, and the inertness of the `sim.sh` forwarding: they
run `sim.sh` with a stub `docker` on `PATH`, capture the composed `docker exec` argv, and
require the unset form to equal `HEAD:sim.sh`.

The console-line parser self-test reads the committed fixture
`fixtures/receive_debug_console.txt`. Git ignores `*.log`, so the fixture keeps a `.txt`
suffix to stay usable from a clean checkout. The `udp.log` status self-test reads the
committed fixtures `fixtures/udp_fatal_rxq.txt` and `fixtures/udp_zero_socket_rxq.txt`.
It also checks that an early zero-socket `RXQ` record does not hide a later record from a
mapped socket.

The UDP-probe self-test drives a synthetic 100 ms queue excursion at a 10 ms interval and
checks that 10 samples record it. It also drives a record-limit and a byte-limit stop and
checks the `STOP` reason and the `truncated` marker, and it checks that an interval the caps
cannot cover is refused with exit code 2 and no log file. It needs no simulator and no
`/proc`.

The hook-probe self-test uses the committed fixture `fixtures/x2_hook_state.txt` and a fixed
clock. It covers the state-line parser, the UTC+8 timestamp, the record fields and the
heartbeat-gap classification. It does not need `/tmp/x2_hook_state` or a running simulator.

## Evidence per session

`stale-test/<ts>/s<N>/`:

| File | Content |
|---|---|
| `controller.log` | console output, latch lines, engagement lines |
| `evidence.jsonl` | finalized current-session controller evidence: 1 Hz `receive_diagnostics` per topic (`gap_us`, `entry_us`, `lock_us`, `dur_us`, `sdelta_us`) |
| `session_start.txt` | wall-clock epoch recorded before the controller launch; used to validate the current run's evidence |
| `receive-debug.log` | controller receive-debug log (`X2_RECEIVE_DEBUG=1`): 1 Hz snapshots plus bounded stall transitions, middleware ID and per-thread wait data; 16 MiB / 3600-snapshot cap |
| `latch.txt` | first latch line, if any |
| `udp.log` | per-socket kernel `drops` and `rxq_bytes` (socket receive-queue memory in bytes, not datagram counts), sampled every 10 ms: one `SAMPLE` record per mapped controller socket per sample. A cap that ends the probe writes `STOP reason=record_limit` or `STOP reason=byte_limit` with `truncated=1`. |
| `udp_probe.err` | stderr of `x2_udp_probe.py`: its refusal message when the interval does not fit the caps, or a traceback. Empty when the probe ran cleanly. |
| `schedprobe.log` | per-thread runqueue wait, `state`, `wchan` for the controller |
| `simprobe.log` | simulator CPU percentage and thread count |
| `wit.log` | independent subscriber: arrival gaps and header-stamp gaps |
| `pause_A.log` | independent CPU loop: reports when the machine itself stalls |
| `hook.log` | simulator-shim heartbeat from `/tmp/x2_hook_state`: `START`, `HEARTBEAT`, `MISSING`, `STALE`, `STOP`, `ERROR`, each with epoch, `mono`, `utc8`, `mtime_ns` and the complete state line when available. `MISSING` means unknown / not measured. |
| `dds.txt` | the `CYCLONEDDS_URI` this session received and exported to the controller and every probe, or `unset` |
| `sim_dds.txt` | the `CYCLONEDDS_URI` read from the running simulator's `/proc/<pid>/environ`, or `unset`; the driver refuses the run when it differs from the forward value |
| `summary.csv` | one row per session; `udp_inst` says what the session's `udp.log` supports (`ok`, `truncated`, `fatal`, `no_socket`, `no_rxq`, `missing`), and `rxq_max_bytes` is `-` unless `udp_inst=ok`; `hook_gap_max_ms` is the largest measured simulator-shim heartbeat gap, `-` when not measured; `dds_iface` is the resolved interface, `<iface>`, `host` or `host+inherited` |

## Probes

| Probe | Purpose |
|---|---|
| `x2_witness.py` | second subscriber; arrival gap versus header-stamp gap. Its own lateness is indistinguishable from a stall, so it is corroboration only. |
| `x2_udp_probe.py` | every UDP socket the controller owns, from `/proc/net/udp`: per-socket `drops` and `rxq_bytes` (socket receive-queue memory in bytes), sampled every 10 ms. No controller socket is excluded and discovery ports are not filtered out. |
| `x2_schedprobe.py` | `/proc/<tid>/schedstat`, `state`, `wchan` for the controller's threads. `WAIT` = runnable but not scheduled. `SLEPT`/`BLOCKED` = asleep in the kernel. |
| `x2_simprobe.py` | simulator CPU and thread count from `/proc`. |
| `x2_pause_probe.py` | no ROS, no DDS: reports when its own loop is held off, i.e. the machine stalled. |
| `x2_hook_probe.py` | read-only reader of `/tmp/x2_hook_state`, the simulator shim's ~20 Hz `mj_step` heartbeat: `mtime_ns`, the complete state line, and updates whose interval exceeds 150 ms. A gap is a gap in this shim file only. It is not a publisher-timing measurement and not proof of a pause or a root cause. |

## UDP probe sampling

`x2_stale_session.sh` starts `x2_udp_probe.py` with `--interval-ms 10`. The probe default
is 100 ms, and a 100 ms sample period cannot resolve a ~100 ms queue excursion: the two
are the same size, so one sample can land outside the excursion.

At every sample the probe writes one `SAMPLE` record for each mapped controller UDP
socket, whether the queue changed or not:

```
SAMPLE seq=<pass> pid=<pid> fd=<fd[,fd]> inode=<inode> lport=<port> txq_bytes=<n> rxq_bytes=<n> drops=<n>
```

Every record also carries the epoch, `mono` and `utc8` fields. All sockets of one sample
share the same `seq`. Controller PID, FD and inode attribution is unchanged, and the
`SOCK`, `DROPS`, `JOIN`, `CLOSED`, `RXQ`, `NS`, `ERR`, `LOST` and `STOP` records are kept.

`txq_bytes` and `rxq_bytes` are socket memory in bytes, exactly as `/proc/net/udp` prints
them. They are not datagram counts. A nonzero `rxq_bytes` shows that data waited in a
socket. It does not show how many datagrams arrived, and it does not name a cause. A zero
`rxq_bytes` in every sample shows only that no data waited at those sample instants: an
arrival and its consumption can both fall between two samples, so an empty `SAMPLE` is not
proof that nothing arrived. The `NS` records are network-namespace counters, so they are
context, not attribution: a still `NS` counter is not proof that the controller received
nothing.

`stale-test.sh` reads the `RXQ total=<n> max=<n>` token of `udp.log`. That token is
unchanged, so the driver needs no update.

Log caps: one pass writes at most `3 * 4 + 1 = 13` records, namely a `SAMPLE`, a `SOCK` and
a `DROPS` record per socket and one `RXQ`. The horizon is the probe's whole lifetime in a
session, not the `OBS=60` window: 3 s before the controller, up to 60 s waiting for the
controller menu, 8 s of protocol steps, then 60 s of observation, which is 132 s. At 180 s
and 10 ms the worst case is 234 000 records and 57 MiB, against caps of 400 000 records and
96 MiB. An interval that does not fit the caps stops the probe before it creates its log,
with a message on stderr, kept in `udp_probe.err`, and exit code 2. The probe never signals
a process.

A cap that ends a run writes `STOP reason=record_limit` or `STOP reason=byte_limit` with
`truncated=1`. That log covers only part of the session, so its maxima are partial.
`stale-test.sh` detects the marker, reports `rxq_max_bytes` as `-`, prints a `WARNING`, and
writes `udp_inst=truncated` in `summary.csv`.

A `FATAL` record means the probe raised an exception. The probe writes it and closes the
log without a `STOP` record, so the log ends early and its maxima are partial:
`stale-test.sh` reports `udp_inst=fatal` and `rxq_max_bytes=-`.

An `RXQ` record with `sockets=0` means the probe had no mapped controller UDP socket at
that sample, so its `total=0 max=0` is not a measurement. When every `RXQ` record in the
log has `sockets=0`, the probe never mapped a controller UDP socket, and `stale-test.sh`
reports `udp_inst=no_socket` with `rxq_max_bytes=-`. A log with any record at
`sockets>=1` is measured: `max=0` is then a measured zero, reported as `0` with
`udp_inst=ok`.

A log whose probe the session cleanup stopped with SIGKILL has no `STOP` record at all. A
missing `STOP` record alone does not show that the run was complete: a probe that raised
writes `FATAL` and no `STOP` either. The driver reports a maximum only for a log with no
cap `STOP`, no `FATAL`, and at least one `RXQ` record from a mapped socket.

## Pitfalls, each of which produced a wrong conclusion once

1. **Stale install.** A reverted source with an old `/tmp/final-install` measures the old
   build. Check a latch message: it prints the limit actually used.
2. **Toppled simulator.** Reusing a simulator after a fall makes standing fail in seconds.
   The driver restarts the simulator every session for this reason.
3. **Console-derived `gap_us`.** Reads 0 on a clean session. Use `evidence.jsonl`.
4. **Witness gaps.** The witness can report 100 ms lateness while the controller is
   healthy (measured). Confirm with the controller's own `entry_us`.
5. **`a+7` without `--tracking-policy`.** Refused; the D5 lane does not run.
6. **D5 lanes fall within 5 s**, and a tilt latch hides the sensor watchdog.
7. **Duplicate probes.** Two probes writing one log corrupt it. The scripts track PIDs
   and abort on unexpected counts.
8. **Self-matching cleanup.** A kill pattern can match the shell that runs it.
9. **Previous-run evidence.** `events_<run>.jsonl` appears only at controller shutdown. A
   copy taken before the controller stops selects an older run's file. The session script
   stops the controller first and rejects any file whose first event precedes
   `session_start.txt`.
