# Robot Ctrl+C shutdown investigation — 2026-10-12 (+08)

## Scope

Target: `agi@172.21.204.132`. The controller runs in observe-only mode through the deployed launcher.
No joint command publishers are constructed. No mode migration, activation key, code change, build, or deployment occurs.
The default `x2_standing.yaml` and standing policy are used. D5 is not activated.

## Deployed identity

- Release: `/home/agi/xyfff/x2_policy_deploy/releases/x2-policy-d5-hardware-observe-20261012-1543/`.
- Controller SHA-256: `09a8e7fce1d35d7c71f7fa6dd935b290258afc065e62ad4667df9901c8322833`.
- Launcher SHA-256: `c5168c16cdc3d0dc8e037f8f4aab21e949d7fbf6ebf13b05b5c581cad7cec32f`.
- Final remote hash checks confirm both files remain unchanged.

## Test method and limitations

A robot-side Python harness creates a pseudo-terminal and an interactive Bash shell.
The shell starts the deployed launcher as its foreground job. Job control remains off inside the launcher.
The controller and launcher have the same foreground process group.
The harness sends byte `0x03` through the terminal. `ISIG` is enabled.
After a five-second shutdown grace period, the harness records process, signal, and terminal state.
GDB attaches only after the observe-only controller hangs. Attachment briefly stops that process.
No debugger attaches to a command-mode controller. Cleanup targets exact owned PIDs and checks process start-time identity.

This reproduces operator-shell topology on the robot. It is not a physical command-mode test.
The exact delivery of each SIGINT is not separately traced.

## Failed harness attempt retained

Monitor `77` starts at `18:15:38.822 (+08)`. Controller PID: `83799`; launcher PID: `83766`.
This harness incorrectly makes the launcher the terminal session leader.
Launcher exit can therefore send SIGHUP to the controller. The partial process status records a zombie.
The harness also fails on process disappearance and JSON serialization of terminal-control bytes.
Both processes are subsequently verified gone. This attempt does not establish controller shutdown success or failure.

Evidence: `/tmp/x2-ctrlc-132-TT5M7LXD/attempt1/ctrlc-observe-20261012T181538+0800/`.
Remote evidence: `/home/agi/xyfff/x2_policy_deploy/diagnostics/ctrlc-observe-20261012T181538+0800/`.

## Corrected reproductions

| Monitor | Start (+08) | Ctrl+C (+08) | Controller | Launcher | Result |
|---|---|---|---|---|---|
| 78 | 18:18:20.655 | 18:18:24.831 | 88844 | 88812 | Launcher exits; controller hangs; unprivileged GDB cannot attach |
| 79 | 18:21:01.055 | 18:21:05.071 | 93133 | 93106 | Same failure; privileged GDB captures the deadlock |

Both corrected tests have these results:
- The launcher is gone at the one-second observation.
- The controller remains alive at the five-second observation.
- Terminal `ICANON` and `ECHO` remain disabled after Ctrl+C.
- The controller logs `zero command publishers constructed (assertion passed)`.
- Exact SIGTERM cleanup stops the remaining controller.

Monitor `79` also records launcher status `130` and a returned shell prompt.
The launcher does not wait forever. It returns from interrupted `wait` and exits without confirming controller termination.

## Confirmed shutdown deadlock

GDB capture: controller `93133`, after the hang already exists.

Main thread, LWP `93133`:

```text
HardwareSignalHandler(int)
  -> rclcpp::shutdown(...)
  -> rclcpp::SignalHandler::uninstall()
  -> std::thread::join()
  -> pthread join waiting for LWP 93143
```

ROS deferred signal thread, LWP `93143`:

```text
rclcpp::SignalHandler::deferred_signal_handler()
  -> wait_for_signal()
  -> <signal handler called>
  -> HardwareSignalHandler(int)
  -> rclcpp::shutdown(...)
  -> rclcpp::SignalHandler::uninstall()
  -> pthread_mutex_lock(0xaaaaf896d388)
```

The main thread waits for the ROS signal thread to exit.
The ROS signal thread waits for the uninstall mutex while the main uninstall operation remains active.
This is a confirmed circular wait in signal-handler shutdown.
It is not a runtime control/inference/keyboard thread join.

The launcher `on_signal()` sends another SIGINT to the controller after terminal Ctrl+C reaches their shared foreground group.
This is a supported source of the second handler invocation. The exact two signal deliveries were not traced.
The unsafe call to `rclcpp::shutdown()` in `src/main.cc:178` permits this re-entry.

## Terminal evidence

Both corrected tests record `ICANON=false` and `ECHO=false` five seconds after Ctrl+C.
The exact cause of failed terminal restoration remains unresolved.
The source restores settings at the keyboard-loop tail and after destructor joins.
The code ignores the restoration return value.
The deadlock proves main cannot reach normal cleanup. It does not prove which keyboard restoration path ran or failed.

## Cleanup and operational status

Monitor `79` sends SIGTERM to exact controller PID `93133` at `18:21:12.118 (+08)`.
Its final owned-process check passes at `18:21:12.330 (+08)`.
Independent remote verification at `18:22:06 (+08)` finds no controller, planner worker, or estimator.
Leg, waist, and head command topics each report zero publishers. Arm is absent from the queried graph.
No remaining joint command publisher is observed.

No repair is implemented. The sensor receive-stall cause remains outside this investigation.

## Evidence

- Local monitor logs: `/tmp/x2-ctrlc-132-TT5M7LXD/robot-run.log` and `robot-run2.log`.
- Corrected attempt 1: `/tmp/x2-ctrlc-132-TT5M7LXD/attempt2/ctrlc-observe-20261012T181820+0800/`.
- Stack capture: `/tmp/x2-ctrlc-132-TT5M7LXD/attempt3/ctrlc-observe-20261012T182101+0800/gdb-backtraces-sudo.txt`.
- Results and raw terminal transcript are next to the stack capture.
- Independent cleanup and hash check: `/tmp/x2-ctrlc-132-TT5M7LXD/final-verification.txt`.
- Robot artifact directory: `/home/agi/xyfff/x2_policy_deploy/diagnostics/ctrlc-observe-20261012T182101+0800/`.

## Next action

Authorize a scoped shutdown and launcher-lifecycle repair.
The repair must keep ROS shutdown outside asynchronous signal handlers and confirm child termination.
Terminal restoration requires separate checked evidence. No automatic forced-success exit is accepted.
