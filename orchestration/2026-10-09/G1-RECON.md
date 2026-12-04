# G1 design reconnaissance

Lane: `reviewer` / `lz-fast/gpt-5.6-luna:max`, run `ee6c0251-9f0c-4967-9602-737044179e7b`.
Read-only. No file modified, no ROS container, no simulator, no build.
Worktree `runner-seam-20261009T160517+0800` at commit `d55a122`.
Report below is the lane's output, verbatim.

## A. The four command sources

Common path: `ControlLoop` accepts only a matching, fresh result (`active_policy_` plus generation), then calls `pipeline_.Step` and `PublishGroupCommands` (`src/hardware_runtime.cc:2750-2764`, `"result.policy == active_policy_.load()"`; `src/hardware_runtime.cc:2902-2910`, `"step_ok = pipeline_.Step(...)"` and `"PublishGroupCommands(...)"`).

### Standing policy

- Raw action: `ort_session_` runs the standing model. The result is tagged `STANDING` and stored in `latest_inference_` (`src/hardware_runtime.cc:1886-1927`, `"result.policy = ActivePolicy::STANDING"` and `"latest_inference_ = std::move(result)"`).
- Target: `JointCommandPipeline::Step` calls `BuildAdapterTarget`; the target is `default_joint_pos + raw_action * action_scale`, with metadata gains scaled by `gain_multiplier` (`src/policy_adapter.cc:274-293`, `"target->position(i) = ..."`).
- Handoff: `Step` emits named maps. `PublishGroupCommands` consumes them and updates `last_target_position_` and `last_published_*` (`src/joint_command_pipeline.cc:45-60`; `src/hardware_runtime.cc:2525-2534`).
- Active condition: the member is `active_policy_`, initially `STANDING` (`include/.../hardware_runtime.h:608-613`). `RequestStandingPolicy` requires completed `JOINT_DEFAULT`, increments `engagement_generation_`, sets `STANDING`, then enters `RL_BLEND` (`src/hardware_runtime.cc:3142-3146`, `src/hardware_runtime.cc:3171-3176`). Keyboard `a` then `3` calls it (`src/hardware_runtime.cc:4658-4668`). The configured source is `policy.adapter: velocity` (`config/hardware/x2_standing.yaml:25-42`).

### PPO/tracking policy (`tracking_session_`)

- Raw action and reference: `tracking_session_` returns action, reference joint position/velocity, and body tables (`src/hardware_runtime.cc:1752-1831`, `"tracking_session_->Run(..., 7)"`). The action and references enter `latest_inference_` with policy `TRACKING` (`src/hardware_runtime.cc:1821-1831`).
- Target: the same `JointCommandPipeline::Step` and metadata formula are used. Before target conversion, the control loop applies each new reference once, guarded by `tracking_ref_seq_` (`src/hardware_runtime.cc:2419-2431`, `"latest_inference_.seq != tracking_ref_seq_"`).
- Handoff: the active pipeline is reinitialized with `tracking_metadata_` and `tracking_pipeline_params_`, then begins from measured position and last published gains (`src/hardware_runtime.cc:3311-3315`). The members are `tracking_session_`, `tracking_adapter_`, `tracking_metadata_`, `tracking_pipeline_params_`, and `tracking_ref_seq_` (`include/.../hardware_runtime.h:422-435`).
- Active condition: `tracking_now` requires `active == TRACKING`, a configured session, and the tracking observation width (`src/hardware_runtime.cc:1495-1500`). Fresh command acceptance still requires matching policy and generation (`src/hardware_runtime.cc:2762-2764`). Keyboard `a` then `4` calls `RequestTrackingPolicy` (`src/hardware_runtime.cc:4670-4673`). The configured block is `tracking_policy` with `adapter: tracking` and 31-action output (`config/hardware/x2_standing.yaml:65-76`).

### Vendor tracking lane

- Raw action and reference: the vendor session returns 29 actions plus 29 reference position and velocity values (`src/hardware_runtime.cc:1833-1875`, `"vendor_tracking_session_->Run(..., 3)"`). The result is tagged `VENDOR_TRACKING` and stored in `latest_inference_` (`src/hardware_runtime.cc:1863-1875`).
- Target: `vendor_tracking_adapter_` consumes the reference output once per inference sequence (`src/hardware_runtime.cc:2385-2395`). `pipeline_.Step` then converts the 29-action result through vendor metadata.
- Handoff: the vendor lane reinitializes `pipeline_` with `vendor_tracking_metadata_` and `vendor_tracking_pipeline_params_` (`src/hardware_runtime.cc:3494-3498`). Its members are listed at `include/.../hardware_runtime.h:514-526`.
- Active condition: `vendor_tracking_now` requires `active == VENDOR_TRACKING`, a configured vendor session, and the 151-value observation width (`src/hardware_runtime.cc:1497-1500`). `RequestVendorTrackingPolicy` permits entry only after `JOINT_DEFAULT` and refuses an RL-active switch (`src/hardware_runtime.cc:3451-3466`). Keyboard `a` then `5` selects it in legacy mode (`src/hardware_runtime.cc:4675-4680`). The vendor block is simulation-only and defines the 29-joint contract (`include/.../hardware_config.h:54-56`; `config/hardware/x2_sim_harness.yaml:57-69`).

### `JOINT_DEFAULT` hold

- Target: `ControlLoop` reads measured positions from `sensor_copy_`, calls `JointDefaultStep`, and publishes its maps (`src/hardware_runtime.cc:2713-2737`).
- Storage: `JointCommandPipeline` stores `jd_from_`, `jd_to_`, `jd_elapsed_s_`, and `jd_complete_` (`include/.../joint_command_pipeline.h:98-104`). The target is the configured metadata pose or native-profile pose (`src/joint_command_pipeline.cc:149-161`), followed by the minimum-jerk interpolation (`src/joint_command_pipeline.cc:164-188`).
- Hold condition: after completion, `jd_complete_` returns `jd_to_` with the same gains on every call (`src/joint_command_pipeline.cc:133-144`). Runtime changes `JOINT_DEFAULT_TRANSITION` to `JOINT_DEFAULT_HOLD` after completion (`src/hardware_runtime.cc:2738-2742`).
- Entry condition: keyboard `2` calls `RequestJointDefault` (`src/hardware_runtime.cc:4707-4710`). Configuration selects the duration, gain source, and pose source (`config/hardware/x2_standing.yaml:115-130`).

## B. The publication boundary

1. **Source to target:** inference writes `latest_inference_`; `ControlLoop` copies it, validates policy and generation, and calls `pipeline_.Step` (`src/hardware_runtime.cc:2658-2664`, `src/hardware_runtime.cc:2750-2764`).
2. **Full model composition:** `PublishGroupCommands` iterates every configured dispatch group and every `group_names_[g]` entry (`src/hardware_runtime.cc:2500-2511`). An omitted known joint uses `last_published_*` (`src/hardware_runtime.cc:2512-2521`). A joint with no prior value is skipped (`src/hardware_runtime.cc:2512`, `"never commanded yet"`).
3. **Joint-name order:** `metadata_joints_` starts from `metadata_.joint_names`; dispatch order is explicitly `arm`, `head`, `leg`, `waist` (`src/hardware_runtime.cc:1239-1243`). Each group preserves metadata order while building `group_names_` (`src/hardware_runtime.cc:1255-1262`). Publishers use the same group order (`src/hardware_runtime.cc:1353-1358`).
4. **Publish call:** the message is stamped, populated, and sent at `it->second->publish(msg)` (`src/hardware_runtime.cc:2509-2525`).

| Field | Current value source |
|---|---|
| Position | Policy modes: policy metadata plus raw action (`src/policy_adapter.cc:291`). `JOINT_DEFAULT`: measured `jd_from_` to configured/static `jd_to_` (`src/joint_command_pipeline.cc:149-172`). Omitted vendor head joints: last published position (`src/hardware_runtime.cc:2512-2515`). |
| Velocity | Static zero. The publisher assigns `cmd.velocity = 0.0` (`src/hardware_runtime.cc:2515-2517`). |
| Effort | Static zero. The publisher assigns `cmd.effort = 0.0` (`src/hardware_runtime.cc:2516-2518`). |
| Stiffness | Policy metadata times gain multiplier, with engagement blending from last published gains (`src/policy_adapter.cc:292`; `src/joint_command_pipeline.cc:95-103`). `JOINT_DEFAULT` uses native profile gains when configured, otherwise metadata gains (`src/joint_command_pipeline.cc:126-140`). |
| Damping | Policy metadata times gain multiplier, with the same blend (`src/policy_adapter.cc:293`; `src/joint_command_pipeline.cc:95-103`). `JOINT_DEFAULT` uses native profile gains when configured, otherwise metadata gains (`src/joint_command_pipeline.cc:139-140`). |

The live publisher does not carry measured velocity or effort through. It emits zero for both fields (`src/hardware_runtime.cc:2515-2518`).

## C. Where a runner boundary can go

The seam requires non-blocking lifecycle calls and defines `Produce`, command-path `Acknowledge`, ownership transitions, and exact `Retire` (`include/.../policy_runner.h:193-225`).

| Source | Smallest value-preserving boundary | No natural counterpart | Seam fit risk |
|---|---|---|---|
| Standing | Wrap the standing inference result plus the existing `pipeline_.Step` map output. Leave `PublishGroupCommands` outside the runner (`src/hardware_runtime.cc:1886-1927`; `src/hardware_runtime.cc:2696-2701`). | `Warm`, `IsReady`, `Acknowledge`, and `Retire` have no current per-policy operation. `IsFaulted` is global today through `safety_`, not runner-local (`include/.../hardware_runtime.h:638-647`). | The model session, adapter, pipeline, previous action, and inference thread are shared runtime members (`include/.../hardware_runtime.h:608-645`). A wrapper must preserve that ownership or move it without changing action timing. |
| PPO/tracking | Wrap the tracking result, one-time `UpdateReference`, and existing `pipeline_.Step` output (`src/hardware_runtime.cc:2419-2431`; `src/hardware_runtime.cc:2902-2910`). | `Warm`, `IsReady`, `Acknowledge`, and `Retire` have no current equivalents. `EndOwnership` can map to reference invalidation; `BeginOwnership` can map to `BeginTracking`. | Reference state advances when an inference sequence is consumed, before publication (`src/hardware_runtime.cc:2420-2427`). Moving that side effect to `Acknowledge` can change the next observation. The current probe and `BeginTracking` path also run synchronously during engagement (`src/hardware_runtime.cc:3273-3315`), while seam calls must not block (`include/.../policy_runner.h:193-195`). |
| Vendor lane | Wrap vendor reference update, action conversion, and `pipeline_.Step`; keep the manager's 29-to-full-model fallback (`src/hardware_runtime.cc:2385-2395`; `src/hardware_runtime.cc:2500-2521`). | `Warm`, `IsReady`, `Acknowledge`, and `Retire` have no current equivalents. `EndOwnership` has no normal mid-run transition because the code requires a restart from a stable hold (`src/hardware_runtime.cc:3460-3463`). | The lane is simulation-only and commands 29 joints (`include/.../hardware_config.h:54-56`; `config/hardware/x2_sim_harness.yaml:57-69`). Its reference clock is side-effectful, and its probe is synchronous (`src/hardware_runtime.cc:3468-3498`). |
| `JOINT_DEFAULT` | Wrap the maps returned directly by `JointDefaultStep`, immediately before `PublishGroupCommands` (`src/hardware_runtime.cc:2728-2737`). | `Warm`, `IsReady`, `IsFaulted`, `observation_size`, `Acknowledge`, and `Retire` have no policy-native equivalent. `BeginOwnership` and `EndOwnership` can map to pipeline start/reset. | This source is a trajectory, not a policy. It depends on measured positions and `dt_s` (`src/joint_command_pipeline.cc:149-172`). The runtime publishes at 500 Hz and infers at 50 Hz (`include/.../hardware_config.h:68-71`); `PolicyManager` is designed for 50 Hz (`include/.../policy_manager.h:26-36`). Direct 50 Hz wrapping changes the trajectory unless the runner retains a 500 Hz service path. |

## D. The millisecond safety binding

`SafetySupervisor` documents and compares all action times in milliseconds (`include/.../safety_supervisor.h:48-62`; `src/safety_supervisor.cc:80-94`).

- `src/hardware_runtime.cc:2546`: `const long long now_ms = now_us / 1000LL` — milliseconds.
- `src/hardware_runtime.cc:2794`: `safety_.MarkAction(now_ms / 1000LL)` — seconds; wrong.
- `src/hardware_runtime.cc:2797`: `safety_.CheckAction(now_ms / 1000LL, true)` — seconds; wrong.
- `src/hardware_runtime.cc:2816`: `safety_.CheckAction(now_ms / 1000LL, true)` — seconds; wrong.
- `src/hardware_runtime.cc:2831`: `safety_.MarkAction(now_ms / 1000LL)` — seconds; wrong.
- `src/hardware_runtime.cc:3175, 3324, 3440, 3506, 3777, 3984, 4181, 4547`: `safety_.MarkAction(NowUs() / 1000LL)` — milliseconds; numerically correct, but these are engagement, switch, or handover calls, not fresh publishes.

The manager callback belongs at `PolicyManager::NotifyAccepted`: `mark_action` is a no-argument callback (`include/.../policy_manager.h:28-36`), and `NotifyAccepted` calls it once for accepted candidates (`src/policy_manager.cc:645-655`). `ReadPublishable` has no clock and only reads the immutable snapshot (`include/.../policy_manager.h:117-119`). Therefore, the callback must not be called from the 500 Hz republish path.

Current direct calls conflict with fresh-only semantics. For example, line 2831 occurs before `pipeline_.Step` and `PublishGroupCommands` (`src/hardware_runtime.cc:2831`; `src/hardware_runtime.cc:2902-2910`). The four known seconds-for-milliseconds sites remain a G5 deliverable, but G1 must isolate or remove direct calls for wrapped sources.

`SteadyUs()` returns a `steady_clock` count in microseconds (`src/hardware_runtime.cc:78-82`). `NowUs()` returns `SteadyUs()` (`src/hardware_runtime.cc:153`). The current API accepts untyped `long long` (`include/.../safety_supervisor.h:52-62`), so the mistake is compile-valid.

Recommended binding: use a distinct `MonotonicTimeMs` type, or `std::chrono::milliseconds`, for `MarkAction` and `CheckAction`. Convert once from a distinct microsecond type at the binding. A raw `long long` or a `/1000` operation on an already-millisecond value must not satisfy the API.

## E. The trace question

### E1. Existing offline mechanisms

- **Policy manager snapshot:** `PolicyManager` can be driven by logical ticks and `ReadPublishable` returns a complete command without a clock (`src/policy_manager.cc:1045-1055`; `src/policy_manager.cc:1269-1274`). Existing tests read a deterministic fake command (`tests/policy_manager_tests.cc:602-629`). This covers seam arbitration and full-model fallback, not the concrete standing/PPO runtime.
- **Pure command path:** `BuildAdapterTarget`, `JointCommandPipeline`, tracking/vendor adapters, native profiles, and `SafetySupervisor` can be scripted with fixed inputs. Their tests are compiled without `hardware_runtime.cc` (`CMakeLists.txt:84-102`), and `hardware_logic_tests.cc` has one standalone `main` (`tests/hardware_logic_tests.cc:143-145`).
- **Inference trace:** `InferenceTraceRecord` is explicitly an inference record. Its contract says success means valid ORT output, not command acceptance (`include/.../inference_trace.h:13-15`). Runtime tracing captures observations, raw actions, and inference timestamps (`src/hardware_runtime.cc:1517-1532`). It does not capture the final published command.
- **Evidence log:** `EvidenceSample` has published position, stiffness, and damping, but no published velocity or effort fields (`include/.../evidence_log.h:31-40`). Runtime records at most one sample per 20 ms (`src/hardware_runtime.cc:3010-3013`). It is not a per-publish trace.
- **`x2_record_run`:** This records all five command fields from live DDS messages (`src/record_controller_run.cc:236-254`). It creates subscriptions to command topics (`src/record_controller_run.cc:149-164`) and therefore requires a live controller and DDS transport. It cannot produce an offline trace.

The correct attach point is immediately before `msg.header.stamp` and `publish(msg)` (`src/hardware_runtime.cc:2509-2525`). For offline use, extract the ROS-free command composition and trace its canonical `PublishedCommand`; do not trace the stamped ROS message.

### E2. Live byte identity

Two separate live runs cannot provide a reliable byte-identical criterion. The publisher stamps each message with `this->now()` (`src/hardware_runtime.cc:2509`). The 500 Hz control loop and 50 Hz inference loop use real `steady_clock` scheduling (`src/hardware_runtime.cc:1429-1435`; `src/hardware_runtime.cc:2539-2547`). The recorder also samples wall and monotonic time around DDS callbacks (`src/record_controller_run.cc:61-74`, `src/record_controller_run.cc:254-254`).

Simulator bitwise determinism is **not determinable by reading**. The simulator configuration claims the same binary and procedure, but does not declare bitwise determinism (`config/hardware/x2_sim_harness.yaml:1-11`). DDS delivery and callback ordering are also **not determinable by reading**; the recorder polls with `spin_some` and sleeps (`src/record_controller_run.cc:361-366`).

### E3. Deterministic and non-deterministic portions

- Deterministic with fixed observations, raw actions, metadata, profiles, gains, and `dt_s`: `BuildAdapterTarget` (`src/policy_adapter.cc:283-293`), smoothstep policy blending (`src/joint_command_pipeline.cc:95-112`), minimum-jerk `JOINT_DEFAULT` (`src/joint_command_pipeline.cc:164-188`), adapter observation assembly (`src/velocity_adapter.cc:46-103`), reference adapter updates (`src/tracking_adapter.cc:230-267`), and safety arithmetic with injected millisecond times (`src/safety_supervisor.cc:80-94`).
- Not deterministic from live execution alone: sensor arrival and snapshot selection, ORT scheduling, inference-to-control handoff, `this->now()` message stamps, DDS delivery, and simulator physics. The source provides no replay fixture for the complete runtime; the hardware logic target omits `hardware_runtime.cc` (`CMakeLists.txt:84-98`).

### E4. Recommendation

The declared live criterion is not sufficient. Replace it with a deterministic offline canonical-command comparison.

1. Add a ROS-free trace sink at the manager/output boundary. Record tick, generation, runner, group order, joint names, position, velocity, effort, stiffness, and damping.
2. Drive the old and new paths with the same scripted sensor observations, fixed raw standing/PPO actions, fixed `dt_s`, initial gains, and initial previous action.
3. Compare canonical records byte-for-byte after excluding ROS header time and wall-clock fields. Use a separate inference fixture if policy graph parity is also required.
4. Keep one live recorder smoke test for DDS and simulator integration. Do not use it for byte identity.

Cost is moderate: a canonical serializer, a scripted runner/output harness, and baseline fixtures from the pre-refactor path. The result proves command-path equivalence and ownership composition. It does not prove live scheduling, DDS timing, simulator bitwise determinism, or physical behavior.
