# G3a brief: the ORT engine factory with a config-selected provider, and startup preload

You are the writer for gate G3a. Parent is the orchestrating agent. Work in the worktree you are
given. Do not merge anything. Do not commit. Only implement; the parent verifies and commits.

## Read first

1. `/home/agiuser/projects/x2_docker/docs/plan/PLAN-runner-ownership-refactor.md` from the **absolute
   primary path** (it is not in this branch). Read section 4 gate G3, section 6 decisions **24, 25,
   26, 27, 28, 29**, and section 9's entry withdrawing the plan-latency tool.
2. `include/x2_rl_deploy_controller/policy_engine.h` — G1b's injected engine boundary. Your factory is
   a provider concern, so it must **not** leak into the runner files.
3. The measured evidence for the Orin backend: `logs/diagnostics/orin-backend-20261009/` in the
   primary repo (git-ignored), especially the provider-probe sources preserved there.

## Why this gate exists

No ONNX Runtime session in this tree appends an execution provider today. Every session is CPU by
default. The D5 denoiser cannot run on the Orin CPU: a 20-step plan costs about 1302 ms there while
the plan covers 820 ms of motion. The GPU is a requirement, not an optimisation.

## Scope

1. **One shared session-options factory.** A single place that builds `Ort::SessionOptions` and, when
   configured to, appends the execution provider. Reuse it rather than duplicating ORT setup. Today
   the setup is duplicated at least at `src/policy_loader.cc:203`, `:339`, `:387` and
   `src/diffusion_numerics.cc:214` (`NumericSessionOptions`). Do not change behaviour for the CPU
   path: intra-op threads, inter-op threads and the graph optimisation level must stay exactly as
   they are per site.
2. **Apply it to the D5 denoiser session only.** That session is created in the spawned planner
   worker after `exec`: `src/diffusion_planner_worker.cc` ("the persistent child process that owns
   the denoiser session"), entered from `src/diffusion_planner_main.cc`. Decision 29 puts only the
   denoiser on the GPU: the VAE encoder and decoder and every other policy session stay on the CPU.
   Locate the exact creation site yourself and cite it.
3. **The provider comes from controller configuration, not the bundle** (decision 27). Add the
   configuration field, validate it, and refuse an unknown or malformed value explicitly. The bundle
   descriptor must **not** change: `src/diffusion_bundle.cc:846` still requires
   `backend.name == "cpu_ort"`, and the installed release stays valid.
4. **TensorRT options, exactly as measured.** The **typed** call is required:
   `AppendExecutionProvider_TensorRT_V2` (or `_TensorRT`). The string form is rejected as an unknown
   provider name even when the provider is compiled in. Set TF32 explicitly on, fp16 off, and set
   `trt_max_partition_iterations=1000` and `trt_min_subgraph_size=1` explicitly, because leaving them
   at 0 makes the provider warn and substitute those values. TF32 cannot be disabled through ONNX
   Runtime options in 1.23.0 or 1.24.0: the provider exposes no `tf32` option name and
   `trt_tf32_enable` is rejected. Do not try.
5. **No engine cache** (decision 28). The engine is built at every startup. Do not add
   `trt_engine_cache_path` or any persisted cache.
6. **Fail closed.** If the configured provider cannot be appended, session creation must **fail
   explicitly**. No silent CPU fallback, and no "warn and continue". This is the property the parent
   will test hardest.
7. **Preload every model the active configuration references at startup** (decision 24). Standing,
   PPO, vendor and the VAE sessions are already preloaded. For the D5 lane, the decoder session and
   the forked planner worker must move to startup, so no model is loaded mid-run. Consequences that
   are accepted and must be recorded in your handoff: the worker holds its memory while idle, exact
   cleanup becomes end-of-process, and re-warm after a fault must still be possible.

## Constraints

- G1b's ruling stands: **`Produce` never blocks** and `Warm()` never blocks on the manager thread.
  Do not add a blocking path. The engine factory must keep `Prepare()` on the runner's own service
  thread.
- Do not touch the four G5 watchdog unit sites: `grep -c 'now_ms / 1000LL'` must still be 4.
- Do not change the seam, the `PolicyManager` protocol, `IsReady()` semantics, the 100 ms watchdog,
  `safety_supervisor`, the command composition, or the frozen canonical-trace columns.
- Do not change the D5 numerical contract: 167-wide tokens, 99-D conditioning, 31-D action, a 41-row
  window, 20 DDIM updates, 50 Hz, statistics-only normalisation, no projection matrix.
- No new dependencies. Do not add a TensorRT linking requirement to targets that do not need it, and
  do not make the CPU-only build depend on a GPU library.
- Do not run anything on PC2. It is offline. Do not attempt a live engagement, simulator run, DDS run
  or controller launch.

## Tests: the bar

Every new behaviour lands with a test that **fails when the fix is reverted** (decision 19). Name the
revert and the failure it produced. Required at minimum:

- the configured provider is what the session actually uses, established **independently of the
  option string** — the parent will not accept "we asked for it" as evidence that it was used;
- an unavailable or unknown provider fails explicitly rather than falling back to CPU. This is
  testable on a CPU-only ONNX Runtime build: demand a provider that cannot be appended and require a
  hard failure;
- the CPU path is byte-identical to today for every session that is not the denoiser;
- preload: no model is loaded after startup, proved by an observable (a counter, a log line, or a
  test hook), not by reading the code.

Record precisely what you could **not** verify: the actual TensorRT execution on the Orin cannot be
tested tonight, because PC2 is offline and that path needs the GPU.

## If you need a decision

Stop that direction, state it explicitly, and continue in scope. Do not guess. In particular, do not
widen the provider configuration to sessions decision 29 keeps on the CPU, and do not invent a cache
strategy.

## Handoff format

Separately: what you implemented and where; the exact commands you ran with results; evidence paths;
what you did not verify; every revert you tried with its failure count; any question you paused on.
Cite file and line for every claim about existing behaviour.
