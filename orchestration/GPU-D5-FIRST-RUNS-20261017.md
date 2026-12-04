# GPU inference for the D5 lane — what was missing, and the first GPU runs

Date: 2026-10-17 (+08). Worktree `flow-runner-20261017`, branch
`fxy/flow/dedicated-runner-20261017`. Container `x2-flow-gpu-sim`
(image `x2-humble-gpu:20261010`, created with `./x2-dev.sh --gpu`, i.e. `--gpus all`).

Status: **nothing had to be built.** The CUDA ONNX Runtime layer already existed on this machine.
The controller code path was already complete. Two things were missing and both are now in place: an
environment file, and a container that can see the GPU.

## What was actually missing

My earlier statement that "the image has no CUDA ONNX Runtime, so one must be assembled" was correct
about the **image** and wrong about the **machine**:

| Piece | State |
|---|---|
| CUDA ONNX Runtime 1.23.2 | **already present** at `/home/agiuser/gpu-runtime/ort-gpu` (built 2026-10-10): `libonnxruntime.so.1.23.2`, `libonnxruntime_providers_cuda.so`, `libonnxruntime_providers_tensorrt.so` |
| CUDA 12 runtime and cuDNN 9 | **already present** in the mjlab venv: torch 2.9.0+cu128 ships `nvidia/{cublas,cudnn,cuda_runtime,cufft,curand,...}/lib` |
| CUDA JIT cache | **already present** at `/home/agiuser/gpu-runtime/cuda-cache` |
| `gpu_env.sh` | **missing** → written, see below |
| A container with GPU access | **missing** → the sim container had been created `--no-gpu` |
| Config | unchanged: `x2_sim_diffusion_gpu.yaml` already selects `execution_provider: cuda` |

The image itself has CPU-only ONNX Runtime 1.23.2 at `/usr/local/lib` and no CUDA anywhere, which is
why a bare container cannot do this. `start_controller.sh` already supports the fix: it sources
`$X2_GPU_ENV` when that file exists, precisely so a GPU runtime can be put ahead of the CPU one.

## The layer

`/home/agiuser/projects/gpu-runtime/gpu_env.sh`, seen inside the container as
`/work/gpu-runtime/gpu_env.sh` (`x2-dev.sh` mounts `/home/agiuser/projects` at `/work`):

```sh
_gpu_ort=/work/gpu-runtime/ort-gpu
_gpu_nv=/work/mjlab/.venv/lib/python3.13/site-packages/nvidia
export CUDA_CACHE_PATH=/work/gpu-runtime/cuda-cache
_lp="$_gpu_ort"
_n=0
for _d in "$_gpu_nv"/*/lib; do [ -d "$_d" ] && { _lp="$_lp:$_d"; _n=$((_n+1)); }; done
if [ "$_n" -eq 0 ]; then echo "gpu_env: no CUDA libraries under $_gpu_nv" >&2; return 1; fi
export LD_LIBRARY_PATH="$_lp${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
```

Run with `X2_GPU_ENV=/work/gpu-runtime/gpu_env.sh`, or place the file at `$HOME/ws/gpu_env.sh` in
the container to get it by default. `ldd` on the CUDA provider then reports no missing dependency.

The ORT build is 1.23.2, the same version as the image's CPU build and the robot's 1.23.0 runtime, so
the existing controller binary loads it by SONAME with no rebuild.

## Verified

Standalone, before any policy ran: a `CUDAExecutionProvider` session on the real flow denoiser
(`flow36-baseline/denoiser.onnx`) was created in **194 ms**.

During a real engagement the planner worker appears on the device:

```
687802, .../x2_diffusion_planner_worker, 358 MiB
```

## The first GPU runs, one engagement each

Same harness, same CPU-side simulator, `x2_suspended`, fresh session per arm, 40 s window,
`a`+`7` unguided, `X2_GPU_ENV` set.

| Arm | Owner | Plan ticks | Lane step | Harness released | Min `pelvis_z` | Outcome |
|---|---|---|---|---|---|---|
| `vgk36-baseline` (DDIM, 20 updates) | `diffusion` | 8 `action` / 2 waiting | 3.9 ms | yes | **0.634** | **held the full 40 s** |
| `flow36-baseline` (Euler, 6 steps) | `flow` | 8 `action` / 2 waiting | 3.8 ms | yes | **0.063** | fell, `tilt_exceeded` 86.1 deg |

This is the first time any D5 arm has stayed up on this machine. It also changes the standing
explanation: with the planner keeping up (8 of the first 10 logged ticks produced a plan, and no
lane cycle exceeded 4 ms), the flow arm's fall is **not** a starvation artefact. The plan arrived
and the robot still fell.

## Limits

- **One engagement per arm, no repetition, no statistics.** This is a signal, not a result.
- The plan cadence is only visible for the first ten owned steps, because `[d5step]` prints those
  and then only a cycle of 30 ms or more. A per-plan request-to-accept latency is still not
  recorded, and it is still the number that would settle "late plan or poor plan" if the question
  returns.
- The two arms are different checkpoints, not only different samplers. This does not isolate the
  sampler.
- Flow sampling starts from noise at level 1000, so it has run-to-run variance that DDIM with
  `eta: 0` does not.
- The simulator still runs on the CPU with software GL. Only the denoiser is on the device.
- No TensorRT: this run used the CUDA provider. TensorRT is a separate provider choice.
- The diffusion arm's run ended with `terminal_lost (stdin EOF)` at teardown, which is the
  engagement script closing its own stdin, not a policy latch. It came after the full 40 s window.

## Next

Repeat both arms at least five times each on the GPU before any family claim, and record plan
latency per accepted plan. The harness and the runtime layer now both exist; no code change is
needed for that.
