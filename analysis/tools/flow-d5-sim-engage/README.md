# Flow-lane simulator engagement drivers

Used for `orchestration/2026-10-16/FLOW-D5-SIM-ENGAGEMENT-20261016.md`. Evidence from that run:
`/home/agiuser/projects/flow-d5-sim-20261016/`.

## Prerequisites

- A container that can run the vendor simulator: it needs Xvfb and `$HOME/ws/install/setup.bash`.
  The image `x2-humble-gpu:20261010` has both. Create it without a GPU, because the vendor sim runs
  headless under Xvfb and needs no GPU:
  `X2_IMAGE=x2-humble-gpu:20261010 X2_CONTAINER=x2-flow-d5-sim ./x2-dev.sh --no-gpu run 'echo ok'`
  A container created with plain `docker create` lacks the host `/tmp/.X11-unix` mount and Xvfb
  fails with `XTransSocketUNIXCreateListener: failed to bind listener`.
- The controller package installed **inside that container**, because `start_controller.sh` runs
  `ros2 run x2_rl_deploy_controller`:
  `colcon build --build-base <wt>/build --install-base <wt>/install --packages-select x2_rl_deploy_controller --cmake-args -DBUILD_TESTING=OFF`
  Then write the overlay that `start_controller.sh` sources:
  `~/.setup_overlay`: `. "$HOME/ws/install/setup.bash"` then `. <wt>/install/local_setup.bash`.
- The bundles installed in the store beside the config: `./install_d5_bundle.sh <bundle> --name <name>`.
- `shim/libbandhook.so` built: `X2_CONTAINER=<container> ./shim/build.sh`.

## Run

```bash
# on the host, from the worktree
cp analysis/tools/flow-d5-sim-engage/engage-one-arm.sh /tmp/            # container-side helper
docker cp /tmp/engage-one-arm.sh <container>:/tmp/flow-d5-engage.sh
bash analysis/tools/flow-d5-sim-engage/run-arms.sh flow36-baseline flow36-dropout20 vgk36-baseline
```

`run-arms.sh` restarts the simulator before **each** arm. That matters: an engagement releases the
harness and leaves the robot fallen, so an arm started in the same session measures a fallen robot.
`engage-one-arm.sh` runs inside the container and holds the key FIFO open with `exec 9<>`; without
that the controller latches `terminal_lost (stdin EOF)`.

## Known limit

With the denoiser provider `cpu` (config `x2_sim_diffusion.yaml`) the diffusion arm accepts **no**
plan: 0 actions and an `action_stale` latch at ~102 ms. The 6-step flow arm does plan. Restore the
GPU and use `x2_sim_diffusion_gpu.yaml` for a comparison that measures the two families under the
same conditions.
