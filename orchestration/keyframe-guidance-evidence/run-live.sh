#!/usr/bin/env bash
set -euo pipefail
BASE=/tmp/x2-keyframe-guidance-20261011T1648+0800
[ ! -e "$BASE/live/container-id" ] || { echo 'One nominal live trial already attempted; refuse retry'; exit 2; }
sha256sum "$BASE/live-trial.sh" "$BASE/live-guards.sh" "$BASE/live-config.yaml" "$BASE/snapshot/x2_docker/shim/bandhook.c" \
 "$BASE/output/build/x2_rl_deploy_controller/x2_rl_deploy_controller" "$BASE/output/build/x2_rl_deploy_controller/x2_diffusion_planner_worker" \
 "$BASE/guided-vgk8-dropout50/descriptor.json" > "$BASE/live/prelaunch-sha256.txt"
CID=$(docker create --name x2-guidance-live-20261011 --label x2.validation=keyframe-live \
 --network none --ipc private --cpus 4 --memory 4g --memory-swap 4g --pids-limit 512 --user dev --device nvidia.com/gpu=all \
 --mount type=bind,src="$BASE/snapshot",dst=/work,readonly \
 --mount type=bind,src=/tmp/x2-evidence-validation-cWnzKj/deps,dst=/deps,readonly \
 --mount type=bind,src="$BASE/output",dst=/x2out,readonly \
 --mount type=bind,src="$BASE/private-policy-store",dst=/policies,readonly \
 --mount type=bind,src="$BASE/guided-vgk8-dropout50",dst=/bundle,readonly \
 --mount type=bind,src=/home/agiuser/gpu-runtime/ort-gpu,dst=/ortgpu,readonly \
 --mount type=bind,src=/home/agiuser/projects/mjlab/.venv/lib/python3.13/site-packages/nvidia,dst=/nvidia,readonly \
 --mount type=bind,src="$BASE/private-cuda-cache",dst=/cache \
 --mount type=bind,src="$BASE",dst=/out \
 --mount type=bind,src="$BASE/live-trial.sh",dst=/live-trial.sh,readonly \
 --mount type=bind,src="$BASE/snapshot_check.py",dst=/snapshot_check.py,readonly \
 --entrypoint /bin/bash sha256:66119957e9bc7c33598921b3292181a5aa35c7b8c52dd30b49ffa3358237b8a1 /live-trial.sh)
printf '%s\n' "$CID" > "$BASE/live/container-id"
cleanup(){
 docker inspect "$CID" > "$BASE/live/container-inspect.json" 2>/dev/null || true
 docker rm -f "$CID" > "$BASE/live/container-removal.txt" 2>&1 || true
 if docker inspect "$CID" >/dev/null 2>&1; then echo CLEANUP_FAILED >> "$BASE/live/container-removal.txt"; else echo CONTAINER_ABSENT >> "$BASE/live/container-removal.txt"; fi
}
trap cleanup EXIT
trap 'exit 143' TERM INT
set +e
timeout --signal=TERM --kill-after=15s 180s docker start -a "$CID" 2>&1 | tee "$BASE/live-run.log"
ATTACH_RC=${PIPESTATUS[0]}
set -e
EXIT_RC=$(docker inspect --format '{{.State.ExitCode}}' "$CID")
printf 'DOCKER_ATTACH_RC=%s CONTAINER_EXIT_RC=%s\n' "$ATTACH_RC" "$EXIT_RC" | tee "$BASE/live/result.txt"
[ "$ATTACH_RC" -eq 0 ] && [ "$EXIT_RC" -eq 0 ]
