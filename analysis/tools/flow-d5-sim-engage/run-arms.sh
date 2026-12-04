#!/usr/bin/env bash
# Host side: for each policy, restart the sim fresh, then run one bounded engagement.
set -uo pipefail
WT=/home/agiuser/projects/worktrees/x2_docker/flow-d5-20261016
OUT=/home/agiuser/projects/flow-d5-sim-20261016
C=x2-flow-d5-sim
cd "$WT"
for ARM in "$@"; do
  echo "################ $ARM"
  timeout 120 env X2_CONTAINER=$C ./sim.sh stop >/dev/null 2>&1
  sleep 2
  timeout 300 env X2_CONTAINER=$C X2_DIFFUSION_SNAPSHOT=/tmp/x2_d5_snapshot.bin ./sim.sh start --robot x2_suspended 2>&1 | tail -2
  docker exec --user dev $C bash -lc 'cat /tmp/x2_hook_state'
  timeout 600 docker exec --user dev --workdir /work $C bash /tmp/flow-d5-engage.sh "$ARM" 40 "/work/flow-d5-sim-20261016/$ARM" 2>&1 | tail -4
  echo "--- latch:"; grep -a -o '\[safety\] LATCH: [a-z_]*' "$OUT/$ARM.controller" | tail -2
  echo "--- d5 status counts: action=$(grep -a -c 'status=action' "$OUT/$ARM.controller") waiting=$(grep -a -c 'status=waiting_for_plan' "$OUT/$ARM.controller")"
  echo "--- sim at end:"; docker exec --user dev $C bash -lc 'cat /tmp/x2_hook_state'
done
timeout 120 env X2_CONTAINER=$C ./sim.sh stop >/dev/null 2>&1; echo "sim stopped"
