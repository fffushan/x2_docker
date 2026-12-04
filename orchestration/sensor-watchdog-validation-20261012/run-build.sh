#!/usr/bin/env bash
set -euo pipefail
BASE=/tmp/x2-sensor-watchdog-gate-0Kkhxt
NAME=x2-sensor-watchdog-gate-0kkhxt
CID=$(docker create --name "$NAME" --label x2.validation=sensor-watchdog-0kkhxt \
  --network none --ipc private --cpus 6 --memory 10g --memory-swap 10g --pids-limit 512 \
  --user "$(id -u):$(id -g)" --workdir /out \
  --mount type=bind,src="$BASE/source",dst=/src,readonly \
  --mount type=bind,src="$BASE/deps",dst=/deps,readonly \
  --mount type=bind,src="$BASE/output",dst=/out \
  --mount type=bind,src="$BASE/build-in-container.sh",dst=/build-in-container.sh,readonly \
  --entrypoint /bin/bash sha256:66119957e9bc7c33598921b3292181a5aa35c7b8c52dd30b49ffa3358237b8a1 \
  /build-in-container.sh)
printf '%s\n' "$CID" > "$BASE/container-id"
cleanup() {
  docker inspect "$CID" > "$BASE/container-inspect.json" 2>/dev/null || true
  docker rm -f "$CID" > "$BASE/container-removal.txt" 2>&1 || true
}
trap cleanup EXIT
trap 'exit 143' TERM INT
set +e
timeout --signal=TERM --kill-after=15s 1140s docker start -a "$CID" 2>&1 | tee "$BASE/build-tests.log"
ATTACH_RC=${PIPESTATUS[0]}
set -e
EXIT_RC=$(docker inspect --format '{{.State.ExitCode}}' "$CID")
printf 'DOCKER_ATTACH_RC=%s CONTAINER_EXIT_RC=%s\n' "$ATTACH_RC" "$EXIT_RC" | tee "$BASE/result.txt"
[ "$ATTACH_RC" -eq 0 ] && [ "$EXIT_RC" -eq 0 ]
