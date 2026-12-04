#!/usr/bin/env bash
# Build in the container, then atomically replace the .so (never truncate a live mapping).
set -euo pipefail
CONTAINER="${X2_CONTAINER:-x2-humble}"

docker exec -i "$CONTAINER" bash -s <<'BASH'
set -euo pipefail
SRC=/work/x2_docker/shim/bandhook.c
OUT=/work/x2_docker/shim/libbandhook.so
TMP="$(mktemp "${OUT}.XXXXXX")"
trap 'rm -f -- "$TMP"' EXIT
gcc -O2 -fPIC -shared -pthread -Wall -Wextra -Werror \
    -I/work/x2_docker/shim/include "$SRC" -o "$TMP" -ldl
echo '--- exported wrappers:'
nm -D "$TMP" | grep -E ' T (mj_step|mj_forward|mj_resetData|mj_resetDataKeyframe|mj_copyModel|mj_deleteModel|mj_deleteData)$'
echo '--- NEEDED (no libmujoco dependency):'
readelf -d "$TMP" | grep NEEDED
if readelf -d "$TMP" | grep NEEDED | grep -q libmujoco; then
  echo 'error: shim must not link libmujoco directly' >&2
  exit 1
fi
chmod 755 "$TMP"
mv -f -- "$TMP" "$OUT"
echo 'built OK (atomic replacement)'
BASH
