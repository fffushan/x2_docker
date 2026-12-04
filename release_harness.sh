#!/usr/bin/env bash
# Release the harness band, and the tennis ball weld, for the current simulator process.
# Run on the host.
#
# The bandhook shim latches two INDEPENDENT commands: `release` zeroes the harness tendons and
# `ball_release` clears the tennis ball's world weld.  The controller can write only the first
# (`sim.ball_release.mode: key` holds the ball for a console key), so this tool writes both: a
# scripted trial that wants the pre-split behaviour - "the band and the ball go together" -
# keeps working without knowing about the split.  Use `printf 'ball_release\n' > ...` directly
# to drop the ball while the band stays held.
set -euo pipefail

CONTAINER="${X2_CONTAINER:-x2-humble}"
docker exec "$CONTAINER" bash -lc \
  'tmp=/tmp/x2_hook_ctrl.tmp.$$; printf "release\nball_release\n" > "$tmp" && mv "$tmp" /tmp/x2_hook_ctrl'
