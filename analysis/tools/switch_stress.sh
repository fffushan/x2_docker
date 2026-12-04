#!/usr/bin/env bash
# switch_stress.sh — hammer mid-RL policy switches (a+3 <-> a+4) against the running
# controller and count latches. Reproduces the 2026-09-22 robot incident lane race
# (tracking->standing switch fed the 164-wide snapshot to the standing ONNX).
#
# Usage (inside the container, controller already running with its stdin on the FIFO):
#   bash switch_stress.sh <rounds> <settle_s>
# Keys per round: 'a' '4' (->tracking), wait, 'a' '3' (->standing), wait.
# NOTE: printf without newline — a newline is itself a keypress and clears arm_pending_.
set -u
ROUNDS="${1:-20}"
SETTLE="${2:-6}"
FIFO=/tmp/x2_keys

fail() { echo "[stress] error: $*" >&2; exit 1; }
[ -p "$FIFO" ] || fail "no key FIFO at $FIFO — start the controller with stdin <- $FIFO"

for i in $(seq 1 "$ROUNDS"); do
  printf "a" > "$FIFO"; sleep 0.05
  printf "4" > "$FIFO"
  sleep "$SETTLE"
  printf "a" > "$FIFO"; sleep 0.05
  printf "3" > "$FIFO"
  sleep "$SETTLE"
  echo "[stress] round $i/$ROUNDS done"
done
echo "[stress] all $ROUNDS rounds complete"
