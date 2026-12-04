#!/usr/bin/env bash
# Thin host entrypoint.  The implementation lives in x2_sim_capture.py so its lifecycle and
# process-identity checks are testable without sourcing ROS on the host.
set -u
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
exec python3 "$HERE/x2_sim_capture.py" "$@"
