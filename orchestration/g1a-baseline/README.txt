G1a canonical command stream baseline

Captured by the parent from the G1a working tree, before any runner wrapping.
Source: tests/command_path_tests.cc, scenarios standing, PPO/tracking, vendor 29-joint,
JOINT_DEFAULT transition through hold, all from fixed inputs.

file      orchestration/g1a-baseline/canonical-command-stream.csv
sha256    6766acf674c59ad0ef5009209873b554d3aa5e2f2f34b4ebec725f47cfe43ac9
lines     404 (1 header + 403 joint records)
commands  13 composed commands of 31 joints

Capture command (from the worktree root):
  /tmp/g1a_tests --trace orchestration/g1a-baseline/canonical-command-stream.csv

Reproducibility: three independent parent captures were byte-identical, and the file is
reproduced exactly after every revert experiment was undone.

Rule for G1b: the canonical stream produced by the runner-and-manager path must be
byte-identical to this file. Do not add, remove or reorder columns in G1b, because that
would invalidate this baseline instead of testing against it.
