"""Export a tennis-juggle checkpoint and check it against the controller's ONNX contract.

The controller reads every width from the ONNX metadata, so an export can be
self-consistent and still unusable: the only proof that an export will load is the
controller's own loader.  This tool does the two steps a controller-side handover needs:

  1. build the task's environment, load the actor from a checkpoint and write the ONNX
     with ``get_base_metadata`` attached (the same path the training runner uses);
  2. re-open the written file and apply the contract below, refusing success otherwise.

The contract is the controller's, not the trainer's, and it is read from the controller's
own generated header for the joint order.  A reorder in the training task therefore fails
here instead of mis-indexing joints on the first tick.

  * input exactly ``obs [1, W]``, output exactly ``actions [1, A]``;
  * ``observation_names`` = the six standing terms, then EITHER nothing (a standing export,
    A = J = 31) OR one ball term last (the tennis export, A = 29), and W is derived from the
    names, never assumed: 3 + 3 + J + J + A + 3, plus 3 for ``ball_pos`` or 12 for
    ``ball_hist_pelvis`` (J = len(joint_names), A = len(action_joint_names));
  * every ``observation_terms_scale`` is 1.0 (the actor normaliser is baked in);
  * ``command_names`` = ``twist``;
  * ``joint_names`` equals the controller's hinge order, and ``action_joint_names`` is that
    same list with the two head joints removed, in order;
  * ``default_joint_pos`` / ``joint_stiffness`` / ``joint_damping`` carry J finite values,
    ``action_scale`` carries A finite values;
  * a zero-observation inference returns A finite numbers.

Usage (mjlab's venv; mjlab must be importable from that interpreter):

  /home/agiuser/projects/mjlab/.venv/bin/python \\
    /home/agiuser/projects/x2_docker/tools/export_tennis_policy_onnx.py \\
      --task Mjlab-Velocity-Flat-AgiBot-X2-No-State-Estimation-Tennis-Ball-Juggle-29DOF-Ball3-Pelvis-Nominal-S7a-DelayedRelease \\
      --checkpoint ~/data/tennis_s7a_20261106/s7/model_18000.pt \\
      --out /tmp/s7a-18000.onnx

Re-check an existing file without building an environment:

  ... export_tennis_policy_onnx.py --check-only --out /path/to/policy.onnx
"""

from __future__ import annotations

import argparse
import hashlib
import json
import re
from pathlib import Path

import numpy as np

# The controller's hinge order, parsed from the generated header so this tool cannot
# disagree with the runtime about which joint is at which index.
JOINT_TABLE_HEADER = (
  Path(__file__).resolve().parent.parent
  / "x2_controller"
  / "x2_rl_deploy_controller"
  / "include"
  / "x2_rl_deploy_controller"
  / "x2_body_table_generated.h"
)

STANDING_TERMS = (
  "base_ang_vel",
  "projected_gravity",
  "joint_pos",
  "joint_vel",
  "actions",
  "command",
)
# kBallHistoryWidth: three pelvis-frame samples, each [x, y, z, age].
BALL_HISTORY_WIDTH = 12
BALL_TERMS = ("ball_pos", "ball_hist_pelvis")
BALL_TERM_WIDTHS = {"ball_pos": 3, "ball_hist_pelvis": BALL_HISTORY_WIDTH}
# The joints a 29-action export leaves to the operator configuration.
UNCOMMANDED_JOINTS = ("head_yaw_joint", "head_pitch_joint")
REQUIRED_METADATA_KEYS = (
  "joint_names",
  "action_joint_names",
  "default_joint_pos",
  "joint_stiffness",
  "joint_damping",
  "action_scale",
  "observation_names",
  "observation_terms_scale",
  "command_names",
)


def controller_joint_names() -> list[str]:
  """The X2 hinge names in controller table order (31 entries)."""
  text = JOINT_TABLE_HEADER.read_text(encoding="utf-8")
  match = re.search(r"kJointNames = \{(.*?)\};", text, re.S)
  if match is None:
    raise SystemExit(f"could not find kJointNames in {JOINT_TABLE_HEADER}")
  return re.findall(r'"([^"]+)"', match.group(1))


def sha256_file(path: Path) -> str:
  digest = hashlib.sha256()
  with path.open("rb") as handle:
    for block in iter(lambda: handle.read(1 << 20), b""):
      digest.update(block)
  return digest.hexdigest()


def split(metadata: dict[str, str], key: str) -> list[str]:
  return [value for value in metadata[key].split(",") if value != ""]


def check_contract(path: Path) -> dict[str, object]:
  """Apply the controller's contract to a written ONNX file.  Raises on any failure."""
  import onnxruntime as ort

  if not path.is_file():
    raise SystemExit(f"ONNX file not found: {path}")
  session = ort.InferenceSession(str(path), providers=["CPUExecutionProvider"])
  inputs = {value.name: list(value.shape) for value in session.get_inputs()}
  outputs = {value.name: list(value.shape) for value in session.get_outputs()}
  metadata = session.get_modelmeta().custom_metadata_map
  problems: list[str] = []

  for key in REQUIRED_METADATA_KEYS:
    if key not in metadata:
      problems.append(f"metadata is missing required key {key!r}")
  if problems:
    raise SystemExit("contract failed:\n  " + "\n  ".join(problems))

  names = split(metadata, "observation_names")
  joint_names = split(metadata, "joint_names")
  action_joint_names = split(metadata, "action_joint_names")
  joint_count, action_count = len(joint_names), len(action_joint_names)

  # Two layouts load in this controller and they are told apart by the term list, never by a flag:
  #
  #   standing    the six standing terms and nothing after them (102 wide on the 31-joint X2);
  #   tennis      those six then ONE ball term, last, with nothing after it (105 or 112 wide).
  #
  # A tennis export names 29 action joints, because the head is left to the operator
  # configuration; a standing export commands all 31.  The width is always derived from the
  # names, exactly as the controller derives it.
  ball_export = tuple(names[:6]) == STANDING_TERMS and len(names) == len(STANDING_TERMS) + 1
  standing_export = tuple(names) == STANDING_TERMS
  if not ball_export and not standing_export:
    problems.append(
      f"observation_names must be the six standing terms, optionally followed by one ball "
      f"term, got {names}"
    )
  ball_term = names[-1] if ball_export else ""
  if ball_export and ball_term not in BALL_TERMS:
    problems.append(f"last observation term must be one of {BALL_TERMS}, got {ball_term!r}")

  expected_obs = (
    3
    + 3
    + joint_count
    + joint_count
    + action_count
    + 3
    + (BALL_TERM_WIDTHS.get(ball_term, -1) if ball_export else 0)
  )
  expected_actions = action_count
  if inputs != {"obs": [1, expected_obs]}:
    problems.append(f"input must be obs [1, {expected_obs}], got {inputs}")
  if outputs != {"actions": [1, expected_actions]}:
    problems.append(f"output must be actions [1, {expected_actions}], got {outputs}")

  scales = [float(value) for value in split(metadata, "observation_terms_scale")]
  if len(scales) != len(names):
    problems.append(f"observation_terms_scale needs {len(names)} values, got {len(scales)}")
  elif any(abs(scale - 1.0) > 1e-9 for scale in scales):
    problems.append(f"every observation_terms_scale must be 1.0, got {scales}")
  if split(metadata, "command_names") != ["twist"]:
    problems.append(f"command_names must be ['twist'], got {metadata['command_names']!r}")

  reference = controller_joint_names()
  if joint_names != reference:
    problems.append(
      f"joint_names are not the controller hinge order: {joint_names} != {reference}"
    )
  expected_action_names = (
    [name for name in reference if name not in UNCOMMANDED_JOINTS] if ball_export else reference
  )
  if action_joint_names != expected_action_names:
    problems.append(
      "action_joint_names must be "
      + (
        f"the joint list without {list(UNCOMMANDED_JOINTS)}, in order"
        if ball_export
        else "the whole joint list, in order"
      )
      + f"; got {action_joint_names}"
    )

  for key, width in (
    ("default_joint_pos", joint_count),
    ("joint_stiffness", joint_count),
    ("joint_damping", joint_count),
    ("action_scale", action_count),
  ):
    values = [float(value) for value in split(metadata, key)]
    if len(values) != width:
      problems.append(f"{key} needs {width} values, got {len(values)}")
    elif not all(np.isfinite(values)):
      problems.append(f"{key} carries a non-finite value")

  actions = session.run(
    ["actions"], {"obs": np.zeros((1, expected_obs), dtype=np.float32)}
  )[0]
  if actions.shape != (1, expected_actions):
    problems.append(f"zero-observation run returned shape {actions.shape}")
  elif not np.isfinite(actions).all():
    problems.append("zero-observation run returned a non-finite action")

  if problems:
    raise SystemExit("contract failed:\n  " + "\n  ".join(problems))
  return {
    "path": str(path),
    "sha256": sha256_file(path),
    "obs_width": expected_obs,
    "action_width": expected_actions,
    "ball_term": ball_term,
    "joints": joint_count,
    "actions_named": action_count,
    "metadata": metadata,
  }


def export(args: argparse.Namespace) -> None:
  import torch

  from mjlab.envs import ManagerBasedRlEnv
  from mjlab.rl import RslRlVecEnvWrapper
  from mjlab.rl.exporter_utils import attach_metadata_to_onnx, get_base_metadata
  from mjlab.tasks.registry import load_env_cfg, load_rl_cfg, load_runner_cls
  from mjlab.utils.torch import configure_torch_backends

  configure_torch_backends()
  checkpoint = torch.load(args.checkpoint, map_location="cpu", weights_only=False)
  env_cfg = load_env_cfg(args.task, play=True)
  env_cfg.scene.num_envs = 1
  env_cfg.seed = 42
  agent_cfg = load_rl_cfg(args.task)
  runner_cls = load_runner_cls(args.task)
  if runner_cls is None:
    raise SystemExit(f"task {args.task!r} registers no runner class")

  args.out.parent.mkdir(parents=True, exist_ok=True)
  env = ManagerBasedRlEnv(cfg=env_cfg, device=args.device, render_mode=None)
  try:
    wrapped = RslRlVecEnvWrapper(env, clip_actions=agent_cfg.clip_actions)
    runner = runner_cls(
      wrapped, _agent_dict(agent_cfg), log_dir=str(args.out.parent), device=args.device
    )
    runner.load(
      str(args.checkpoint), load_cfg={"actor": True}, strict=True, map_location=args.device
    )
    runner.export_policy_to_onnx(str(args.out.parent), args.out.name)
    metadata = get_base_metadata(env, run_path=str(args.checkpoint.parent))
    attach_metadata_to_onnx(str(args.out), metadata)
  finally:
    env.close()
  print(f"checkpoint: {args.checkpoint} (iter {checkpoint.get('iter')})")


def _agent_dict(agent_cfg: object) -> dict:
  """The runner takes a plain dict; newer configs are dataclasses."""
  from dataclasses import asdict, is_dataclass

  return asdict(agent_cfg) if is_dataclass(agent_cfg) else dict(agent_cfg)  # type: ignore[arg-type]


def build_parser() -> argparse.ArgumentParser:
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument("--out", required=True, type=Path, help="ONNX path to write/check.")
  parser.add_argument("--task", help="Registered mjlab task id (required unless --check-only).")
  parser.add_argument("--checkpoint", type=Path, help="Checkpoint (required unless --check-only).")
  parser.add_argument("--device", default="cpu", help="Env/runner device (default cpu).")
  parser.add_argument(
    "--check-only",
    action="store_true",
    help="Apply the contract to an existing --out file; build no environment.",
  )
  return parser


def main() -> None:
  args = build_parser().parse_args()
  if args.check_only:
    if args.task or args.checkpoint:
      raise SystemExit("--check-only ignores --task and --checkpoint; pass --out only")
  else:
    if not args.task or not args.checkpoint:
      raise SystemExit("--task and --checkpoint are required unless --check-only")
    export(args)

  report = check_contract(args.out)
  metadata = report.pop("metadata")
  print("contract:")
  for key, value in report.items():
    print(f"  {key}: {value}")
  print("metadata:")
  print(json.dumps(metadata, indent=2, sort_keys=True))
  print("[OK] controller contract satisfied")


if __name__ == "__main__":
  main()
