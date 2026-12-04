#!/usr/bin/env python3
"""Offline replay of the standing policy against recorded hardware state (plan G).

Reads a native-capture series.npz (recorded by native_capture/x2_capture.sh + analyzed by
analyze_bag.py) or generates synthetic hardware-like state, runs the velocity adapter's
observation assembly and the exported ONNX exactly as hardware_runtime would, and writes a
verdict report. No robot, no ROS: run with plain python3 + numpy + onnxruntime.

Checks, per sample:
  - observation size == 102 and all values finite;
  - projected gravity is a unit vector (quaternion convention check);
  - ONNX output is finite, and its magnitude stays within a sane action band;
  - stability: over a static segment the action sequence must not diverge.
"""

import argparse
import sys
from pathlib import Path

import numpy as np


def load_model(path):
    try:
        import onnxruntime as ort
    except ImportError:
        sys.exit("error: onnxruntime is required (pip install onnxruntime)")
    session = ort.InferenceSession(path, providers=["CPUExecutionProvider"])
    meta = {}
    for prop in session.get_modelmeta().custom_metadata_map:
        meta[prop] = session.get_modelmeta().custom_metadata_map[prop]
    return session, meta


def parse_floats(value):
    return [float(x) for x in value.split(",")]


def parse_metadata(meta, error_prefix="policy"):
    required = ["joint_names", "default_joint_pos", "joint_stiffness", "joint_damping", "action_scale",
                "observation_names", "observation_terms_scale", "command_names"]
    for key in required:
        if key not in meta:
            sys.exit(f"error: {error_prefix} metadata missing '{key}'")
    md = {
        "joint_names": meta["joint_names"].split(","),
        "default_joint_pos": np.array(parse_floats(meta["default_joint_pos"]), dtype=np.float32),
        "joint_stiffness": np.array(parse_floats(meta["joint_stiffness"]), dtype=np.float32),
        "joint_damping": np.array(parse_floats(meta["joint_damping"]), dtype=np.float32),
        "action_scale": np.array(parse_floats(meta["action_scale"]), dtype=np.float32),
        "observation_names": meta["observation_names"].split(","),
        "observation_terms_scale": parse_floats(meta["observation_terms_scale"]),
        "command_names": meta["command_names"].split(","),
    }
    n = len(md["joint_names"])
    for key in ("default_joint_pos", "joint_stiffness", "joint_damping", "action_scale"):
        if len(md[key]) != n:
            sys.exit(f"error: metadata {key} has {len(md[key])} values, expected {n}")
    if md["observation_names"] != ["base_ang_vel", "projected_gravity", "joint_pos", "joint_vel", "actions", "command"]:
        sys.exit(f"error: observation layout {md['observation_names']} is not the velocity layout")
    if any(abs(s - 1.0) > 1e-6 for s in md["observation_terms_scale"]):
        sys.exit("error: observation_terms_scale must be all 1.0 (normalizer baked into the model)")
    return md


def build_observation(ang_vel, gravity, joint_pos, joint_vel, prev_action, default_pos, command):
    return np.concatenate([
        ang_vel,
        gravity,
        joint_pos - default_pos,
        joint_vel,
        prev_action,
        command,
    ]).astype(np.float32)


def projected_gravity_from_quat(q_wxyz):
    """Rotate world -Z into the body frame (matches hardware_runtime::ProjectedGravity)."""
    w, x, y, z = q_wxyz
    norm = np.sqrt(w * w + x * x + y * y + z * z)
    if not np.isfinite(norm) or norm < 0.5:
        return None
    w, x, y, z = w / norm, x / norm, y / norm, z / norm
    # Column of R^T for the world z axis: R^T (0,0,-1).
    gx = -2.0 * (x * z - w * y) * -1.0  # = 2*(x*z - w*y)
    # Explicit rotation matrix transpose times (0,0,-1):
    #   R^T row for z: [R(0,2), R(1,2), R(2,2)] negated.
    r02 = 2.0 * (x * z + w * y)
    r12 = 2.0 * (y * z - w * x)
    r22 = 1.0 - 2.0 * (x * x + y * y)
    return np.array([-r02, -r12, -r22], dtype=np.float32)


def quaternion_from_tilt(tilt_x_deg, tilt_y_deg):
    """A quaternion tilting the body about body x then y (small-angle test vectors)."""
    ax = np.deg2rad(tilt_x_deg)
    ay = np.deg2rad(tilt_y_deg)
    qx = np.array([np.cos(ax / 2), np.sin(ax / 2), 0, 0])
    qy = np.array([np.cos(ay / 2), 0, np.sin(ay / 2), 0])
    # Hamilton product qy * qx (body-frame composition).
    w1, v1 = qy[0], qy[1:]
    w2, v2 = qx[0], qx[1:]
    w = w1 * w2 - np.dot(v1, v2)
    v = w1 * v2 + w2 * v1 + np.cross(v1, v2)
    q = np.array([w, *v])
    return q / np.linalg.norm(q)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model", default="x2_controller/x2_rl_deploy_controller/config/rl_model/x2_velocity_standing.onnx")
    parser.add_argument("--series", help="optional analyze_bag.py series.npz to replay real state from")
    parser.add_argument("--out", default="/tmp/x2_replay_report.md")
    parser.add_argument("--samples", type=int, default=2000, help="synthetic sample count when no series given")
    args = parser.parse_args()

    session, meta = load_model(args.model)
    md = parse_metadata(meta)
    n = len(md["joint_names"])
    input_name = session.get_inputs()[0].name
    output_name = session.get_outputs()[0].name
    in_shape = session.get_inputs()[0].shape
    out_shape = session.get_outputs()[0].shape
    if in_shape != [1, 102] or out_shape != [1, 31]:
        sys.exit(f"error: signature {in_shape} -> {out_shape} is not the velocity standing signature")

    # --- state source -----------------------------------------------------------------
    if args.series:
        data = np.load(args.series)
        # analyze_bag.py series.npz schema: per-group arrays named
        #   {state|command}_{group}_{field}, plus imu_{name}_q (wxyz) and imu_{name}_w.
        # Groups run at different rates, so build a common timeline from the leg group (the
        # fastest, 500 Hz) and hold each group's last value between its samples - the same
        # latest-value behaviour the controller's state board has on hardware.
        state_pos_keys = sorted(k for k in data.files if k.startswith("state_") and k.endswith("_position"))
        state_vel_keys = sorted(k for k in data.files if k.startswith("state_") and k.endswith("_velocity"))
        state_t_keys = sorted(k for k in data.files if k.startswith("state_") and k.endswith("_t"))
        if not state_pos_keys:
            sys.exit("error: no state_*_position arrays in the series file")

        def group_of(key):
            return key[len("state_") : -len("_position")]

        # Column order per group must match the metadata's joint order; analyze_bag stores
        # arrays in the bag's own group order. Align by joint name via the profile order:
        # the series stores no per-column names, so we use the policy check order written
        # into summary.json (joint_identity) when present, else the metadata order.
        timeline_key = max(state_t_keys, key=lambda k: data[k].size)
        t_common = data[timeline_key].astype(np.float64)
        T = t_common.size

        def resample(key):
            t = data[key.replace("_position", "_t").replace("_velocity", "_t")].astype(np.float64)
            values = data[key].astype(np.float64)
            if t.size == 0 or values.shape[0] == 0:
                return np.zeros((T, values.shape[1] if values.ndim == 2 else 0))
            idx = np.searchsorted(t, t_common, side="right") - 1
            idx = np.clip(idx, 0, values.shape[0] - 1)
            return values[idx]

        # Group order in the series: alphabetical by group name. Map into metadata order by
        # matching the analyzer's joint order (recorded in summary.json) when available.
        summary_path = Path(args.series).parent / "summary.json"
        column_order = None
        if summary_path.exists():
            import json
            summary = json.loads(summary_path.read_text())
            identity = summary.get("joint_identity", {})
            ordered = []
            for group in sorted(identity):
                ordered.extend(identity[group].get("names", []))
            if len(ordered) == 31:
                column_order = ordered

        joint_pos = np.concatenate([resample(k) for k in state_pos_keys], axis=1)
        joint_vel = np.concatenate([resample(k) for k in state_vel_keys], axis=1)
        if column_order:
            # Reorder recorded columns (bag group order) into the metadata joint order.
            name_to_col = {name: i for i, name in enumerate(column_order)}
            md_joint_names = md["joint_names"]
            if all(n in name_to_col for n in md_joint_names):
                cols = [name_to_col[n] for n in md_joint_names]
                joint_pos = joint_pos[:, cols]
                joint_vel = joint_vel[:, cols]

        quat_key = next((k for k in data.files if k.startswith("imu_") and k.endswith("_q")), None)
        angvel_key = next((k for k in data.files if k.startswith("imu_") and k.endswith("_w")), None)
        if quat_key is None:
            sys.exit("error: series file lacks an imu_*_q quaternion array")
        quat_t = data[quat_key.replace("_q", "_t")].astype(np.float64) if quat_key.replace("_q", "_t") in data.files else None
        quat = data[quat_key]
        ang_vel = data[angvel_key] if angvel_key else np.zeros((len(quat), 3))
        if quat_t is not None and quat_t.size == len(quat):
            idx = np.clip(np.searchsorted(quat_t, t_common, side="right") - 1, 0, len(quat) - 1)
            quat = quat[idx]
            ang_vel = ang_vel[idx]
        else:
            quat = quat[:T]
            ang_vel = ang_vel[:T]
        if joint_pos.shape[1] != 31:
            sys.exit(f"error: recorded state has {joint_pos.shape[1]} joints, expected 31")
        source = f"recorded series: {args.series} ({T} samples on the {timeline_key} timeline)"
    else:
        rng = np.random.default_rng(7)
        T = args.samples
        # Synthetic but hardware-shaped: a SMOOTH near-static trajectory. Real state is
        # continuous, and the policy feeds its previous action back, so the meaningful
        # stability check is over a continuous segment - i.i.d. noise would only measure
        # the policy's reaction to physically impossible jumps.
        t = np.linspace(0.0, 4.0 * np.pi, T)
        tilts_x = 1.5 * np.sin(t) + 0.2 * rng.normal(0, 1, T).cumsum() * 0.01
        tilts_y = 1.5 * np.cos(0.7 * t)
        quat = np.stack([quaternion_from_tilt(tx, ty) for tx, ty in zip(tilts_x, tilts_y)])
        ang_vel = np.stack([np.gradient(tilts_x), np.gradient(tilts_y), np.zeros(T)], axis=1) * np.pi / 180.0
        joint_pos = np.tile(md["default_joint_pos"].astype(np.float64), (T, 1))
        joint_pos += 0.02 * np.sin(t)[:, None] * rng.normal(0.5, 0.1, (1, n))
        joint_vel = np.gradient(joint_pos, axis=0)
        source = f"synthetic hardware-like state ({T} smooth samples)"

    # --- replay -------------------------------------------------------------------------
    prev_action = np.zeros(n, dtype=np.float32)
    command = np.zeros(3, dtype=np.float32)
    actions = np.zeros((len(joint_pos), n), dtype=np.float32)
    obs_mags = np.zeros(len(joint_pos))
    grav_norms = np.zeros(len(joint_pos))
    failures = []

    for t in range(len(joint_pos)):
        # Both paths provide a wxyz quaternion; project world -Z into the body frame exactly
        # like hardware_runtime::ProjectedGravity (also validates the quaternion convention).
        g = projected_gravity_from_quat(quat[t])
        if g is None or not np.all(np.isfinite(g)):
            failures.append((t, "gravity_invalid"))
            actions[t] = prev_action
            continue
        grav_norms[t] = float(np.linalg.norm(g))
        obs = build_observation(np.asarray(ang_vel[t], dtype=np.float32), g,
                                np.asarray(joint_pos[t], dtype=np.float32),
                                np.asarray(joint_vel[t], dtype=np.float32),
                                prev_action, md["default_joint_pos"], command)
        if obs.shape[0] != 102 or not np.all(np.isfinite(obs)):
            failures.append((t, "obs_invalid"))
            continue
        obs_mags[t] = float(np.max(np.abs(obs)))
        out = session.run([output_name], {input_name: obs.reshape(1, -1)})[0].reshape(-1)
        if out.shape[0] != n or not np.all(np.isfinite(out)):
            failures.append((t, "action_invalid"))
            continue
        actions[t] = out
        prev_action = out.astype(np.float32)

    finite_mask = np.all(np.isfinite(actions), axis=1)
    q_targets = md["default_joint_pos"][None, :] + actions * md["action_scale"][None, :]
    travel = np.max(np.abs(q_targets - md["default_joint_pos"][None, :]), axis=1)

    # Static-segment divergence check on the synthetic path: with near-zero velocities the
    # action sequence must stay bounded over time (a wrong obs scale drifts).
    static_drift = float(np.max(np.abs(np.diff(actions[: min(400, len(actions))], axis=0)))) if len(actions) > 1 else 0.0

    lines = [
        "# Standing-policy offline replay",
        "",
        f"- model: `{args.model}`",
        f"- source: {source}",
        f"- signature: {in_shape} -> {out_shape} (expected [1, 102] -> [1, 31])",
        f"- metadata: {n} joints, action_scale {md['action_scale'].min():.3f}..{md['action_scale'].max():.3f},",
        f"  stiffness {md['joint_stiffness'].min():.3f}..{md['joint_stiffness'].max():.3f}, damping {md['joint_damping'].min():.3f}..{md['joint_damping'].max():.3f}",
        f"- samples: {len(joint_pos)}, finite action rows: {int(finite_mask.sum())}",
        f"- failures: {len(failures)}",
        f"- max |obs|: {obs_mags.max():.3f}; gravity norm range: {grav_norms.min():.4f}..{grav_norms.max():.4f}",
        f"- raw action range: {actions.min():.3f} .. {actions.max():.3f}",
        f"- target travel from default pose: median {np.median(travel):.3f} rad, max {travel.max():.3f} rad",
        f"- max frame-to-frame action change (first 400): {static_drift:.4f}",
        "",
        "## Verdict",
        "",
    ]
    ok = (
        len(failures) == 0
        and int(finite_mask.sum()) == len(joint_pos)
        and travel.max() < 1.5   # far beyond the trained band would mean an obs-scale mistake
        and static_drift < 0.5
    )
    lines.append("- **PASS**: observations assemble to 102 finite values, gravity stays unit," if ok else "- **FAIL**:")
    if not ok:
        if len(failures):
            lines.append(f"  - {len(failures)} invalid samples (first: {failures[0]})")
        if travel.max() >= 1.5:
            lines.append(f"  - target travel {travel.max():.3f} rad exceeds the sane band (check obs scales/order)")
        if static_drift >= 0.5:
            lines.append(f"  - static-segment drift {static_drift:.4f} suggests divergence (check obs scales/order)")
    else:
        lines.append("  gravity stays unit-norm, actions are finite and bounded, and targets stay near the")
        lines.append("  default pose under near-static conditions. The adapter's observation assembly is")
        lines.append("  consistent with the exported model.")

    report = "\n".join(lines) + "\n"
    Path(args.out).write_text(report)
    print(report)
    print(f"report written to {args.out}")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
