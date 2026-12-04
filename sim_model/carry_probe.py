#!/usr/bin/env python3
"""Derive and check the harness ball point for the carry pose the rehearsal holds.

The vendor model is torque-actuated: the controller publishes a position target with
stiffness and damping, and the simulator closes the loop.  The arm therefore settles below the
kinematic carry pose, and by a different amount for every carry pose.  ``BALL_WORLD_POS`` in
``build_overlay.py`` is baked for one of those settled poses, so it has to be re-derived when the
pose changes.  This does that.

Run it with mjlab's interpreter, from ``x2_docker/sim_model``::

    /home/agiuser/projects/mjlab/.venv/bin/python carry_probe.py
    /home/agiuser/projects/mjlab/.venv/bin/python carry_probe.py --release

``--release`` holds the ball at the derived point, clears the harness weld, and prints where the
ball goes.  A bed that is not level loses the ball, which is worth knowing before a rehearsal.

Inputs, all read rather than restated:

* the carry target, from ``joint_default.pose`` of the controller config (the sim launcher's
  ``x2_tennis.yaml`` by default);
* the per-joint stiffness and damping, from the policy export's metadata.
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

import mujoco
import numpy as np
import onnxruntime as ort
import yaml

HERE = Path(__file__).resolve().parent
REPO = HERE.parent
DEFAULT_MODEL = HERE / "x2tennis_suspended/robot/x2tennis_suspended/model_info/scene.xml"
DEFAULT_ONNX = REPO / "x2_controller/x2_rl_deploy_controller/config/rl_model/x2_velocity_tennis.onnx"
DEFAULT_CONFIG = REPO / "x2_controller/x2_rl_deploy_controller/config/hardware/x2_tennis.yaml"
SETTLE_S = 8.0


def load_inputs(onnx_path: Path, config_path: Path):
    meta = ort.InferenceSession(str(onnx_path), providers=["CPUExecutionProvider"]).get_modelmeta()
    metadata = meta.custom_metadata_map
    names = metadata["joint_names"].split(",")
    kp = np.array([float(v) for v in metadata["joint_stiffness"].split(",")])
    kd = np.array([float(v) for v in metadata["joint_damping"].split(",")])
    pose = yaml.safe_load(config_path.read_text())["joint_default"]["pose"]
    missing = [n for n in names if n not in pose]
    if missing:
        raise SystemExit(f"{config_path} has no carry target for {missing}")
    return names, kp, kd, np.array([float(pose[n]) for n in names])


class Hold:
    """One model, driven at the carry target with the base pinned."""

    def __init__(self, model_path: Path, names, kp, kd, target):
        self.model = mujoco.MjModel.from_xml_path(str(model_path))
        self.data = mujoco.MjData(self.model)
        self.names, self.kp, self.kd, self.target = names, kp, kd, target
        m = self.model
        self.qadr = {
            mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_JOINT, j): m.jnt_qposadr[j] for j in range(m.njnt)
        }
        self.dadr = {
            mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_JOINT, j): m.jnt_dofadr[j] for j in range(m.njnt)
        }
        self.face = m.site("face_center").id
        self.ball_q = m.jnt_qposadr[m.joint("ball_free").id]
        self.ball_d = m.jnt_dofadr[m.joint("ball_free").id]
        welds = [i for i in range(m.neq) if (m.eq(i).name or "") == "ball_hold"]
        if len(welds) != 1:
            raise SystemExit(f"expected one ball_hold weld, found {len(welds)}")
        self.weld = welds[0]
        self.data.qpos[:] = m.qpos0
        for name, value in zip(names, target, strict=True):
            self.data.qpos[self.qadr[name]] = value
        self.base = m.qpos0[:7].copy()
        self.dt = m.opt.timestep

    def step(self, weld: bool, pin_ball=None, pin_identity: bool = True):
        d, m = self.data, self.model
        d.qpos[:7] = self.base
        d.qvel[:6] = 0.0
        if pin_ball is not None:
            d.qpos[self.ball_q : self.ball_q + 3] = pin_ball
            if pin_identity:
                d.qpos[self.ball_q + 3 : self.ball_q + 7] = [1.0, 0.0, 0.0, 0.0]
            d.qvel[self.ball_d : self.ball_d + 6] = 0.0
        d.eq_active[self.weld] = 1 if weld else 0
        tau = np.zeros(m.nu)
        for a in range(m.nu):
            joint = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_ACTUATOR, a)[len("motor_") :]
            i = self.names.index(joint)
            tau[a] = (
                self.kp[i] * (self.target[i] - d.qpos[self.qadr[joint]])
                - self.kd[i] * d.qvel[self.dadr[joint]]
            )
        d.ctrl[:] = tau
        mujoco.mj_step(m, d)
        d.qpos[:7] = self.base

    def run(self, seconds: float, weld: bool, pin_ball=None):
        for _ in range(int(seconds / self.dt)):
            self.step(weld, pin_ball=pin_ball, pin_identity=False)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model", type=Path, default=DEFAULT_MODEL)
    parser.add_argument("--onnx", type=Path, default=DEFAULT_ONNX)
    parser.add_argument("--config", type=Path, default=DEFAULT_CONFIG)
    parser.add_argument("--gap", type=float, default=None,
                        help="gap in metres; defaults to build_overlay.BALL_HELD_GAP_M")
    parser.add_argument("--release", action="store_true",
                        help="clear the weld and follow the ball for 1.5 s")
    parser.add_argument("--settle-s", type=float, default=SETTLE_S)
    args = parser.parse_args()

    sys.path.insert(0, str(HERE))
    import build_overlay  # noqa: PLC0415 - the constant lives there and must not be copied

    gap = build_overlay.BALL_HELD_GAP_M if args.gap is None else args.gap
    radius = build_overlay.tc.BALL_RADIUS
    names, kp, kd, target = load_inputs(args.onnx, args.config)
    hold = Hold(args.model, names, kp, kd, target)
    hold.run(args.settle_s, weld=True)

    data, model = hold.data, hold.model
    face = data.site_xpos[hold.face].copy()
    normal = data.site_xmat[hold.face].reshape(3, 3)[:, 2].copy()
    tilt = np.degrees(np.arccos(min(1.0, normal[2])))
    ball = face + normal * (radius + gap)
    print(f"model            {args.model}")
    print(f"carry target     {args.config}")
    print(f"settled face     {face[0]:.9f} {face[1]:.9f} {face[2]:.9f} m")
    print(f"bed normal       {normal[0]:.9f} {normal[1]:.9f} {normal[2]:.9f}  tilt {tilt:.2f} deg")
    print(f"BALL_WORLD_POS   ({ball[0]:.6f}, {ball[1]:.6f}, {ball[2]:.6f})  for a {gap * 1000:.1f} mm gap")
    print(f"ball mass        {model.body_mass[model.body('ball').id] * 1000:.1f} g")

    if args.release:
        # Hold the ball at the derived point, then clear the weld and watch it.
        hold.run(0.2, weld=False, pin_ball=ball)
        print("\nreleased; gap is measured along the bed normal from the face centre:")
        for k in range(int(1.5 / hold.dt)):
            hold.step(weld=False)
            rel = data.qpos[hold.ball_q : hold.ball_q + 3] - data.site_xpos[hold.face]
            plate = data.site_xmat[hold.face].reshape(3, 3).T @ rel
            if k % 250 == 0 or k == int(1.5 / hold.dt) - 1:
                print(f"  t={k * hold.dt:4.2f}s  gap {plate[2] - radius:+.4f} m  "
                      f"in-plane ({plate[0]:+.4f}, {plate[1]:+.4f})  contacts {data.ncon}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
