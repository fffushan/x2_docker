#!/usr/bin/env python3
"""Host-side checks for the X2 tennis overlay built by ``build_overlay.py``.

Run with mjlab's interpreter, which has the MuJoCo bindings and the tennis
constants::

    /home/agiuser/projects/mjlab/.venv/bin/python \
        /home/agiuser/projects/x2_docker/sim_model/verify_overlay.py

It compiles the overlay scene and asserts the contract the tennis overlay has to
meet, then drops the ball on the string bed for 2.0 s at the vendor 1 ms step.

The vendor XML drives its 31 joints with torque ``<motor>`` actuators and no
position servo, so an unpinned robot collapses within a fraction of a second and
would carry the bed out from under the ball.  The drop test therefore pins the
robot's base and joints to the reset pose every step and leaves the ball and its
contacts fully dynamic.  To make the pinned bed truly static, the fixture also
zeroes model gravity ---- which would otherwise keep accelerating the pinned arm
inside each step and let bed friction drag the ball ---- and applies the ball's
weight as an external force on the ball body instead.  The ball's dynamics and
the ballistic/bed contact are unchanged; this is not a test of the vendor
controller.
"""

from __future__ import annotations

from pathlib import Path

import mujoco
import numpy as np
from mjlab.asset_zoo.robots.agibot_x2 import tennis_constants as tc

import build_overlay

SCENE = (
  Path(__file__).resolve().parent
  / "x2tennis"
  / "robot"
  / "x2tennis"
  / "model_info"
  / "scene.xml"
)


def _qposadr(model: mujoco.MjModel, name: str) -> int:
  return int(model.jnt_qposadr[model.joint(name).id])


def _dofadr(model: mujoco.MjModel, name: str) -> int:
  return int(model.jnt_dofadr[model.joint(name).id])


def _robot_state(model: mujoco.MjModel, data: mujoco.MjData) -> None:
  """Put the free base and all robot joints at the overlay's reset pose."""
  data.qpos[:] = model.qpos0
  data.qpos[0:7] = model.qpos0[0:7]
  for name, value in tc.BAT_CARRY_POSE.items():
    data.qpos[_qposadr(model, name)] = value
  data.qvel[:] = 0.0


def check_model() -> tuple[mujoco.MjModel, mujoco.MjData]:
  model = mujoco.MjModel.from_xml_path(str(SCENE))
  data = mujoco.MjData(model)
  _robot_state(model, data)
  mujoco.mj_forward(model, data)

  body_names = [model.body(i).name for i in range(model.nbody)]
  print("body list:")
  for index, name in enumerate(body_names):
    print(f"  [{index:2d}] {name}")

  assert (model.nq, model.nv, model.nu) == (45, 43, 31), (
    model.nq,
    model.nv,
    model.nu,
  )
  assert model.opt.timestep == 0.001, model.opt.timestep
  assert model.opt.integrator == mujoco.mjtIntegrator.mjINT_EULER
  for name in (tc.CLAMP_BODY, tc.RACKET_BODY, "ball"):
    assert name in body_names, f"missing body {name}"
  assert model.site(tc.FACE_SITE).id >= 0, f"missing site {tc.FACE_SITE}"

  wrist = model.body(tc.WRIST_BODY).id
  assert model.body_geomnum[wrist] == 1, model.body_geomnum[wrist]
  assert abs(model.body_mass[wrist] - tc.CONNECTOR_MASS) < 1e-12
  assert abs(model.body_mass[model.body("ball").id] - tc.BALL_MASS) < 1e-12
  assert abs(model.body_mass[model.body(tc.CLAMP_BODY).id] - tc.CLAMP_MASS) < 1e-12
  assert abs(model.body_mass[model.body(tc.RACKET_BODY).id] - tc.RACKET_MASS) < 1e-12

  bed = model.geom(tc.BED_GEOM).id
  np.testing.assert_allclose(model.geom_friction[bed], tc.CONTACT_FRICTION)
  np.testing.assert_allclose(model.geom_solref[bed], tc.BED_SOLREF)
  np.testing.assert_allclose(model.geom_solimp[bed], tc.BED_SOLIMP)
  assert model.geom_condim[bed] == 6
  assert model.geom_priority[bed] == 1

  if build_overlay.BALL_MOUNT in ("free", "harness"):
    np.testing.assert_allclose(model.qpos0[38:41], build_overlay.BALL_WORLD_POS, atol=0)
  if build_overlay.BALL_MOUNT == "harness":
    welds = [i for i in range(model.neq) if (model.eq(i).name or "") == "ball_hold"]
    assert len(welds) == 1, f"expected one ball_hold weld, found {len(welds)}"
    assert int(model.eq_obj2id[welds[0]]) == 0, "the ball harness weld must target the world"
    print(f"ball harnessed at {np.array2string(model.qpos0[38:41], precision=6)} m "
          "(world weld, released by the ball_release command)")
    # The world point was measured on a live rehearsal, so it is exact at the pose the plate
    # SETTLES into, not at the kinematic carry pose.  Report the nominal gap for reference; the
    # authority is the live measurement (tennis_shadow_node.py --debug-truth prints the plate-frame
    # position of the held ball, whose z is the live gap plus the radius).
    probe = mujoco.MjData(model)
    qadr = {
      mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_JOINT, j): model.jnt_qposadr[j]
      for j in range(model.njnt)
    }
    for name, value in tc.BAT_CARRY_POSE.items():
      probe.qpos[qadr[name]] = value
    mujoco.mj_forward(model, probe)
    face_id = model.site(tc.FACE_SITE).id
    held = model.qpos0[38:41] - probe.site_xpos[face_id]
    held_plate = probe.site_xmat[face_id].reshape(3, 3).T @ held
    nominal_gap = float(held_plate[2] - tc.BALL_RADIUS)
    print(
      f"  plate-frame offset at the training carry pose {np.array2string(held_plate, precision=6)} m"
      f" -> gap {nominal_gap * 1000:.1f} mm there"
    )
    print(
      "    (the rehearsal holds the controller config's pose instead; the baked gap is"
      f" {build_overlay.BALL_HELD_GAP_M * 1000:.1f} mm at that settled pose - see carry_probe.py)"
    )
  if build_overlay.BALL_MOUNT == "free":
    assert not [i for i in range(model.neq) if (model.eq(i).name or "") == "ball_hold"], \
      "BALL_MOUNT is 'free' but the model carries a ball_hold weld"
    print(f"ball free at {np.array2string(model.qpos0[38:41], precision=6)} m (no attachment)")
  elif build_overlay.BALL_MOUNT == "plate":
    # The held ball is mounted in the plate frame, so it must not equal the trained world spawn:
    # that point is 0.20 m above the bed, and the rehearsal releases from BALL_HELD_GAP_M.
    qadr = {
      mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_JOINT, j): model.jnt_qposadr[j]
      for j in range(model.njnt)
    }
    probe = mujoco.MjData(model)
    for name, value in tc.BAT_CARRY_POSE.items():
      probe.qpos[qadr[name]] = value
    mujoco.mj_forward(model, probe)
    face_id = model.site(tc.FACE_SITE).id
    held = model.qpos0[38:41] - probe.site_xpos[face_id]
    held_plate = probe.site_xmat[face_id].reshape(3, 3).T @ held
    np.testing.assert_allclose(
      held_plate, [0.0, 0.0, tc.BALL_RADIUS + build_overlay.BALL_HELD_GAP_M], atol=1e-9
    )
    print(
      f"held ball {np.array2string(held_plate, precision=6)} m in the plate frame "
      f"(gap {build_overlay.BALL_HELD_GAP_M * 1000:.1f} mm)"
    )

  print(f"nq={model.nq} nv={model.nv} nu={model.nu}")
  print(f"timestep={model.opt.timestep} integrator=Euler")
  print(f"wrist body mass={model.body_mass[wrist]:.4f} kg, geoms=1")
  print(f"ball mass={model.body_mass[model.body('ball').id]:.4f} kg")
  print(f"bed geom id={bed} condim={model.geom_condim[bed]} priority=1")
  return model, data


def weld_follow_test(model: mujoco.MjModel, data: mujoco.MjData) -> None:
  """The held ball must ride the plate, not sit at a world point.

  The rehearsal reaches the hold through a PD sag, so a world-fixed spawn lands the ball in the
  wrong place relative to the racket.  This moves the arm with the weld active and requires the
  plate-frame offset to stay put.
  """
  eq = model.eq("ball_hold").id
  data.eq_active[eq] = 1
  # Gravity off keeps the unactuated arm still: this model has torque motors and no servo, so with
  # gravity on every joint that is not overwritten below would collapse and swing the racket.
  model.opt.gravity[:] = 0.0
  data.xfrc_applied[:] = 0.0
  for name, value in tc.BAT_CARRY_POSE.items():
    data.qpos[_qposadr(model, name)] = value
  data.qvel[:] = 0.0
  mujoco.mj_forward(model, data)

  face = model.site(tc.FACE_SITE).id
  ball_qpos = _qposadr(model, "ball_free")

  def offset() -> np.ndarray:
    rel = data.qpos[ball_qpos : ball_qpos + 3] - data.site_xpos[face]
    return data.site_xmat[face].reshape(3, 3).T @ rel

  start = offset()
  ramp = {
    "right_elbow_joint": tc.BAT_CARRY_POSE["right_elbow_joint"] + 0.35,
    "left_elbow_joint": tc.BAT_CARRY_POSE["left_elbow_joint"] - 0.25,
    "right_shoulder_pitch_joint": tc.BAT_CARRY_POSE["right_shoulder_pitch_joint"] - 0.20,
  }
  peak = 0.0
  for step in range(1000):
    frac = min(1.0, step / 500.0)
    for name, target in ramp.items():
      base = tc.BAT_CARRY_POSE[name]
      data.qpos[_qposadr(model, name)] = base + (target - base) * frac
    mujoco.mj_step(model, data)
    peak = max(peak, float(np.abs(offset() - start).max()))

  end = offset()
  drift = float(np.abs(end - start).max())
  print(
    f"\nweld follow: plate-frame offset {np.array2string(start, precision=6)} -> "
    f"{np.array2string(end, precision=6)} m, drift {drift * 1000:.3f} mm, "
    f"peak {peak * 1000:.3f} mm"
  )
  assert drift < 2e-3, f"held ball drifted {drift * 1000:.3f} mm in the plate frame"


def drop_test(model: mujoco.MjModel, data: mujoco.MjData) -> None:
  bed = model.geom(tc.BED_GEOM).id
  ball_geom = model.geom("ball_collision").id
  floor = model.geom("floor").id
  ball_body = model.body("ball").id
  face = model.site(tc.FACE_SITE).id

  _robot_state(model, data)
  # The harness hold welds the ball to the racket, so a drop test must release it first.  It was a
  # weld to the *world* before the mount moved to the plate, and leaving it on would drag the ball
  # towards the racket instead of letting it fall.
  if build_overlay.BALL_MOUNT != "free":
    data.eq_active[model.eq("ball_hold").id] = 0
  mujoco.mj_forward(model, data)
  # Static fixture: gravity on the ball only (see the module docstring).
  model.opt.gravity[:] = 0.0
  data.xfrc_applied[ball_body, 2] = -tc.BALL_MASS * 9.81
  face_pos = data.site_xpos[face].copy()
  face_normal = data.site_xmat[face].reshape(3, 3)[:, 2].copy()
  print(
    f"\ndrop test: face_center={np.array2string(face_pos, precision=6)} "
    f"normal={np.array2string(face_normal, precision=6)}"
  )
  held = data.qpos[_qposadr(model, "ball_free") : _qposadr(model, "ball_free") + 3] - face_pos
  if build_overlay.BALL_MOUNT in ("harness", "free"):
    # `BALL_WORLD_POS` is baked for the pose the rehearsal *settles* into, which PD sag puts below
    # this pinned kinematic pose.  Dropping from the baked point here would measure the difference
    # between two poses instead of the release.  Place the ball for THIS pose, at the same gap, so
    # the test measures the contact and the rebound the rehearsal will see.
    ball_q = _qposadr(model, "ball_free")
    data.qpos[ball_q : ball_q + 3] = face_pos + face_normal * (
      tc.BALL_RADIUS + build_overlay.BALL_HELD_GAP_M
    )
    data.qpos[ball_q + 3 : ball_q + 7] = [1.0, 0.0, 0.0, 0.0]
    mujoco.mj_forward(model, data)
    print(
      f"    ball placed at this pose's bed + {build_overlay.BALL_HELD_GAP_M * 1000:.1f} mm "
      f"gap {np.array2string(data.qpos[ball_q : ball_q + 3], precision=6)} m"
    )
  if build_overlay.BALL_MOUNT == "plate":
    held_plate = data.site_xmat[face].reshape(3, 3).T @ held
    expect = tc.BALL_RADIUS + build_overlay.BALL_HELD_GAP_M
    np.testing.assert_allclose(held_plate, [0.0, 0.0, expect], atol=1e-9)
    print(
      f"held ball in the plate frame {np.array2string(held_plate, precision=6)} m "
      f"(expected bed surface + {build_overlay.BALL_HELD_GAP_M * 1000:.1f} mm gap)"
    )
  elif build_overlay.BALL_MOUNT == "harness":
    print(f"ball harnessed at {np.array2string(data.qpos[_qposadr(model, 'ball_free') : _qposadr(model, 'ball_free') + 3], precision=6)} m, weld released for this test")
  else:
    print(f"ball starts free at z={held[2] + face_pos[2]:.6f} m, no attachment")

  dt = model.opt.timestep
  steps = round(2.0 / dt)
  base_qpos = data.qpos[:7].copy()
  joint_adrs = [_qposadr(model, name) for name in tc.BAT_CARRY_POSE]
  joint_values = np.array([tc.BAT_CARRY_POSE[name] for name in tc.BAT_CARRY_POSE])
  robot_dofs = np.concatenate(
    [np.arange(6), np.array([_dofadr(model, name) for name in tc.BAT_CARRY_POSE])]
  )

  z_trace: list[tuple[float, float]] = []
  bed_contact_steps = 0
  floor_contact_steps = 0
  max_bed_force = 0.0
  first_bed_contact = None
  trace_step = max(1, round(0.05 / dt))
  force = np.zeros(6, dtype=np.float64)

  for step in range(steps + 1):
    # Pin the robot before each step; the ball and its contact stay dynamic.
    data.qpos[:7] = base_qpos
    data.qpos[joint_adrs] = joint_values
    data.qvel[robot_dofs] = 0.0
    if step:
      mujoco.mj_step(model, data)
    t = step * dt
    ball_z = float(data.xpos[ball_body, 2])
    z_trace.append((t, ball_z))
    if step % trace_step == 0:
      print(f"  t={t:4.2f} s  ball z={ball_z:.6f} m  ncon={data.ncon}")
    for index in range(data.ncon):
      contact = data.contact[index]
      pair = {contact.geom1, contact.geom2}
      if pair == {bed, ball_geom}:
        bed_contact_steps += 1
        if first_bed_contact is None:
          first_bed_contact = t
        mujoco.mj_contactForce(model, data, index, force)
        max_bed_force = max(max_bed_force, float(force[0]))
      if pair == {floor, ball_geom}:
        floor_contact_steps += 1

  final = z_trace[-1][1]
  min_z = min(z for _, z in z_trace)
  after_contact = [
    z for t, z in z_trace if first_bed_contact is not None and t >= first_bed_contact
  ]
  apex = max(after_contact) if after_contact else float("nan")
  ball_xy = data.xpos[ball_body, :2]
  print(
    f"  contacts: {bed_contact_steps} bed-contact steps, "
    f"{floor_contact_steps} floor-contact steps, first bed contact "
    f"at {first_bed_contact if first_bed_contact is None else round(first_bed_contact, 3)} s"
  )
  print(f"  max bed normal force={max_bed_force:.2f} N")
  print(
    f"  ball z: start={z_trace[0][1]:.6f} min={min_z:.6f} "
    f"rebound apex={apex:.6f} final={final:.6f} m"
  )
  print(f"  final ball xy={np.array2string(ball_xy, precision=6)} m")

  assert bed_contact_steps > 0, "ball never contacted the string bed"
  assert floor_contact_steps == 0, "ball touched the floor"
  rest_z = face_pos[2] + tc.BALL_RADIUS
  assert final > rest_z - 0.01, (
    f"ball final z {final:.6f} below bed rest height {rest_z:.6f}"
  )
  # The calibrated bed is deliberately soft: a 1.98 m/s impact sinks it 6.4 mm.
  # "Not falling through" therefore means the ball centre never passes the plate,
  # not that the penetration is zero.
  assert min_z > face_pos[2] - 0.02, (
    f"ball fell through the bed: min z {min_z:.6f}, plate top {face_pos[2]:.6f}"
  )
  horizontal = np.linalg.norm(ball_xy - face_pos[:2])
  assert horizontal < tc.BED_HALF_LENGTH, (
    f"ball ended {horizontal:.4f} m from the bed centre, outside the half length "
    f"{tc.BED_HALF_LENGTH}"
  )
  print(
    "drop test PASSED: the ball bounced on the string bed, never touched the "
    "floor, and stayed within the bed for 2 s"
  )


if __name__ == "__main__":
  model, data = check_model()
  if build_overlay.BALL_MOUNT == "plate":
    weld_follow_test(model, data)
  drop_test(model, data)
