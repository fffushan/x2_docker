#!/usr/bin/env python3
"""Generate the X2 tennis MuJoCo overlay from the vendor simulator tree.

The vendor simulator reads ``$SIM_ROBOT_PATH/model_info/scene.xml`` and
``$SIM_ROBOT_PATH/model_info/default.yaml`` (see
``configuration/robot/lx2501_3_t2d5/simulator/default.yaml``).  Pointing
``SIM_ROBOT_PATH`` at this overlay therefore adds the racket and the ball
without touching the vendor tree::

    x2_docker/sim_model/x2tennis/robot/x2tennis/
      meshes -> <vendor>/configuration/robot/lx2501_3_t2d5/meshes  (relative symlink)
      tennis_meshes -> <mjlab>/.../tennis_meshes                   (relative symlink)
      model_info/scene.xml
      model_info/x2.xml
      model_info/default.yaml
      simulator/default.yaml

Run it with mjlab's interpreter: the tennis numbers and the mesh directory are
imported from ``tennis_constants.py`` so they cannot drift::

    /home/agiuser/projects/mjlab/.venv/bin/python \
        /home/agiuser/projects/x2_docker/sim_model/build_overlay.py

Path resolution: MuJoCo prefixes every ``<mesh file=...>`` with
``meshdir="../meshes"`` from the *main* file, which is ``model_info/scene.xml``.
The tennis meshes cannot be put inside the ``meshes`` symlink without writing
into the vendor tree, so they are a second sibling symlink and every tennis mesh
file starts with ``../tennis_meshes/``; MuJoCo concatenates the two paths and the
kernel resolves the ``..``.

Documented edits to the vendor XML and YAML, all injected below:

* The right hand is replaced by ``right_hand_connector.stl`` with the training
  robot's 0.08 kg wrist inertial, and the hand's collision mesh is removed.  The
  vendor XML still carries the original 0.303847 kg hand on that body; keeping
  it would double-count the wrist and interpenetrate the clamp.
* ``racket_clamp`` and ``tennis_racket`` are added as fixed children of
  ``right_wrist_roll_link``, with the calibrated string-bed plate and the
  ``face_center`` site.
* A free ``ball`` body is added at ``BALL_SPAWN_INIT_POS``.
* The pelvis starts at ``BAT_CARRY_BASE_HEIGHT`` and ``nominal_configuration``
  becomes ``BAT_CARRY_POSE``.  ``BALL_SPAWN_INIT_POS`` is measured in the
  environment frame, whose origin is that reset pose; with the vendor's
  nominal arm pose the string bed is somewhere else and the training spawn
  would not be above it.

The vendor timestep and integrator are not touched: the bed contact parameters
were fitted at 1 ms.
"""

from __future__ import annotations

import json
import os
import re
from pathlib import Path

import mujoco
import numpy as np
import yaml
from mjlab.asset_zoo.robots.agibot_x2 import tennis_constants as tc

REPO_ROOT = Path(__file__).resolve().parents[2]
# The two overlays and the inputs that differ between them.  Building by hand meant setting these
# three globals and remembering the vendor directory and the 5 cm hook drop; forgetting the second
# step leaves the simulator loading a stale bake while the constants read correctly.  ``--variant``
# makes that impossible: the default rebuilds both.
VARIANTS = {
  "base": {
    "vendor": ("configuration", "robot", "lx2501_3_t2d5"),
    "overlay": Path(__file__).resolve().parent / "x2tennis" / "robot" / "x2tennis",
    "hook_drop": 0.0,
  },
  "suspended": {
    "vendor": ("configuration", "robot", "x2_suspended_chest_imu"),
    "overlay": Path(__file__).resolve().parent / "x2tennis_suspended" / "robot" / "x2tennis_suspended",
    "hook_drop": 0.05,
  },
}

VENDOR_ROOT = (
  REPO_ROOT
  / "x2_references"
  / "aimdk-aarch64-artifacts"
  / "extra"
  / "x2_rl_deploy"
  / "x2_rl_deploy_mujoco"
)

VENDOR_ROBOT = VENDOR_ROOT.joinpath(*VARIANTS["base"]["vendor"])
OVERLAY_ROOT = VARIANTS["base"]["overlay"]

# Lower the suspended harness hook by this many metres when the source model has one.  The vendor
# hook hangs the robot high enough that its feet leave the floor in the bat-carry pose, which makes
# JOINT_DEFAULT read as a lift.  0.0 leaves the vendor height untouched.
HOOK_DROP_M = 0.0

# Passive joint parameters (armature, frictionloss, damping).  The vendor model sets one value for
# every joint in its default class; mjlab's converted model sets them per joint, with a 50x spread
# (wrist 0.0008, knee 0.043).  "mjlab" makes the simulated robot carry the parameters the policy was
# trained with, which is the experiment: do those parameters alone explain the sim2sim difference?
# "vendor" restores the vendor numbers.  The integrator settings are untouched either way.
PASSIVE_SOURCE = "mjlab"
PASSIVE_JSON = Path(__file__).resolve().parent / "mjlab_passive.json"

# How the held ball is attached while the harness holds it.
#   "plate" -- weld to the racket at ``FACE_SITE_POS + drop * face normal``, so the ball sits
#              where training puts it whatever pose the PD settles into.
#   "world" -- the previous behaviour: a fixed world point (``BALL_SPAWN_INIT_POS``).
# How the ball is placed in the model.
#   "harness" -- held at a fixed world point by a weld, released by the shim on the same signal as
#                the pelvis band.  The racket carries no load from the ball.
#   "plate"   -- welded to the racket at a plate-frame offset, released by the shim.
#   "free"    -- no attachment: the ball falls from the first step.
BALL_MOUNT = "harness"

# Ball centre in world coordinates for BALL_MOUNT "free" and "harness".
#
# It is one point of a settled pose, so it is derived, not chosen: `carry_probe.py` settles every
# joint against the carry target in `config/hardware/x2_tennis.yaml` with the export's own
# joint_stiffness/joint_damping, then puts the ball `BALL_HELD_GAP_M` above the bed along the bed
# normal.  Measured 2026-11-07 (+08) on this model: settled face centre
# (0.519167, -0.000330, 1.160111) m, bed normal (-0.276144, -0.053163, 0.959645), i.e. **16.33 deg
# from horizontal**, ball at the point below.  The same probe reproduces the 2026-10-27 live
# rehearsal's settled plate height to 2 mm (1.0519 against 1.0540 m) at the training carry pose, so
# the sag it models is the simulator's, not an assumption.
#
# Change the carry pose and this point is stale: re-run the probe.  It reported a 62 mm sag and a
# 0.2 deg bed-normal change for a 0.2 rad wrist_yaw edit, so the error is not small.
#
# The two measurements above live here as constants so the ball point can be DERIVED from them and
# `BALL_HELD_GAP_M`; nothing below is hand-written.  For a one-off height change, do not edit this
# file - override the gap at launch (`start_harness.sh --ball-gap-mm N`, or `X2_BALL_GAP_MM=N`),
# which bakes a private copy of the overlay for that run.
PLATE_SETTLED_M = (0.519167002, -0.000329975, 1.160111253)
BALL_BED_NORMAL = (-0.276144254, -0.053162908, 0.959644755)

# Gap between the ball's lowest point and the bed's top surface while the harness holds it, i.e.
# the drop the policy sees at release, measured along the bed normal.  0 rests the ball on the bed;
# a positive value drops it in; a NEGATIVE value starts it inside the bed, which MuJoCo resolves as
# a contact from step zero and which disturbs the hold before the release.
#
# These are defaults only.  A launch can override the gap without editing anything:
#   ./start_harness.sh --tennis --ball-gap-mm 20
# which bakes a private overlay copy under `sim_model/x2tennis_launch/`.
#
# The bed is not level in the carry pose the rehearsal holds (16.33 deg), so a ball just above it
# does not stay: `carry_probe.py --release` shows it leaving the plate in about 0.3 s.  Level the
# bed in the controller config first if the rehearsal needs the ball to sit there.
BALL_HELD_GAP_M = 0.0

# Ball centre at the start, in world coordinates: the settled plate centre, plus the radius plus
# the gap along the bed normal.  Derived so a gap edit cannot leave the point behind.
BALL_WORLD_POS = tuple(
  p + n * (tc.BALL_RADIUS + BALL_HELD_GAP_M) for p, n in zip(PLATE_SETTLED_M, BALL_BED_NORMAL)
)

BALL_GEOM = "ball_collision"


def _fmt(value: float) -> str:
  """Shortest exact decimal for an MJCF attribute."""
  return repr(float(value))


def _fmt_vec(values) -> str:
  return " ".join(_fmt(v) for v in values)


def _bed_vertex_csv() -> str:
  """The 32-gon prism from ``attach_tennis_assembly``, as inline MJCF vertices."""
  angle = np.linspace(0.0, 2.0 * np.pi, tc.BED_SEGMENTS, endpoint=False)
  vertices = np.concatenate(
    [
      np.c_[
        tc.BED_CENTER_X + tc.BED_HALF_LENGTH * np.cos(angle),
        tc.BED_HALF_WIDTH * np.sin(angle),
        np.full(tc.BED_SEGMENTS, z),
      ]
      for z in (-tc.BED_HALF_THICKNESS, tc.BED_HALF_THICKNESS)
    ]
  )
  return " ".join(repr(float(x)) for x in vertices.ravel())


def _replace_body(xml: str, name: str, replacement: str) -> str:
  """Replace the whole ``<body name="name">...</body>`` element, in place."""
  start = xml.index(f'<body name="{name}"')
  if xml.find(f'<body name="{name}"', start + 1) != -1:
    raise ValueError(f"body {name!r} appears more than once")
  start = xml.rfind("\n", 0, start) + 1  # keep the vendor indentation
  depth = 0
  for match in re.finditer(r"</?body\b[^>]*>", xml[start:]):
    if match.group(0).startswith("</"):
      depth -= 1
      if depth == 0:
        end = start + match.end()
        return xml[:start] + replacement + xml[end:]
    elif not match.group(0).endswith("/>"):
      depth += 1
  raise ValueError(f"unbalanced body {name!r}")


def _wrist_block() -> str:
  """The vendored wrist body with the hand replaced by the tennis assembly."""
  connector = (
    '                          <inertial pos="0 0 -0.02" quat="1 0 0 0" '
    f'mass="{_fmt(tc.CONNECTOR_MASS)}" '
    f'diaginertia="{_fmt_vec(tc.CONNECTOR_DIAGINERTIA)}"/>\n'
    '                          <joint name="right_wrist_roll_joint" pos="0 0 0" '
    'axis="1 0 0" range="-0.724 1.571" actuatorfrcrange="-4.8 4.8"/>\n'
    "                          <!-- tennis overlay: the white connector replaces the hand. -->\n"
    '                          <geom class="visual" type="mesh" contype="0" conaffinity="0" '
    'group="1" density="0" rgba="0.7 0.72 0.75 1" mesh="tennis_white_connector"/>\n'
  )
  clamp = (
    f'                          <body name="{tc.CLAMP_BODY}" '
    f'pos="{_fmt_vec(tc.CLAMP_POS)}" quat="{_fmt_vec(tc.CLAMP_QUAT)}">\n'
    "                            <inertial "
    f'pos="{_fmt_vec(tc.CLAMP_IPOS)}" quat="1 0 0 0" mass="{_fmt(tc.CLAMP_MASS)}" '
    f'diaginertia="{_fmt_vec(tc.CLAMP_DIAGINERTIA)}"/>\n'
    '                            <geom class="visual" type="mesh" contype="0" conaffinity="0" '
    'group="1" density="0" rgba="0.95 0.55 0.12 1" mesh="tennis_assembly_clamp_a"/>\n'
    '                            <geom class="visual" type="mesh" contype="0" conaffinity="0" '
    'group="1" density="0" rgba="0.15 0.45 0.65 1" mesh="tennis_assembly_clamp_b"/>\n'
  )
  racket = (
    f'                            <body name="{tc.RACKET_BODY}" '
    f'pos="{_fmt_vec(tc.racket_mount()[0])}" quat="{_fmt_vec(tc.racket_mount()[1])}">\n'
    "                              <inertial "
    f'pos="{_fmt_vec(tc.RACKET_IPOS)}" quat="{_fmt_vec(tc.RACKET_QUAT_INERTIAL)}" '
    f'mass="{_fmt(tc.RACKET_MASS)}" '
    f'diaginertia="{_fmt_vec(tc.RACKET_DIAGINERTIA)}"/>\n'
    '                              <geom name="tennis_racket_visual" type="mesh" '
    'contype="0" conaffinity="0" group="1" density="0" rgba="0.2 0.4 0.8 1" '
    'mesh="tennis_assembly_racket_visual"/>\n'
    f'                              <geom name="{tc.BED_GEOM}" type="mesh" '
    'mesh="string_bed_mesh" contype="1" conaffinity="1" '
    f'condim="{tc.CONTACT_CONDIM}" priority="{tc.BED_PRIORITY}" mass="0" group="3" '
    f'friction="{_fmt_vec(tc.CONTACT_FRICTION)}" '
    f'solref="{_fmt_vec(tc.BED_SOLREF)}" '
    f'solimp="{_fmt_vec(tc.BED_SOLIMP)}" rgba="0.8 0.8 0.8 0.15"/>\n'
    f'                              <site name="{tc.FACE_SITE}" '
    f'pos="{_fmt_vec(tc.FACE_SITE_POS)}" size="0.005 0.005 0.005"/>\n'
    "                            </body>\n"
    "                          </body>\n"
  )
  return (
    '                        <body name="right_wrist_roll_link">\n'
    + connector
    + clamp
    + racket
    + "                        </body>"
  )


def _ball_bake_comment(start: tuple[float, float, float]) -> str:
  """One machine-readable line naming what the ball position was derived from.

  `ball_gap_launch.py` parses it to re-bake a copy of the overlay for a different gap at launch,
  so the settled plate pose and the bed normal have exactly one source, this file.
  """
  if BALL_MOUNT not in ("free", "harness"):
    return ""
  return (
    "    <!-- tennis overlay: ball baked at gap_mm={gap:.4f} settled_plate=\"{p[0]:.6f} "
    "{p[1]:.6f} {p[2]:.6f}\" bed_normal=\"{n[0]:.6f} {n[1]:.6f} {n[2]:.6f}\" radius={r:.6f} "
    "pos=\"{s[0]:.6f} {s[1]:.6f} {s[2]:.6f}\" -->\n"
  ).format(
    gap=BALL_HELD_GAP_M * 1000.0,
    p=PLATE_SETTLED_M,
    n=BALL_BED_NORMAL,
    r=tc.BALL_RADIUS,
    s=start,
  )


def _ball_plate_offset() -> tuple[float, float, float]:
  """Ball centre in the plate frame: the bed surface plus the held gap plus the radius.

  The gap is measured from the ball's lowest point to the bed, so this puts the held ball exactly
  ``BALL_HELD_GAP_M`` above the plate.  ``tennis_constants.py`` builds the trained spawn as
  ``face + (radius + clearance + drop) * normal`` with ``drop`` 0.20 m; the rehearsal deliberately
  releases from much closer.
  """
  return (
    tc.FACE_SITE_POS[0],
    tc.FACE_SITE_POS[1],
    tc.FACE_SITE_POS[2] + tc.BALL_RADIUS + BALL_HELD_GAP_M,
  )


def _ball_block(pos: tuple[float, float, float] | None = None) -> str:
  if pos is not None:
    start = pos
  elif BALL_MOUNT in ("free", "harness"):
    start = BALL_WORLD_POS
  else:
    start = tc.BALL_SPAWN_INIT_POS
  return (
    "    <!-- tennis overlay: free ball, mounted on the plate while the harness holds it. -->\n"
    + _ball_bake_comment(start)
    + f'    <body name="ball" pos="{_fmt_vec(start)}" quat="1 0 0 0">\n'
    '      <freejoint name="ball_free"/>\n'
    '      <inertial pos="0 0 0" quat="1 0 0 0" '
    f'mass="{_fmt(tc.BALL_MASS)}" diaginertia="{_fmt_vec(tc.BALL_DIAGINERTIA)}"/>\n'
    f'      <geom name="{BALL_GEOM}" type="sphere" size="{_fmt(tc.BALL_RADIUS)}" '
    'mass="0" contype="1" conaffinity="1" '
    f'condim="{tc.CONTACT_CONDIM}" friction="{_fmt_vec(tc.CONTACT_FRICTION)}" '
    f'solref="{_fmt_vec(tc.BALL_SOLREF)}" rgba="{_fmt_vec(tc.BALL_RGBA)}"/>\n'
    "    </body>\n"
  )


def _hold_block() -> str:
  """Weld the ball until the harness release, or nothing when the ball is free.

  The ball must wait at its spawn pose, not fall at t=0: the controller needs several seconds to
  reach JOINT_DEFAULT and engage, and a free ball is on the floor long before that.  The band and
  the ball therefore release together, on the same signal, in bandhook.c.

  Welding to the *racket* rather than to the world is what keeps the ball where training puts it.
  The training spawn is ``BALL_SPAWN_LOCAL_POS + drop * face normal`` measured from the plate at
  the kinematic carry pose, but this stack reaches the hold through a PD sag, so a world point
  that is correct for the kinematic pose is wrong by the sag (measured once: 0.354 m above the
  plate and 0.10 m off centre instead of 0.20 m centred).  A racket-relative weld is invariant to
  that: the ball hangs exactly ``drop`` above the plate centre, in the plate frame, whatever pose
  the arm settles into.  It also makes the offset independent of the joint-limit table.
  """
  offset = _ball_plate_offset()
  if BALL_MOUNT == "free":
    # No constraint at all: the ball starts at BALL_WORLD_POS and is subject to gravity from the
    # first step.  bandhook.c leaves its equality index at -1 when the weld is absent, so the shim
    # keeps working and only the band release applies.
    return ""
  if BALL_MOUNT == "harness":
    return (
      "  <!-- tennis overlay: the ball is harnessed to the world until the band release. -->\n"
      "  <equality>\n"
      '    <weld name="ball_hold" body1="ball" solref="0.002 1"/>\n'
      "  </equality>\n"
    )
  return (
    "  <!-- tennis overlay: the ball rides the plate until the harness release. -->\n"
    "  <equality>\n"
    # relpose is ``body2``'s pose in ``body1``'s frame, so body1 is the racket: this keeps the
    # ball at racket + offset.  With the two swapped the racket is forced to ball + offset and the
    # ball is pulled to the wrong side of the body.
    '    <weld name="ball_hold" body1="tennis_racket" body2="ball" '
    f'relpose="{_fmt_vec(offset)} 1 0 0 0" solref="0.002 1"/>\n'
    "  </equality>\n"
  )


def _build_x2_xml(vendor_xml: str) -> str:
  xml = vendor_xml

  meshes = (
    '    <!-- tennis overlay: meshdir="../meshes" prefixes these paths, so the\n'
    '         "../tennis_meshes/" prefix lands on the sibling tennis_meshes symlink. -->\n'
    '    <mesh name="tennis_white_connector" file="../tennis_meshes/right_hand_connector.stl"/>\n'
    '    <mesh name="tennis_assembly_clamp_a" file="../tennis_meshes/clamp_a.stl" '
    'scale="0.001 0.001 0.001"/>\n'
    '    <mesh name="tennis_assembly_clamp_b" file="../tennis_meshes/clamp_b.stl" '
    'scale="0.001 0.001 0.001"/>\n'
    '    <mesh name="tennis_assembly_racket_visual" '
    'file="../tennis_meshes/racket_visual.stl"/>\n'
    '    <mesh name="string_bed_mesh" vertex="' + _bed_vertex_csv() + '"/>\n'
  )
  if xml.count("  </asset>") != 1:
    raise ValueError("expected exactly one </asset>")
  xml = xml.replace("  </asset>", meshes + "  </asset>")

  pelvis = '<body name="pelvis" pos="0 0 0.68" euler="0 0 0" childclass="x2">'
  if xml.count(pelvis) != 1:
    raise ValueError("expected exactly one vendor pelvis body")
  xml = xml.replace(
    pelvis,
    "<!-- tennis overlay: bat-carry reset height (BAT_CARRY_BASE_HEIGHT). -->\n"
    '    <body name="pelvis" '
    f'pos="0 0 {_fmt(tc.BAT_CARRY_BASE_HEIGHT)}" euler="0 0 0" childclass="x2">',
  )

  xml = _replace_body(xml, tc.WRIST_BODY, _wrist_block())

  if xml.count("  </worldbody>") != 1:
    raise ValueError("expected exactly one </worldbody>")
  xml = xml.replace("  </worldbody>", _ball_block() + "  </worldbody>")

  if xml.count("</mujoco>") != 1:
    raise ValueError("expected exactly one </mujoco>")
  xml = xml.replace("</mujoco>", _hold_block() + "</mujoco>")

  if PASSIVE_SOURCE == "mjlab":
    xml, applied = _apply_passive(xml, json.loads(PASSIVE_JSON.read_text()))
    if applied != len(json.loads(PASSIVE_JSON.read_text())):
      raise ValueError(f"passive table has {len(json.loads(PASSIVE_JSON.read_text()))} joints, "
                       f"only {applied} were found in the model")
  return xml


def _apply_passive(xml: str, table: dict) -> tuple[str, int]:
  """Write armature/frictionloss/damping onto each named joint, overriding the default class."""
  count = 0

  def repl(match: re.Match) -> str:
    nonlocal count
    name = match.group("name")
    if name not in table:
      return match.group(0)
    count += 1
    p = table[name]
    # Some vendor models already set these per joint; drop theirs before writing ours, or MuJoCo
    # rejects the duplicated attribute.
    rest = re.sub(r'\s(?:armature|frictionloss|damping)="[^"]*"', '', match.group("rest"))
    return (f'<joint name="{name}"{rest} armature="{_fmt(p["armature"])}"'
            f' frictionloss="{_fmt(p["frictionloss"])}" damping="{_fmt(p["damping"])}"/>')

  xml = re.sub(r'<joint name="(?P<name>[^"]+)"(?P<rest>[^/>]*)/>', repl, xml)
  return xml, count


def _build_nominal_yaml(vendor_yaml: str) -> str:
  document = yaml.safe_load(vendor_yaml)
  frames = document["actual"]["active_joint_name"]
  names = [name for frame in frames for name in frame]
  unknown = sorted(set(names) - set(tc.BAT_CARRY_POSE))
  missing = sorted(set(tc.BAT_CARRY_POSE) - set(names))
  if unknown or missing:
    raise ValueError(f"joint table mismatch: unknown={unknown} missing={missing}")

  lines = [
    "  nominal_configuration:",
    "    # tennis overlay: BAT_CARRY_POSE from mjlab tennis_constants.py.",
    "    [",
  ]
  offset = 0
  for frame in frames:
    values = [tc.BAT_CARRY_POSE[name] for name in names[offset : offset + len(frame)]]
    offset += len(frame)
    lines.append("      [ " + ", ".join(_fmt(v) for v in values) + " ],")
  lines.append("    ]")
  block = "\n".join(lines) + "\n"

  marker = "  nominal_configuration:\n"
  start = vendor_yaml.index(marker)
  if vendor_yaml.find(marker, start + 1) != -1:
    raise ValueError("expected exactly one nominal_configuration block")
  return vendor_yaml[:start] + block


def _symlink(link: Path, target: Path) -> None:
  """Point ``link`` at ``target`` with a relative link, refreshed every build."""
  if link.is_symlink() or link.exists():
    if link.is_dir() and not link.is_symlink():
      raise ValueError(f"{link} is a real directory; refusing to replace it")
    link.unlink()
  relative = Path(os.path.relpath(target, link.parent))
  link.symlink_to(relative)
  if not link.exists():
    raise FileNotFoundError(f"broken symlink: {link} -> {relative}")


def _validate(x2_path: Path) -> None:
  model = mujoco.MjModel.from_xml_path(str(x2_path.parent / "scene.xml"))
  if (model.nq, model.nv, model.nu) != (45, 43, 31):
    raise AssertionError(
      f"nq/nv/nu = {model.nq}/{model.nv}/{model.nu}, expected 45/43/31"
    )
  if abs(model.opt.timestep - 0.001) > 0.0:
    raise AssertionError(f"timestep {model.opt.timestep}, expected 0.001")
  body_names = {model.body(i).name for i in range(model.nbody)}
  for name in (tc.CLAMP_BODY, tc.RACKET_BODY, "ball"):
    if name not in body_names:
      raise AssertionError(f"missing body {name}")
  if model.site(tc.FACE_SITE).id < 0:
    raise AssertionError(f"missing site {tc.FACE_SITE}")

  wrist = model.body(tc.WRIST_BODY).id
  if model.body_geomnum[wrist] != 1 or abs(model.body_mass[wrist] - 0.08) > 1e-12:
    raise AssertionError(
      f"wrist body has {model.body_geomnum[wrist]} geoms, "
      f"mass {model.body_mass[wrist]}, expected 1 geom and 0.08 kg"
    )

  bed = model.geom(tc.BED_GEOM).id
  np.testing.assert_allclose(model.geom_friction[bed], tc.CONTACT_FRICTION, atol=0)
  np.testing.assert_allclose(model.geom_solref[bed], tc.BED_SOLREF, atol=0)
  np.testing.assert_allclose(model.geom_solimp[bed], tc.BED_SOLIMP, atol=0)
  if model.geom_condim[bed] != tc.CONTACT_CONDIM:
    raise AssertionError(f"bed condim {model.geom_condim[bed]}")
  if model.geom_priority[bed] != tc.BED_PRIORITY:
    raise AssertionError(f"bed priority {model.geom_priority[bed]}")

  ball_joint = model.joint("ball_free").id
  ball_dofadr = int(model.jnt_dofadr[ball_joint])
  ball_nv = model.nv - ball_dofadr
  if int(model.jnt_qposadr[ball_joint]) != 38 or ball_nv != 6:
    raise AssertionError(
      f"ball_free qposadr {model.jnt_qposadr[ball_joint]}, nv {ball_nv}; "
      "expected the last 7-qpos free joint"
    )
  np.testing.assert_allclose(model.body_ipos[model.body("ball").id], 0.0, atol=0)
  if BALL_MOUNT == "plate":
    eq = model.eq("ball_hold").id
    np.testing.assert_allclose(model.eq_data[eq][3:6], _ball_plate_offset(), atol=0)

  data = mujoco.MjData(model)
  # The vendor simulator applies nominal_configuration after mj_makeData; mirror
  # that here so the FK probe sees the pose the sim actually starts in.
  for name, value in tc.BAT_CARRY_POSE.items():
    data.qpos[int(model.jnt_qposadr[model.joint(name).id])] = value
  mujoco.mj_forward(model, data)
  face = model.site(tc.FACE_SITE).id
  face_pos = data.site_xpos[face]
  face_normal = data.site_xmat[face].reshape(3, 3)[:, 2]
  bed_reference = np.asarray(tc.BALL_SPAWN_LOCAL_POS) - np.asarray(
    tc.BALL_SPAWN_FACE_NORMAL
  ) * (tc.BALL_RADIUS + tc.BALL_SPAWN_CLEARANCE)
  np.testing.assert_allclose(face_pos, bed_reference, atol=1e-6)
  tilt = np.asarray(tc.bed_tilt(), dtype=float)
  if np.allclose(tilt, (0.0, 0.0, 1.0)):
    np.testing.assert_allclose(face_normal, tc.BALL_SPAWN_FACE_NORMAL, atol=1e-6)
  else:
    # A baked mount tilt: the site normal at the carry pose is the nominal normal rotated
    # into the world, so its components differ in this frame. Check the angle instead, which
    # is frame-free, and say so in the build log.
    got = float(np.degrees(np.arccos(np.clip(face_normal @ tc.BALL_SPAWN_FACE_NORMAL, -1.0, 1.0))))
    want = float(np.degrees(np.arccos(np.clip(tilt[2], -1.0, 1.0))))
    np.testing.assert_allclose(got, want, atol=1e-3)
    print(
      f"  mount tilt baked: bed normal {got:.4f} deg from the nominal one at the carry pose; "
      f"face centre held to {np.abs(face_pos - bed_reference).max() * 1e6:.3f} um"
    )

  if BALL_MOUNT in ("free", "harness"):
    np.testing.assert_allclose(model.qpos0[38:41], BALL_WORLD_POS, atol=0)
  if BALL_MOUNT == "free":
    if any((model.eq(i).name or "") == "ball_hold" for i in range(model.neq)):
      raise AssertionError("BALL_MOUNT is 'free' but the model still carries a ball_hold weld")
    print(f"  ball free at {np.array2string(model.qpos0[38:41], precision=6)} m (no attachment)")
  if BALL_MOUNT == "harness":
    welds = [i for i in range(model.neq) if (model.eq(i).name or "") == "ball_hold"]
    if len(welds) != 1:
      raise AssertionError(f"BALL_MOUNT is 'harness' but found {len(welds)} ball_hold welds")
    w = welds[0]
    # With only body1 given, MuJoCo targets the world body (id 0).  Anything else means the ball is
    # attached to the robot and the racket is loaded by its weight.
    if int(model.eq_obj2id[w]) != 0:
      raise AssertionError(
        f"the ball harness weld targets body {int(model.eq_obj2id[w])}, expected the world"
      )
    print(f"  ball harnessed at {np.array2string(model.qpos0[38:41], precision=6)} m, "
          f"weld released with the band")

  if BALL_MOUNT == "plate":
    # The held ball must sit on the plate in the *simulator's* start pose (the carry pose, which
    # the vendor applies as nominal_configuration), not at a fixed world point.
    rel_world = model.qpos0[38:41] - face_pos
    rel_plate = data.site_xmat[face].reshape(3, 3).T @ rel_world
    expect = tc.BALL_RADIUS + BALL_HELD_GAP_M
    np.testing.assert_allclose(rel_plate, [0.0, 0.0, expect], atol=1e-9)
    print(f"  held ball on the plate: {np.array2string(rel_plate, precision=9)} m (plate frame), "
          f"gap {BALL_HELD_GAP_M * 1000:.1f} mm")

  foot_lows = [
    data.geom_xpos[gid, 2] - model.geom_size[gid, 0]
    for gid in range(model.ngeom)
    if model.body(model.geom_bodyid[gid]).name.endswith("ankle_roll_link")
    and model.geom_type[gid] == mujoco.mjtGeom.mjGEOM_SPHERE
    and (model.geom_contype[gid] or model.geom_conaffinity[gid])
  ]
  if not foot_lows:
    raise AssertionError("no foot collision spheres found")
  np.testing.assert_allclose(min(foot_lows), tc.BAT_CARRY_GROUND_CLEARANCE, atol=1e-6)

  print(f"compiled {x2_path.parent / 'scene.xml'}")
  print(f"  nq={model.nq} nv={model.nv} nu={model.nu} timestep={model.opt.timestep}")
  print("  bodies: " + ", ".join(model.body(i).name for i in range(model.nbody)))
  print(f"  face_center at {np.array2string(face_pos, precision=9)}")
  print(f"  face normal {np.array2string(face_normal, precision=9)}")
  print(
    f"  ball qpos0 {np.array2string(model.qpos0[38:45], precision=9)} "
    f"(mass {model.body_mass[model.body('ball').id]:.4f} kg)"
  )
  print(f"  lowest foot point {min(foot_lows):.6f} m above z=0")
  print(
    f"  bed friction {model.geom_friction[bed]} solref {model.geom_solref[bed]} "
    f"solimp {model.geom_solimp[bed]} condim {model.geom_condim[bed]} "
    f"priority {model.geom_priority[bed]}"
  )


def _place_ball_on_plate(x2_path: Path) -> None:
  """Rewrite the ball's start position so the plate weld holds at the simulator's start pose.

  The weld carries an explicit relpose, so the constraint itself is pose independent.  The ball's
  *free-joint* start value still has to agree with it at t=0, otherwise the first step yanks the
  ball into place.  The simulator applies ``BAT_CARRY_POSE`` as ``nominal_configuration``, so that
  is the pose this reads.
  """
  model = mujoco.MjModel.from_xml_path(str(x2_path.parent / "scene.xml"))
  data = mujoco.MjData(model)
  for name, value in tc.BAT_CARRY_POSE.items():
    data.qpos[int(model.jnt_qposadr[model.joint(name).id])] = value
  mujoco.mj_forward(model, data)
  racket = model.body("tennis_racket").id
  offset = np.array(_ball_plate_offset())
  target = data.xpos[racket] + data.xmat[racket].reshape(3, 3) @ offset

  # The weld constrains rotation too, so the ball must start with the racket's orientation.  With
  # the identity quat the first steps spin the ball to satisfy the constraint and throw its centre
  # by ~0.5 m before converging; a sphere cannot tell the difference afterwards.
  quat = np.asarray(data.xquat[racket], dtype=float)

  text = x2_path.read_text()
  pattern = re.compile(r'<body name="ball" pos="[^"]+" quat="[^"]+">')
  if len(pattern.findall(text)) != 1:
    raise AssertionError("expected exactly one ball body pose to rewrite")
  replacement = f'<body name="ball" pos="{_fmt_vec(target)}" quat="{_fmt_vec(quat)}">'
  x2_path.write_text(pattern.sub(replacement, text))


def build() -> None:
  vendor_xml = (VENDOR_ROBOT / "model_info" / "x2.xml").read_text()
  vendor_yaml = (VENDOR_ROBOT / "model_info" / "default.yaml").read_text()

  model_info = OVERLAY_ROOT / "model_info"
  simulator = OVERLAY_ROOT / "simulator"
  model_info.mkdir(parents=True, exist_ok=True)
  simulator.mkdir(parents=True, exist_ok=True)

  _symlink(OVERLAY_ROOT / "meshes", VENDOR_ROBOT / "meshes")
  _symlink(OVERLAY_ROOT / "tennis_meshes", tc.TENNIS_MESH_DIR)

  # Unchanged vendor files, except the harness hook height when the caller lowers it.
  scene = (VENDOR_ROBOT / "model_info/scene.xml").read_text()
  if HOOK_DROP_M:
    hook = 'pos="0 0 1.41"'
    if scene.count(hook) != 1:
      raise ValueError("expected exactly one band hook position to lower")
    scene = scene.replace(hook, f'pos="0 0 {1.41 - HOOK_DROP_M:.4f}"')
  (OVERLAY_ROOT / "model_info/scene.xml").write_text(scene)
  (OVERLAY_ROOT / "simulator/default.yaml").write_bytes(
    (VENDOR_ROBOT / "simulator/default.yaml").read_bytes()
  )

  # Documented tennis edits.
  (model_info / "x2.xml").write_text(_build_x2_xml(vendor_xml))
  (model_info / "default.yaml").write_text(_build_nominal_yaml(vendor_yaml))

  # The simulator writes this next to the config it loads; keep the
  # regenerated overlay free of run artifacts.
  for stale in (simulator / "default.yaml.dump", model_info / "default.yaml.dump"):
    if stale.exists():
      stale.unlink()

  if BALL_MOUNT == "plate":
    _place_ball_on_plate(model_info / "x2.xml")

  _validate(model_info / "x2.xml")


def build_variant(name: str) -> None:
  """Build one overlay, with the vendor model and hook drop that belong to it."""
  global VENDOR_ROBOT, OVERLAY_ROOT, HOOK_DROP_M
  variant = VARIANTS[name]
  VENDOR_ROBOT = VENDOR_ROOT.joinpath(*variant["vendor"])
  OVERLAY_ROOT = variant["overlay"]
  HOOK_DROP_M = variant["hook_drop"]
  print(f"=== {name}: {VENDOR_ROBOT.name} -> {OVERLAY_ROOT.relative_to(Path(__file__).parent)}")
  build()
  print(f"    {(OVERLAY_ROOT / 'model_info' / 'x2.xml').resolve()}")


def main() -> None:
  global PASSIVE_SOURCE
  ap = argparse.ArgumentParser(description="Build the X2 tennis overlay model(s).")
  ap.add_argument("--variant", choices=(*VARIANTS, "all"), default="all",
                  help="which overlay to rebuild (default: all)")
  ap.add_argument("--passive", choices=("mjlab", "vendor"), default=PASSIVE_SOURCE,
                  help="joint armature/frictionloss source (default: mjlab, i.e. what the policy "
                       "trained with; vendor restores the vendor default class)")
  args = ap.parse_args()
  PASSIVE_SOURCE = args.passive
  print(f"passive joint parameters: {PASSIVE_SOURCE}")
  names = list(VARIANTS) if args.variant == "all" else [args.variant]
  for name in names:
    build_variant(name)


if __name__ == "__main__":
  import argparse
  main()
