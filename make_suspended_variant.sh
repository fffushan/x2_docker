#!/usr/bin/env bash
#
# make_suspended_variant.sh — create an X2 robot variant that hangs from a shoulder harness.
#
# Why: the SDK's simulator starts the robot with no controller, so it collapses onto the floor
# within a couple of seconds (measured: pelvis z = 0.076 m after 6 s). This script creates a
# robot configuration, next to the vendor's `lx2501_3_t2d5`, whose scene adds two elastic bands
# - the MJCF equivalent of unitree_mujoco's elastic band, which that project implements in C++
# and we cannot hook in a prebuilt binary.
#
# Two bands, not one: a single band at the pelvis leaves the waist and the torso to flop, which
# rolls the robot over. The bands attach to two sites on the *torso* (rigid, so the upper body
# is held square) spread laterally like a crane's sling, so roll is constrained and everything
# below the waist simply dangles.
#
# The hook (a mocap body) is set here, not at runtime: this build of the MuJoCo GUI does not
# respond to synthetic mouse drags, so the height is simply a parameter of the variant. The
# default places the robot with its soles on the floor and its legs almost straight - close to
# the vendor's own stand pose, which is the easiest thing to hand to a controller. Measured
# settled pelvis heights, and the pose they mean:
#
#     hook 1.415  -> pelvis 0.6747   soles just touching, legs straight
#     hook 1.410  -> pelvis ~0.672   vendor stand pose is 0.6706
#     hook 1.375  -> pelvis 0.6498   knees bent about 24 mm (a little more crouch)
#
# Sizing (robot mass 41.966 kg -> 411.7 N, so 205.9 N per band):
#     per-band stretch = 205.9 / stiffness   (0.103 m at 2000 N/m)
#     hook z           = attachment z at the target hang height + deadband + stretch
# At the default hook height the soles also rest on the floor, so the hang height is set by the
# band and sole geometry rather than by the weight: the three rows above were re-measured after
# the fidelity edits below and did not move.
#
# The generated model keeps the vendor HAL interface but matches mjlab's nominal
# pelvis inertial, per-joint armature/frictionloss, contacts and effort limits.
# These are training-model assumptions, not proof of the physical robot's parameters.
# Integration settings deliberately remain vendor-default for the first physics A/B;
# changing timestep/integrator at the same time would confound that comparison.
# The harness is only scaffolding for the start. SETUP.md section 5b documents the
# differences; analysis/tools/dump_model_facts.py can inspect the compiled result.
#
# Usage:
#   ./make_suspended_variant.sh                    # create (refuses to clobber)
#   ./make_suspended_variant.sh --force            # recreate
#   ./make_suspended_variant.sh --force --hook-z 1.50 --stiffness 1500
#
set -euo pipefail

SIM_CONFIG="${X2_SIM_CONFIG:-$HOME/projects/x2_references/aimdk-aarch64-artifacts/extra/x2_rl_deploy/x2_rl_deploy_mujoco/configuration/robot}"
SOURCE_ROBOT="${X2_SOURCE_ROBOT:-lx2501_3_t2d5}"
VARIANT="${X2_VARIANT:-x2_suspended}"

HOOK_Z=1.41
STIFFNESS=2000
DAMPING=200
DEADBAND=0.30
ATTACH_Y=0.15
ATTACH_Z=0.20
FORCE=0

while [ "$#" -gt 0 ]; do
  case "$1" in
    --hook-z)    HOOK_Z="${2:?}"; shift 2 ;;
    --stiffness) STIFFNESS="${2:?}"; shift 2 ;;
    --damping)   DAMPING="${2:?}"; shift 2 ;;
    --deadband)  DEADBAND="${2:?}"; shift 2 ;;
    --attach-y)  ATTACH_Y="${2:?}"; shift 2 ;;
    --attach-z)  ATTACH_Z="${2:?}"; shift 2 ;;
    --force)     FORCE=1; shift ;;
    -h|--help)   sed -n '2,32p' "$0" | sed 's/^# \{0,1\}//'; exit 0 ;;
    *) echo "unknown argument: $1" >&2; exit 1 ;;
  esac
done

SRC="$SIM_CONFIG/$SOURCE_ROBOT"
DST="$SIM_CONFIG/$VARIANT"

[ -d "$SRC/model_info" ] || { echo "error: source robot not found: $SRC" >&2; exit 1; }
if [ -e "$DST" ] && [ "$FORCE" != 1 ]; then
  echo "error: $DST already exists (use --force to recreate)" >&2
  exit 1
fi

rm -rf "$DST"
mkdir -p "$DST/model_info" "$DST/simulator"
cp "$SRC/model_info/default.yaml" "$DST/model_info/default.yaml"
cp "$SRC/simulator/default.yaml"  "$DST/simulator/default.yaml"
# scene.xml needs a sibling `meshes` because x2.xml declares meshdir="../meshes"
ln -s "../$SOURCE_ROBOT/meshes" "$DST/meshes"

# The robot model is the vendor's, with the sim2sim fidelity edits below and two attachment
# sites added to torso_link (this copy is ours; the vendor's x2.xml is untouched).
python3 - "$SRC/model_info/x2.xml" "$DST/model_info/x2.xml" "$ATTACH_Y" "$ATTACH_Z" <<'PY'
import pathlib, re, sys

src, dst, attach_y, attach_z = sys.argv[1], sys.argv[2], float(sys.argv[3]), float(sys.argv[4])
text = pathlib.Path(src).read_text()
report = []

# ------------------------------------------------------------------ sim2sim fidelity edits ---
# The policy was trained on mjlab's model for this robot
# (src/mjlab/asset_zoo/robots/agibot_x2/{xmls/x2_ultra.xml,x2_constants.py}), not on the vendor
# simulator's. The two models come from the same URDF and generator, so the differences are
# narrow -- but each one is outside the training distribution, which is what a marginal tracking
# policy cares about. Verify with: analysis/tools/dump_model_facts.py --training  vs  --xml <this scene>.

# 1. Pelvis inertial. The vendor xml gives the pelvis no <inertial>, so MuJoCo derives it from
#    the collision mesh: 5.0318 kg against training's 3.52349 kg, and 43.475 kg against 41.966 kg
#    for the robot. Copy the URDF-derived values training uses verbatim.
PELVIS = ('<inertial pos="-0.001209 -2.3e-05 -0.002011" '
          'fullinertia="0.0126 0.007924 0.012417 0 0.000163 -5e-06" mass="3.52349"/>')
needle = '<light name="tracking"'
if needle not in text:
  raise SystemExit("could not find the pelvis light in x2.xml")
text = text.replace(needle, PELVIS + "\n      " + needle, 1)
report.append("pelvis inertial: 5.0318 kg (mesh) -> 3.52349 kg (training)")

# 2. Nominal joint armature and dry friction from mjlab x2_constants.py,
#    X2_ACTUATOR_GROUPS. Waist yaw has its own vendor-derived armature, not the
#    PFP-96 hip/knee value. Friction follows joint role, not merely torque class.
#    Explicit per-joint values prevent the XML default frictionloss=0.3 from
#    leaking onto the waist, arms, wrists and head. No PD gains are changed here.
JOINT_PHYSICS = (
  (r'(left|right)_(hip_pitch|hip_roll|hip_yaw|knee)_joint', '0.043260297613610395', '0.30'),
  (r'waist_yaw_joint', '0.01017752', '0.15'),
  (r'waist_(pitch|roll)_joint', '0.012237449992085182', '0.15'),
  (r'(left|right)_ankle_(pitch|roll)_joint', '0.004951237952174801', '0.30'),
  (r'(left|right)_shoulder_(pitch|roll)_joint', '0.004951237952174801', '0.12'),
  (r'(left|right)_(shoulder_yaw|elbow|wrist_yaw)_joint', '0.004951237952174801', '0.08'),
  (r'(left|right)_wrist_(pitch|roll)_joint', '0.0008091530020319998', '0.04'),
  (r'head_yaw_joint', '0.000387372336', '0.02'),
  (r'head_pitch_joint', '0.00020225638399999998', '0.01'),
)
configured = []

def set_joint_physics(m):
  name = m.group(1)
  matches = [(arm, friction) for pattern, arm, friction in JOINT_PHYSICS
             if re.fullmatch(pattern, name)]
  if len(matches) != 1:
    raise SystemExit(f"expected one physics group for joint {name}, got {matches}")
  armature, friction = matches[0]
  configured.append(name)
  # Replace explicit source values too, rather than emitting duplicate attributes.
  base = re.sub(r'\s+(?:armature|frictionloss)="[^"]*"', '', m.group(0)[:-2])
  return f'{base} armature="{armature}" frictionloss="{friction}"/>'

text = re.sub(r'<joint name="([^"]+)"([^>]*)/>', set_joint_physics, text)
if len(configured) != 31 or len(set(configured)) != 31:
  raise SystemExit(f"expected physics on 31 unique joints, got {configured}")
report.append("armature/frictionloss: matched nominal mjlab values on all 31 joints; "
              "waist-yaw armature 0.01017752, per-role dry friction")
report.append("integration: vendor timestep/integrator preserved for a separate A/B")

# 3. Contacts, following mjlab's CollisionCfg for this robot. The pelvis and head hulls overlap
#    their neighbours in most frames of the reference motion (head pitch 1-5 mm deep in every
#    frame), so training keeps them out of collision; the 12 spheres of each foot get condim 3,
#    sliding friction 0.6 and priority 1; every other hull keeps colliding but is condim 1, i.e.
#    frictionless. Ours had condim 3 and friction 1.0 on everything, including the pelvis hull.
EXCLUDED = {'pelvis', 'head_yaw_link', 'head_pitch_link'}
lines, feet, disabled, relit, bodies, in_comment = text.split("\n"), 0, 0, 0, [], False

for i, line in enumerate(lines):
  stripped = line.strip()
  if in_comment:
    in_comment = '-->' not in stripped
    continue
  if '<!--' in stripped:
    in_comment = '-->' not in stripped
    continue
  if stripped.startswith('<body '):
    bodies.append(re.search(r'name="([^"]+)"', stripped).group(1))
  elif stripped.startswith('</body>'):
    bodies.pop()
  elif 'class="collision"' in stripped and '<default' not in stripped:
    if not stripped.endswith('/>'):
      raise SystemExit(f"unexpected collision geom text: {stripped}")
    if bodies[-1] in EXCLUDED:
      attrs, disabled = 'contype="0" conaffinity="0"', disabled + 1
    elif 'type="sphere"' in stripped:
      attrs, feet = 'friction="0.6 0.005 0.0001" priority="1"', feet + 1
    else:
      attrs, relit = 'condim="1"', relit + 1
    lines[i] = line.rstrip()[:-2] + " " + attrs + "/>"

if bodies or (feet, disabled, relit) != (24, 2, 23):
  raise SystemExit(f"unexpected collision geoms: feet={feet} disabled={disabled} hulls={relit} bodies={bodies}")
text = "\n".join(lines)
report.append("contacts: 2 hulls off, 24 foot spheres condim 3 / friction 0.6 / priority 1, "
              "23 hulls condim 1")

# 4. Motor torque limits. Training clamps each actuator at the joint's effort limit, which this
#    xml already states as actuatorfrcrange on the joint -- but the motor under-cuts it: 118 Nm
#    instead of 120 for the legs and waist yaw, 2.2 instead of 4.8 for the wrist pitch/roll
#    motors. Take the joint's own value as the authority so the two can never drift apart.
limits = dict(re.findall(r'<joint name="([^"]+)"[^>]*actuatorfrcrange="([^"]+)"', text))
motors = []

def set_ctrlrange(m):
  name = re.search(r'name="motor_([^"]+)"', m.group(0)).group(1)
  limit = limits.get(name)
  if limit is None or limit == m.group(2):
    return m.group(0)
  motors.append((name, m.group(2), limit))
  return f'{m.group(1)}ctrlrange="{limit}"/>'

text = re.sub(r'(<motor class="x2" name="motor_[^"]+" joint="[^"]+" )ctrlrange="([^"]+)"/>', set_ctrlrange, text)
if len(motors) != 13:
  raise SystemExit(f"expected 13 motor limits to change, got {len(motors)}: {motors}")
report.append(f"motor ctrlrange: 13 joints raised to the joint effort limit "
              f"({', '.join(f'{n}: {old} -> {new}' for n, old, new in motors) })")

# ------------------------------------------------------------------------- harness fittings ---
needle = '<body name="torso_link">'
if needle not in text:
  raise SystemExit("could not find torso_link in x2.xml")
indent = " " * 12
sites = (
  f'{indent}<site name="band_left" pos="0 {attach_y} {attach_z}" size="0.01" rgba="1 0.35 0 1" group="4"/>\n'
  f'{indent}<site name="band_right" pos="0 -{attach_y} {attach_z}" size="0.01" rgba="1 0.35 0 1" group="4"/>\n'
)
text = text.replace(needle, needle + "\n" + sites, 1)
report.append(f"band sites on torso_link at (0, +-{attach_y}, {attach_z})")

pathlib.Path(dst).write_text(text)
for line in report:
  print(f"  {line}")
PY

cat > "$DST/model_info/scene.xml" <<EOF
<mujoco model="zhiyuan scene">
  <include file="x2.xml"/>

  <statistic center="0 0 1.0" extent="2.6"/>

  <visual>
    <headlight diffuse="0.5 0.5 0.5" ambient="0.2 0.2 0.2" specular="0.9 0.9 0.9"/>
    <rgba haze="0.15 0.25 0.35 1"/>
    <global azimuth="200" elevation="-20"/>
  </visual>

  <asset>
    <texture type="skybox" builtin="gradient" rgb1="0.3 0.5 0.7" rgb2="0 0 0" width="512" height="3072"/>
    <texture type="2d" name="groundplane" builtin="checker" mark="edge" rgb1="0.3 0.52 0.63" rgb2="0.3 0.52 0.63" markrgb="1 1 1" width="300" height="300"/>
    <material name="groundplane" texture="groundplane" texuniform="true" texrepeat="5 5" reflectance="0.2"/>
  </asset>

  <worldbody>
    <geom name="floor" size="0 0 0.05" type="plane" material="groundplane"/>

    <!-- Fixed visual hook for the harness. The preload shim releases the harness by
         zeroing both tendons' stiffness and damping; it never moves this body. -->
    <body name="elastic_band_hook" mocap="true" pos="0 0 ${HOOK_Z}">
      <geom name="band_hook_geom" type="sphere" size="0.025" rgba="1 0.35 0 1"
            contype="0" conaffinity="0" group="1"/>
      <site name="band_hook_site" pos="0 0 0" size="0.012" rgba="1 0.35 0 1"/>
    </body>
  </worldbody>

  <tendon>
    <!-- Two one-sided springs acting as the sling: no force while a band is shorter than
         ${DEADBAND} m, pulling once stretched past it, so a band can never push. -->
    <spatial name="band_left" width="0.006" rgba="1 0.35 0 1"
             stiffness="${STIFFNESS}" damping="${DAMPING}"
             springlength="0 ${DEADBAND}" limited="false">
      <site site="band_hook_site"/>
      <site site="band_left"/>
    </spatial>
    <spatial name="band_right" width="0.006" rgba="1 0.35 0 1"
             stiffness="${STIFFNESS}" damping="${DAMPING}"
             springlength="0 ${DEADBAND}" limited="false">
      <site site="band_hook_site"/>
      <site site="band_right"/>
    </spatial>
  </tendon>
</mujoco>
EOF

echo "created $DST"
echo "  bands: 2 x stiffness ${STIFFNESS} N/m, damping ${DAMPING} N*s/m, deadband ${DEADBAND} m"
echo "  hook:  z=${HOOK_Z} m, attachments on torso_link at (0, +-${ATTACH_Y}, ${ATTACH_Z})"
echo
echo "select it in the simulator: second menu entry, or make it sticky with"
echo "  echo $VARIANT > .../x2_rl_deploy_mujoco/bin/sim_robot_name_cache.txt"
