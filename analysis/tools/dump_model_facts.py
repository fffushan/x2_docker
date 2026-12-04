#!/usr/bin/env python3
"""dump_model_facts.py — dump and diff the physical facts of MuJoCo models.

Purpose: sim2sim fidelity auditing. The RL policy we deploy was trained against one model
(mjlab's `x2_ultra` + its actuator/collision config) and is deployed against another (the vendor
simulator's `lx2501_3_t2d5`). This tool prints everything that carries physics — body inertials,
joint armature/frictionloss/ranges, geom collision properties, actuators, sensors, tendons,
option flags — in one canonical, machine-diffable format, and can diff two such dumps field by
field so the remaining differences are enumerated rather than described.

Usage:
  python3 analysis/tools/dump_model_facts.py --training                      # mjlab's model, needs its env
  python3 analysis/tools/dump_model_facts.py --xml path/to/scene.xml         # any MJCF file
  python3 analysis/tools/dump_model_facts.py --xml a.xml --xml b.xml         # several, as sections
  python3 analysis/tools/dump_model_facts.py --compare train.txt ours.txt [--ignore-name REGEX]
                                                       [--ignore-type TYPE]
                                                       [--ignore-field TYPE.FIELD]

Training mode is run with mjlab's own interpreter, e.g.
  cd ~/projects/mjlab && uv run python <this file> --training > /tmp/train.txt
  cd ~/projects/mjlab && uv run python <this file> --xml <scene> > /tmp/ours.txt
  python3 <this file> --compare /tmp/train.txt /tmp/ours.txt --ignore-name 'band|hook|floor'
"""
from __future__ import annotations

import argparse
import re
import sys


def fmt(v, nd=6):
    return ",".join(f"{float(x):.{nd}g}" for x in v)


def dump_model(m: "object", title: str, out=sys.stdout) -> None:
    import mujoco

    print(f"##### {title}")
    o = m.opt
    print(f"option timestep={o.timestep:g} integrator={o.integrator} cone={o.cone} "
          f"jacobian={o.jacobian} solver={o.solver} iterations={o.iterations} "
          f"tolerance={o.tolerance:g} impratio={o.impratio:g} gravity={fmt(o.gravity)} "
          f"disableflags={o.disableflags} enableflags={o.enableflags}")
    print(f"counts nbody={m.nbody} njnt={m.njnt} nq={m.nq} nv={m.nv} nu={m.nu} "
          f"ngeom={m.ngeom} nsensor={m.nsensor} ntendon={m.ntendon} nmocap={m.nmocap} "
          f"total_mass={m.body_mass.sum():.6f}")

    for b in range(m.nbody):
        name = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, b) or f"<body{b}>"
        print(f"body {name} mass={m.body_mass[b]:.6f} pos={fmt(m.body_pos[b])} ipos={fmt(m.body_ipos[b])} "
              f"inertia={fmt(m.body_inertia[b])} iquat={fmt(m.body_iquat[b])}")

    for j in range(m.njnt):
        name = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_JOINT, j) or f"<jnt{j}>"
        if m.jnt_type[j] == mujoco.mjtJoint.mjJNT_FREE:
            print(f"joint {name} type=free")
            continue
        dof = m.jnt_dofadr[j]
        print(f"joint {name} type={m.jnt_type[j]} range={fmt(m.jnt_range[j])} limited={m.jnt_limited[j]} "
              f"margin={m.jnt_margin[j]:g} armature={m.dof_armature[dof]:.8f} "
              f"frictionloss={m.dof_frictionloss[dof]:.6f} damping={m.dof_damping[dof]:.6f} "
              f"stiffness={m.jnt_stiffness[j]:.6f} actfrcrange={fmt(m.jnt_actfrcrange[j])}")

    for g in range(m.ngeom):
        name = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g) or f"<geom{g}>"
        bname = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, m.geom_bodyid[g]) or "?"
        print(f"geom {name} body={bname} type={m.geom_type[g]} size={fmt(m.geom_size[g])} "
              f"pos={fmt(m.geom_pos[g])} quat={fmt(m.geom_quat[g])} "
              f"contype={m.geom_contype[g]} conaffinity={m.geom_conaffinity[g]} condim={m.geom_condim[g]} "
              f"friction={fmt(m.geom_friction[g])} priority={m.geom_priority[g]} solref={fmt(m.geom_solref[g])} "
              f"solimp={fmt(m.geom_solimp[g])} margin={m.geom_margin[g]:g} gap={m.geom_gap[g]:g} "
              f"group={m.geom_group[g]}")

    for a in range(m.nu):
        name = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_ACTUATOR, a) or f"<act{a}>"
        print(f"act {name} trn={m.actuator_trntype[a]} gear={fmt(m.actuator_gear[a])} "
              f"gain={m.actuator_gaintype[a]} bias={m.actuator_biastype[a]} dyn={m.actuator_dyntype[a]} "
              f"gainprm={fmt(m.actuator_gainprm[a][:3])} biasprm={fmt(m.actuator_biasprm[a][:3])} "
              f"ctrlrange={fmt(m.actuator_ctrlrange[a])} forcerange={fmt(m.actuator_forcerange[a])} "
              f"ctrllimited={m.actuator_ctrllimited[a]} forcelimited=m.actuator_forcelimited[a]")

    for s in range(m.nsensor):
        name = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_SENSOR, s) or f"<sensor{s}>"
        print(f"sensor {name} type={m.sensor_type[s]} dim={m.sensor_dim[s]} noise={m.sensor_noise[s]:g}")

    for t in range(m.ntendon):
        name = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_TENDON, t) or f"<tendon{t}>"
        print(f"tendon {name} stiffness={m.tendon_stiffness[t]:g} damping={m.tendon_damping[t]:g} "
              f"lengthrange={fmt(m.tendon_lengthspring[t])} width={m.tendon_width[t]:g}")


def parse_dump(path: str) -> dict:
    """Parse the canonical dump into {section: {entity_name: {field: value}}}."""
    data: dict = {}
    for line in open(path):
        line = line.rstrip("\n")
        if line.startswith("#####") or not line.strip():
            continue
        parts = line.split()
        if parts[0] == 'counts':            # one record, not a list of entities
            fields = dict(t.split('=', 1) for t in parts[1:] if '=' in t)
            data.setdefault('counts', {})['model'] = fields
            continue
        section, name = parts[0], parts[1]
        fields = {}
        for token in parts[2:]:
            if "=" in token:
                k, v = token.split("=", 1)
                fields[k] = v
        data.setdefault(section, {})[name] = fields
    return data


def normalize(data: dict) -> dict:
    """Key entities by identity rather than by name, so the vendor model (unnamed geoms, motor_
    prefixed actuators) and mjlab's model (named geoms, actuators named after the joint) line up."""
    out: dict = {}
    for section, ents in data.items():
        if section == 'act':
            out[section] = {re.sub(r'^motor_', '', n): f for n, f in ents.items()}
            continue
        if section == 'geom':
            counts: dict = {}
            renamed = {}
            for name, fields in ents.items():
                body = fields.get('body', '?')
                # Key every geom structurally: mjlab's conversion names them, the vendor xml does
                # not, but both models come from the same generator with the same per-body order.
                counts[body] = counts.get(body, 0) + 1
                renamed[f'{body}#{counts[body]}'] = fields
            out[section] = renamed
            continue
        out[section] = dict(ents)
    return out


def compare(a_path: str, b_path: str, ignore_name: str, ignore_type: set, ignore_field: set, out=sys.stdout) -> int:
    a, b = normalize(parse_dump(a_path)), normalize(parse_dump(b_path))
    name_re = re.compile(ignore_name) if ignore_name else None
    diffs, ignored = 0, 0

    def skip(section: str, name: str) -> bool:
        return section in ignore_type or (name_re is not None and name_re.search(name))

    for section in sorted(set(a) | set(b)):
        a_ent, b_ent = a.get(section, {}), b.get(section, {})
        only_a = [n for n in a_ent if n not in b_ent and not skip(section, n)]
        only_b = [n for n in b_ent if n not in a_ent and not skip(section, n)]
        if only_a or only_b:
            diffs += len(only_a) + len(only_b)
            print(f"[{section}] only in {a_path}: {sorted(only_a) or '-'}")
            print(f"[{section}] only in {b_path}: {sorted(only_b) or '-'}")
        for name in sorted(set(a_ent) & set(b_ent)):
            if skip(section, name):
                continue
            changed = []
            for field in sorted(set(a_ent[name]) | set(b_ent[name])):
                if (section, field) in ignore_field or f"{section}.{field}" in ignore_field:
                    ignored += 1
                    continue
                va, vb = a_ent[name].get(field), b_ent[name].get(field)
                if va != vb:
                    changed.append((field, va, vb))
            if changed:
                diffs += len(changed)
                print(f"[{section}] {name}")
                for field, va, vb in changed:
                    print(f"    {field}: {va}  ->  {vb}")
    print(f"\n{diffs} difference(s)" + (f", {ignored} field(s) ignored" if ignored else ""))
    return 1 if diffs else 0


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--xml", action="append", default=[], help="MJCF file to load (repeatable)")
    ap.add_argument("--training", action="store_true", help="dump mjlab's x2_ultra via its own builder")
    ap.add_argument("--compare", nargs=2, metavar=("DUMP_A", "DUMP_B"), help="diff two saved dumps")
    ap.add_argument("--ignore-name", default="", help="regex of entity names to skip (harness fittings)")
    ap.add_argument("--ignore-type", action="append", default=[], help="entity type to skip, e.g. sensor")
    ap.add_argument("--ignore-field", action="append", default=[], help="field to skip, e.g. act.name")
    args = ap.parse_args()

    if args.compare:
        return compare(args.compare[0], args.compare[1], args.ignore_name, set(args.ignore_type), set(args.ignore_field))

    if args.training:
        from mjlab.asset_zoo.robots.agibot_x2.x2_constants import get_x2_robot_cfg
        from mjlab.entity.entity import Entity

        dump_model(Entity(get_x2_robot_cfg()).spec.compile(), "mjlab training model: agibot_x2 (x2_ultra + x2_constants.py)")

    for path in args.xml:
        import mujoco

        dump_model(mujoco.MjSpec.from_file(str(path)).compile(), str(path))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
