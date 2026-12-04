#!/usr/bin/env python3
"""Emit the hardware-controller joint profile from a native capture analysis.

`analyze_bag.py` writes `analysis/x2_native_profile.yaml` next to the bag, with absolute
analysis paths for traceability. This tool turns it into the file the hardware runtime
loads — `x2_controller/x2_rl_deploy_controller/config/hardware/x2_native_profile.yaml` —
which must not contain simulator or analysis-workspace paths, and must carry enough
provenance for a reviewer to re-derive every number.

Inputs (all inside the analysis directory): `x2_native_profile.yaml`, `summary.json`,
and the capture's `manifest.json` one level up.

    ./emit_hardware_profile.py --analysis logs/native_capture/<dir>/analysis \
        --out x2_controller/x2_rl_deploy_controller/config/hardware/x2_native_profile.yaml

Exit status is non-zero if any of the three profiles is missing joints, because the
runtime treats a short profile as a startup error.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import sys
from pathlib import Path

import yaml

GROUPS = ("leg", "waist", "arm", "head")
PROFILE_KEYS = (
    ("native_damping_profile", "damping"),
    ("native_joint_default_profile", "joint_default"),
    ("native_standing_profile", "standing"),
)


def sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as fh:
        for chunk in iter(lambda: fh.read(1 << 20), b""):
            digest.update(chunk)
    return digest.hexdigest()


def load_joint_order(summary: dict) -> list[str]:
    """HAL group order: the order the runtime receives joints in, group by group."""
    order: list[str] = []
    identity = summary.get("joint_identity") or {}
    for group in GROUPS:
        order.extend(identity.get(group, {}).get("names", []))
    return order


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--analysis", required=True, type=Path)
    ap.add_argument("--out", required=True, type=Path)
    ap.add_argument("--note", action="append", default=[],
                    help="extra provenance note (repeatable)")
    args = ap.parse_args()

    analysis: Path = args.analysis.resolve()
    profile_in = analysis / "x2_native_profile.yaml"
    summary_in = analysis / "summary.json"
    manifest_in = analysis.parent / "manifest.json"
    for path in (profile_in, summary_in):
        if not path.is_file():
            print(f"error: missing {path}", file=sys.stderr)
            return 2
    manifest = json.loads(manifest_in.read_text()) if manifest_in.is_file() else {}
    summary = json.loads(summary_in.read_text())
    native = yaml.safe_load(profile_in.read_text())

    order = load_joint_order(summary)
    if len(order) != 31:
        print(f"error: joint order from summary.json has {len(order)} joints, expected 31", file=sys.stderr)
        return 2

    out: dict = {
        "schema": native.get("schema", "x2_native_profile/1"),
        "provenance": {
            "capture_dir": analysis.parent.name,
            "captured_utc": manifest.get("started_at_utc", ""),
            "host": manifest.get("host", ""),
            "firmware": manifest.get("firmware", ""),
            "aimdk_version": manifest.get("aimdk_version", ""),
            # Sum per label: a mode can appear more than once in one capture (here the chain
            # ran twice), and reporting only the last window would understate it.
            "durations_s": {
                label: round(sum(float(w["duration_s"]) for w in summary.get("mode_segments", [])
                                 if w["label"] == label), 3)
                for label in dict.fromkeys(w["label"] for w in summary.get("mode_segments", []))
            },
            "joint_order": "HAL group order: " + ", ".join(GROUPS),
            "source_tool": "analysis/native_capture/analyze_bag.py + emit_hardware_profile.py",
            "bag_sha256": None,
            "bag_file": None,
            "notes": list(args.note),
        },
        # One entry per joint, in HAL group order, so a reviewer can diff it against the
        # joint table without resolving ordering rules.
        "joints": order,
        "damping": {},
        "joint_default": {},
        "standing": {},
    }

    bag_files = (manifest.get("bag_files") or {})
    for name, meta in bag_files.items():
        if name.endswith(".db3"):
            out["provenance"]["bag_file"] = name
            out["provenance"]["bag_sha256"] = meta.get("sha256")
            out["provenance"]["bag_bytes"] = meta.get("bytes")

    missing: dict[str, list[str]] = {}
    for profile_key, out_key in PROFILE_KEYS:
        table = native.get(profile_key) or {}
        for joint in order:
            entry = table.get(joint)
            if entry is None:
                missing.setdefault(out_key, []).append(joint)
                continue
            values = {k: round(float(entry[k]), 6) for k in
                      ("position", "velocity", "effort", "stiffness", "damping") if k in entry}
            values["samples"] = int(entry.get("samples", 0))
            out[out_key][joint] = values

    if missing:
        for key, joints in missing.items():
            print(f"error: {key} profile is missing {len(joints)} joint(s): {', '.join(joints[:6])}"
                  + (" ..." if len(joints) > 6 else ""), file=sys.stderr)
        return 1

    # Native damping is documented as "zero position, zero stiffness, damping only"; assert it
    # rather than trusting the comment, so a firmware change cannot pass silently.
    for joint, values in out["damping"].items():
        if abs(values["stiffness"]) > 1e-9 or abs(values["position"]) > 1e-9:
            print(f"error: damping entry for {joint} is not stiffness/position zero "
                  f"(stiffness={values['stiffness']}, position={values['position']})", file=sys.stderr)
            return 1

    args.out.parent.mkdir(parents=True, exist_ok=True)
    header = (
        "# GENERATED by analysis/native_capture/emit_hardware_profile.py — do not edit by hand.\n"
        "#\n"
        "# Measured on the real X2 by switching its *native* controller through\n"
        "# DAMPING_DEFAULT / JOINT_DEFAULT / STAND_DEFAULT while recording (Stage A of\n"
        "# the hardware-controller work). Provenance below pins the exact bag.\n"
        "#\n"
        "# damping       : the vendor's latched-stop profile: stiffness 0, position 0, per-joint Kd.\n"
        "# joint_default : the vendor's position-control stand (JOINT_DEFAULT) pose and gains.\n"
        "# standing      : the vendor's stable stand (STAND_DEFAULT) pose and gains — reference only;\n"
        "#                 it is NOT the RL gain source (those stay policy metadata x multiplier).\n"
    )
    with args.out.open("w") as fh:
        fh.write(header)
        yaml.safe_dump(out, fh, sort_keys=False, default_flow_style=False, width=100)

    print(f"wrote {args.out}")
    print(f"  joints: {len(order)}  damping: {len(out['damping'])}  "
          f"joint_default: {len(out['joint_default'])}  standing: {len(out['standing'])}")
    print(f"  bag sha256: {out['provenance']['bag_sha256']}")
    print(f"  firmware: {out['provenance']['firmware']}  ({out['provenance']['aimdk_version']})")
    return 0


if __name__ == "__main__":
    sys.exit(main())
