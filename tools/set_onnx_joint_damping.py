#!/usr/bin/env python3
"""Rewrite one metadata table in an exported controller ONNX, and nothing else.

The controller reads the actor layout, the joint order, the gains and the action
scales from the ONNX metadata.  A gain experiment therefore does not need a new
export: the weights stay byte-identical and only ``joint_damping`` (or another
comma-separated table) changes.

Why a tool and not a one-liner: the mapping must be by joint NAME, never by
index, because the table that supplies the values and the ONNX that receives
them are ordered by different tools.  A silent index mismatch would put one
joint's damping on another joint on the robot.

Usage
-----
    python3 tools/set_onnx_joint_damping.py \
        --onnx  in.onnx \
        --kd-json /home/agiuser/data/x2_measured_kd_20261121/x2_measured_kd_31j.json \
        --json-key kd_recommended \
        --out   out.onnx

    python3 tools/set_onnx_joint_damping.py --onnx out.onnx --show

``--show`` prints the current table and exits.  The tool refuses to write when a
joint is missing from the table, when the table holds an unknown joint, or when
the value is not finite -- there is no default.
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import onnx


def read_table(model: onnx.ModelProto, key: str = "joint_damping") -> list[str]:
    for prop in model.metadata_props:
        if prop.key == key:
            return prop.value.split(",")
    raise SystemExit(f"metadata key {key!r} is absent from this ONNX")


def joint_names(model: onnx.ModelProto) -> list[str]:
    for prop in model.metadata_props:
        if prop.key == "joint_names":
            return prop.value.split(",")
    raise SystemExit("metadata key 'joint_names' is absent from this ONNX")


def set_table(model: onnx.ModelProto, key: str, values: list[str]) -> None:
    for prop in model.metadata_props:
        if prop.key == key:
            prop.value = ",".join(values)
            return
    raise SystemExit(f"metadata key {key!r} is absent from this ONNX")


def load_kd(path: Path, table_key: str, value_key: str) -> dict[str, float]:
    payload = json.loads(path.read_text())
    rows = payload[table_key] if isinstance(payload, dict) and table_key in payload else payload
    if not isinstance(rows, list):
        raise SystemExit(f"{path}: expected a list under {table_key!r}, got {type(rows).__name__}")
    out: dict[str, float] = {}
    for row in rows:
        name = row["joint"]
        value = float(row[value_key])
        if value != value or value in (float("inf"), float("-inf")):
            raise SystemExit(f"{path}: {name} has a non-finite {value_key}")
        if name in out:
            raise SystemExit(f"{path}: {name} appears twice")
        out[name] = value
    return out


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--onnx", type=Path, required=True, help="Input ONNX (also for --show).")
    parser.add_argument("--out", type=Path, help="Output ONNX. Omit with --show.")
    parser.add_argument("--kd-json", type=Path, help="JSON table with one row per joint.")
    parser.add_argument("--table-key", default="joints", help="Key of the row list in the JSON.")
    parser.add_argument("--value-key", default="kd_recommended", help="Per-row key holding kd.")
    parser.add_argument("--metadata-key", default="joint_damping", help="Metadata table to rewrite.")
    parser.add_argument("--decimals", type=int, default=3, help="Format width, matching the exporter.")
    parser.add_argument("--show", action="store_true", help="Print the current table and exit.")
    args = parser.parse_args(argv)

    model = onnx.load(str(args.onnx))
    names = joint_names(model)
    current = read_table(model, args.metadata_key)

    if args.show:
        for name, value in zip(names, current):
            print(f"{name:26} {value}")
        return 0

    if not args.out or not args.kd_json:
        raise SystemExit("--out and --kd-json are both required unless --show is used")
    if len(current) != len(names):
        raise SystemExit(
            f"{args.onnx}: {args.metadata_key} has {len(current)} values for {len(names)} joints"
        )

    table = load_kd(args.kd_json, args.table_key, args.value_key)
    missing = [n for n in names if n not in table]
    unknown = [n for n in table if n not in names]
    if missing or unknown:
        raise SystemExit(f"joint set mismatch: missing {missing}, unknown {unknown}")

    new_values = [f"{table[n]:.{args.decimals}f}" for n in names]
    set_table(model, args.metadata_key, new_values)
    onnx.checker.check_model(model)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    onnx.save(model, str(args.out))

    reloaded = onnx.load(str(args.out))
    if read_table(reloaded, args.metadata_key) != new_values:
        raise SystemExit(f"{args.out}: written table does not read back")
    if joint_names(reloaded) != names:
        raise SystemExit(f"{args.out}: joint order changed during the write")

    changed = [
        (n, c, v) for n, c, v in zip(names, current, new_values) if float(c) != float(v)
    ]
    print(f"{args.out}: {args.metadata_key} rewritten on {len(changed)} of {len(names)} joints")
    for name, before, after in changed:
        print(f"  {name:26} {before:>8} -> {after:>8}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
