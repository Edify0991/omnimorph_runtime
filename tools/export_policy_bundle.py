#!/usr/bin/env python3
"""Package or validate an OmniMorph Self-Describing Policy Bundle.

Supports:
  1) Packaging an ONNX checkpoint (e.g. from Isaac Lab / mjlab / legged_gym) with
     joint names, gains, observation terms, and SHA256 into a portable bundle dir.
  2) Validating any policy_bundle.yaml against structural & dimensional invariants.
"""

import argparse
import hashlib
import shutil
import sys
from pathlib import Path
import yaml


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(1024 * 1024), b""):
            h.update(chunk)
    return h.hexdigest()


def validate_bundle(bundle_path: Path) -> int:
    yaml_path = bundle_path / "policy_bundle.yaml" if bundle_path.is_dir() else bundle_path
    if not yaml_path.exists():
        print(f"ERROR: manifest not found: {yaml_path}", file=sys.stderr)
        return 1
    data = yaml.safe_load(yaml_path.read_text(encoding="utf-8"))
    errors = []
    if data.get("schema_version") != 1:
        errors.append(f"schema_version must be 1, got {data.get('schema_version')}")
    robot = data.get("robot", {})
    joints = robot.get("joint_names", [])
    if not joints:
        errors.append("robot.joint_names must be a non-empty list")
    for field in ("default_joint_pos", "kp", "kd", "torque_limits"):
        vals = robot.get(field)
        if vals is not None and len(vals) != len(joints):
            errors.append(f"robot.{field} length ({len(vals)}) != joint_names ({len(joints)})")
    model = data.get("model", {})
    if not model.get("policy_onnx"):
        errors.append("model.policy_onnx is required")
    safety = data.get("safety", {})
    if safety and safety.get("estop_mode") not in (None, "passive_damping", "disable", "hold_pose"):
        errors.append(f"invalid safety.estop_mode: {safety.get('estop_mode')}")
    if errors:
        for e in errors:
            print(f"INVALID: {e}", file=sys.stderr)
        return 1
    print(f"[OK] Valid PolicyBundle '{data.get('name')}' ({robot.get('morphology')}, {len(joints)} DoF) at {yaml_path}")
    return 0


def cmd_export(args: argparse.Namespace) -> int:
    onnx_src = Path(args.onnx).resolve()
    if not onnx_src.exists():
        print(f"ERROR: ONNX file not found: {onnx_src}", file=sys.stderr)
        return 1
    out_dir = Path(args.output).resolve()
    out_dir.mkdir(parents=True, exist_ok=True)
    onnx_dst = out_dir / "policy.onnx"
    shutil.copy2(onnx_src, onnx_dst)
    digest = sha256_file(onnx_dst)

    joints = [j.strip() for j in args.joints.split(",") if j.strip()]
    n = len(joints)
    bundle = {
        "schema_version": 1,
        "name": args.name or onnx_src.stem,
        "policy_family": args.family,
        "robot": {
            "id": args.robot_id,
            "morphology": args.morphology,
            "joint_names": joints,
            "default_joint_pos": [0.0] * n,
            "kp": [args.kp] * n,
            "kd": [args.kd] * n,
            "torque_limits": [args.torque_limit] * n,
        },
        "model": {
            "policy_onnx": "policy.onnx",
            "sha256": digest,
            "obs_input_name": args.obs_input_name,
            "action_output_name": args.action_output_name,
        },
        "runtime": {
            "control_hz": args.control_hz,
            "solver_hz": args.solver_hz,
            "obs_history_length": args.history,
            "obs_stack_layout": args.stack_layout,
            "action_scale": args.action_scale,
            "clip_observations": 100.0,
            "clip_actions": 100.0,
        },
        "observation_terms": [
            {"name": "base_ang_vel", "count": 3},
            {"name": "projected_gravity", "count": 3},
            {"name": "command", "count": 3},
            {"name": "joint_pos", "count": n},
            {"name": "joint_vel", "count": n},
            {"name": "last_action", "count": n},
        ],
        "safety": {
            "estop_mode": "passive_damping",
            "estop_damping_kd": 3.0,
            "estop_on_nan_command": True,
            "enable_tilt_cutoff": True,
            "max_tilt_rad": 1.25,
            "enable_imu_watchdog": True,
            "imu_timeout_s": 0.25,
            "enable_motor_watchdog": True,
            "motor_feedback_timeout_s": 0.10,
        },
    }
    manifest_path = out_dir / "policy_bundle.yaml"
    manifest_path.write_text(yaml.safe_dump(bundle, sort_keys=False), encoding="utf-8")
    print(f"[EXPORTED] {out_dir} (sha256={digest[:12]}...)")
    return validate_bundle(manifest_path)


def main() -> int:
    parser = argparse.ArgumentParser(description="OmniMorph Policy Bundle Exporter & Validator")
    sub = parser.add_subparsers(dest="cmd", required=True)

    p_val = sub.add_parser("validate", help="Validate a policy_bundle.yaml or bundle directory")
    p_val.add_argument("path", type=Path)

    p_exp = sub.add_parser("export", help="Package an ONNX checkpoint into a Policy Bundle")
    p_exp.add_argument("--onnx", required=True)
    p_exp.add_argument("--output", required=True)
    p_exp.add_argument("--robot-id", required=True)
    p_exp.add_argument("--morphology", default="humanoid", choices=["humanoid", "quadruped", "wheel_legged", "custom"])
    p_exp.add_argument("--joints", required=True, help="Comma-separated joint names in policy order")
    p_exp.add_argument("--name", default="")
    p_exp.add_argument("--family", default="locomotion")
    p_exp.add_argument("--control-hz", type=float, default=50.0)
    p_exp.add_argument("--solver-hz", type=float, default=500.0)
    p_exp.add_argument("--history", type=int, default=1)
    p_exp.add_argument("--stack-layout", default="frame_major", choices=["frame_major", "term_major"])
    p_exp.add_argument("--action-scale", type=float, default=0.25)
    p_exp.add_argument("--kp", type=float, default=40.0)
    p_exp.add_argument("--kd", type=float, default=2.0)
    p_exp.add_argument("--torque-limit", type=float, default=60.0)
    p_exp.add_argument("--obs-input-name", default="obs")
    p_exp.add_argument("--action-output-name", default="actions")

    args = parser.parse_args()
    if args.cmd == "validate":
        return validate_bundle(args.path)
    return cmd_export(args)


if __name__ == "__main__":
    sys.exit(main())
