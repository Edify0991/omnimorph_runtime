#!/usr/bin/env python3
"""Validate RL deploy config/manifest/ONNX contracts before runtime."""

from __future__ import annotations

import argparse
import math
import os
import sys
import zipfile
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Dict, Iterable, List, Optional, Sequence, Set, Tuple

try:
    import yaml
except ImportError as exc:  # pragma: no cover - runtime dependency
    raise SystemExit(
        "PyYAML is required. Install with: pip install pyyaml"
    ) from exc

try:
    import onnxruntime as ort
except ImportError:  # pragma: no cover - optional at runtime
    ort = None


CANONICAL_JOINT_ORDER: List[str] = [
    "right_hip_roll",
    "right_hip_yaw",
    "right_hip_pitch",
    "right_knee_pitch",
    "right_ankle_pitch",
    "right_ankle_roll",
    "left_hip_roll",
    "left_hip_yaw",
    "left_hip_pitch",
    "left_knee_pitch",
    "left_ankle_pitch",
    "left_ankle_roll",
    "waist_roll",
    "waist_yaw",
    "left_shoulder_pitch",
    "left_shoulder_roll",
    "left_shoulder_yaw",
    "left_elbow_pitch",
    "left_elbow_yaw",
    "left_wrist_pitch",
    "left_wrist_roll",
    "right_shoulder_pitch",
    "right_shoulder_roll",
    "right_shoulder_yaw",
    "right_elbow_pitch",
    "right_elbow_yaw",
    "right_wrist_pitch",
    "right_wrist_roll",
    "left_hip_pitch_joint",
    "left_hip_roll_joint",
    "left_hip_yaw_joint",
    "left_knee_joint",
    "left_ankle_pitch_joint",
    "left_ankle_roll_joint",
    "right_hip_pitch_joint",
    "right_hip_roll_joint",
    "right_hip_yaw_joint",
    "right_knee_joint",
    "right_ankle_pitch_joint",
    "right_ankle_roll_joint",
    "waist_yaw_joint",
    "waist_roll_joint",
    "waist_pitch_joint",
    "left_shoulder_pitch_joint",
    "left_shoulder_roll_joint",
    "left_shoulder_yaw_joint",
    "left_elbow_joint",
    "left_wrist_roll_joint",
    "left_wrist_pitch_joint",
    "left_wrist_yaw_joint",
    "right_shoulder_pitch_joint",
    "right_shoulder_roll_joint",
    "right_shoulder_yaw_joint",
    "right_elbow_joint",
    "right_wrist_roll_joint",
    "right_wrist_pitch_joint",
    "right_wrist_yaw_joint",
]

SUPPORTED_MANIFEST_TERMS = {
    "phase",
    "gait_phase_sin",
    "gait_phase_cos",
    "gait_phase_ratio",
    "command",
    "joint_pos",
    "joint_vel",
    "gmt_joint_vel",
    "last_action",
    "base_lin_vel",
    "base_ang_vel",
    "projected_gravity",
    "base_rpy",
    "base_euler",
    "base_quat",
    "reference_motion",
    "reference_joint_pos",
    "reference_joint_vel",
    "motion_anchor_pos_b",
    "motion_ref_pos_b",
    "motion_anchor_ori_b",
    "motion_ref_ori_b",
    "motion_body_pos_b",
    "motion_body_ori_b",
    "robot_body_pos",
    "robot_body_ori",
    "external_sensor",
    "feature",
    "opentrack_loco_command",
    "opentrack_loco_foot_height",
    "opentrack_loco_gait_phase",
    "opentrack_dif_joint_pos",
    "opentrack_dif_joint_vel",
    "opentrack_last_motor_targets",
    "constant",
}

DEFAULT_TERM_DIM = {
    "phase": 2,
    "gait_phase_sin": 2,
    "gait_phase_cos": 2,
    "gait_phase_ratio": 2,
    "command": 3,
    "joint_pos": 12,
    "joint_vel": 12,
    "gmt_joint_vel": 23,
    "last_action": 12,
    "base_lin_vel": 3,
    "reference_joint_pos": 12,
    "reference_joint_vel": 12,
    "base_ang_vel": 3,
    "projected_gravity": 3,
    "base_rpy": 3,
    "base_euler": 3,
    "base_quat": 4,
    "motion_anchor_pos_b": 3,
    "motion_ref_pos_b": 3,
    "motion_anchor_ori_b": 6,
    "motion_ref_ori_b": 6,
    "motion_body_pos_b": 0,
    "motion_body_ori_b": 0,
    "robot_body_pos": 0,
    "robot_body_ori": 0,
    "reference_motion": 0,
    "external_sensor": 0,
    "feature": 0,
    "opentrack_loco_command": 4,
    "opentrack_loco_foot_height": 1,
    "opentrack_loco_gait_phase": 4,
    "opentrack_dif_joint_pos": 29,
    "opentrack_dif_joint_vel": 29,
    "opentrack_last_motor_targets": 29,
    "constant": 0,
}

REQUIRES_POSITIVE_COUNT = {
    "reference_motion",
    "external_sensor",
    "feature",
    "motion_body_pos_b",
    "motion_body_ori_b",
    "robot_body_pos",
    "robot_body_ori",
}

SUPPORTED_COMPONENTS = {
    "command": {"vx", "vy", "dyaw"},
    "base_lin_vel": {"x", "y", "z"},
    "base_ang_vel": {"wx", "wy", "wz", "x", "y", "z"},
    "base_euler": {"roll", "pitch", "yaw"},
    "base_quat": {"x", "y", "z", "w"},
}

SUPPORTED_ONNX_INPUT_SOURCES = {
    "stacked_observation",
    "observation",
    "time_step",
    "feature",
    "feature_concat",
    "constant",
    "random_normal",
}

SUPPORTED_COMPUTED_FEATURE_SOURCES = {
    "feature",
    "joint_pos_rel",
    "joint_vel",
    "base_ang_vel",
    "last_action",
    "policy_output",
    "reference_joint_pos",
    "reference_joint_vel",
    "reference_anchor_ori6d",
}

SUPPORTED_OBSERVATION_STACK_LAYOUTS = {"frame_major", "term_major"}
SUPPORTED_JOINT_ORDER_ALIASES = {
    "robot_global_joint_order",
    "global_joint_order",
    "action_joint_order",
    "action_order",
    "obs_joint_order",
    "observation_joint_order",
    "observation_order",
    "reference_joint_order",
    "reference_order",
}
ISAACLAB_LOCOMOTION_SECTIONS = {
    "jingchu01_dcmotor_formal",
    "jingchu01_pacedcmotor_formal",
}
ISAACLAB_FORMAL_PACE_SECTION = "jingchu01_pacedcmotor_formal"
ISAACLAB_LEFT_FIRST_JOINT_ORDER = [
    "left_hip_roll",
    "left_hip_yaw",
    "left_hip_pitch",
    "left_knee_pitch",
    "left_ankle_pitch",
    "left_ankle_roll",
    "right_hip_roll",
    "right_hip_yaw",
    "right_hip_pitch",
    "right_knee_pitch",
    "right_ankle_pitch",
    "right_ankle_roll",
]
ISAACLAB_ARTICULATION_JOINT_ORDER = [
    "left_hip_roll",
    "right_hip_roll",
    "left_hip_yaw",
    "right_hip_yaw",
    "left_hip_pitch",
    "right_hip_pitch",
    "left_knee_pitch",
    "right_knee_pitch",
    "left_ankle_pitch",
    "right_ankle_pitch",
    "left_ankle_roll",
    "right_ankle_roll",
]
ISAACLAB_LOCOMOTION_TERM_ORDER = [
    "phase",
    "command",
    "joint_pos",
    "joint_vel",
    "last_action",
    "base_ang_vel",
    "base_euler",
    "constant",
]
ISAACLAB_FORMAL_PD_STIFFNESS = {
    "hip_roll": 200.0,
    "hip_yaw": 60.0,
    "hip_pitch": 150.0,
    "knee_pitch": 200.0,
    "ankle_pitch": 60.0,
    "ankle_roll": 60.0,
}
ISAACLAB_FORMAL_PD_DAMPING = {
    "hip_roll": 5.0,
    "hip_yaw": 3.0,
    "hip_pitch": 5.0,
    "knee_pitch": 10.0,
    "ankle_pitch": 3.0,
    "ankle_roll": 3.0,
}
ISAACLAB_FORMAL_VELOCITY_LIMIT = {
    "hip_roll": 2.094,
    "hip_yaw": 2.618,
    "hip_pitch": 3.926,
    "knee_pitch": 2.770,
    "ankle_pitch": 3.124,
    "ankle_roll": 4.160,
}
ISAACLAB_FORMAL_PACE_JOINTS = {
    "left_hip_roll",
    "left_hip_yaw",
    "left_hip_pitch",
    "left_knee_pitch",
    "right_hip_roll",
    "right_hip_yaw",
    "right_hip_pitch",
    "right_knee_pitch",
}

SUPPORTED_IMU_PAYLOADS = {"euler_compat", "quaternion"}
SUPPORTED_IMU_SOURCE_TYPES = {
    "sensor_msgs_imu",
    "unitree_hg_lowstate",
    "unitree_hg_imu_state",
    "unitree_sdk2_lowstate",
    "unitree_sdk2_imu_state",
}
SUPPORTED_EULER_UNITS = {"rad", "deg"}
SUPPORTED_QUAT_ORDERS = {"xyzw", "wxyz"}
SUPPORTED_BASE_VELOCITY_FRAMES = {"body", "world"}
SUPPORTED_REFERENCE_SOURCES = {"auto", "file", "policy_outputs"}
SUPPORTED_LOGGING_BACKENDS = {"mcap"}
SUPPORTED_SESSION_NAME_POLICIES = {"timestamp_policy", "timestamp_mode", "custom"}
SUPPORTED_LOGGING_EXPORT_FORMATS = {"none", "parquet"}
SUPPORTED_LOGGING_COMPRESSIONS = {"none", "lz4", "zstd"}
SUPPORTED_STARTUP_COMPLETION_ACTIONS = {"hold", "running"}


@dataclass
class Issue:
    level: str  # ERROR / WARN / INFO
    context: str
    message: str


class IssueCollector:
    def __init__(self) -> None:
        self._items: List[Issue] = []

    def error(self, context: str, message: str) -> None:
        self._items.append(Issue(level="ERROR", context=context, message=message))

    def warn(self, context: str, message: str) -> None:
        self._items.append(Issue(level="WARN", context=context, message=message))

    def info(self, context: str, message: str) -> None:
        self._items.append(Issue(level="INFO", context=context, message=message))

    @property
    def items(self) -> Sequence[Issue]:
        return self._items

    @property
    def error_count(self) -> int:
        return sum(1 for x in self._items if x.level == "ERROR")

    @property
    def warning_count(self) -> int:
        return sum(1 for x in self._items if x.level == "WARN")

    def print(self) -> None:
        for item in self._items:
            print(f"[{item.level}] {item.context}: {item.message}")


def to_dict(value: Any) -> Dict[str, Any]:
    return value if isinstance(value, dict) else {}


def to_list(value: Any) -> List[Any]:
    return value if isinstance(value, list) else []


def as_int(value: Any, default: int = 0) -> int:
    try:
        return int(value)
    except Exception:
        return default


def as_bool(value: Any, default: bool = False) -> bool:
    if isinstance(value, bool):
        return value
    if isinstance(value, str):
        norm = value.strip().lower()
        if norm in {"1", "true", "yes", "on"}:
            return True
        if norm in {"0", "false", "no", "off"}:
            return False
    return default


def normalize_token(value: Any) -> str:
    return str(value).strip().lower()


def resolve_onnxruntime_providers(model_cfg: Dict[str, Any]) -> List[str]:
    requested = [normalize_token(x) for x in to_list(model_cfg.get("onnx_execution_providers"))]
    if not requested:
        requested = ["cpu"]

    provider_aliases = {
        "cpu": "CPUExecutionProvider",
        "cpuexecutionprovider": "CPUExecutionProvider",
        "cuda": "CUDAExecutionProvider",
        "cudaexecutionprovider": "CUDAExecutionProvider",
        "tensorrt": "TensorrtExecutionProvider",
        "trt": "TensorrtExecutionProvider",
        "tensorrtexecutionprovider": "TensorrtExecutionProvider",
    }

    resolved: List[str] = []
    for token in requested:
        provider_name = provider_aliases.get(token)
        if provider_name and provider_name not in resolved:
            resolved.append(provider_name)

    if "CPUExecutionProvider" not in resolved:
        resolved.append("CPUExecutionProvider")

    if ort is None:
        return resolved

    try:
        available = set(ort.get_available_providers())
    except Exception:
        return resolved

    filtered = [name for name in resolved if name in available]
    if filtered:
        return filtered
    return ["CPUExecutionProvider"]


def collect_path_variable_placeholders(raw: str) -> List[str]:
    keys: List[str] = []
    search_pos = 0
    while True:
        open_pos = raw.find("${", search_pos)
        if open_pos < 0:
            break
        close_pos = raw.find("}", open_pos + 2)
        if close_pos < 0:
            break
        keys.append(raw[open_pos + 2 : close_pos])
        search_pos = close_pos + 1
    return keys


def expand_path_variables(
    raw: str,
    variables: Dict[str, str],
    strict: bool = True,
) -> str:
    out = raw
    search_pos = 0
    while True:
        open_pos = out.find("${", search_pos)
        if open_pos < 0:
            break
        close_pos = out.find("}", open_pos + 2)
        if close_pos < 0:
            if strict:
                raise RuntimeError(f"unterminated path variable placeholder in: {raw}")
            break
        key = out[open_pos + 2 : close_pos]
        replacement = variables.get(key) or os.environ.get(key)
        if replacement is None:
            if strict:
                raise RuntimeError(f"unknown path variable '${{{key}}}' in: {raw}")
            search_pos = close_pos + 1
            continue
        out = out[:open_pos] + replacement + out[close_pos + 1 :]
        search_pos = open_pos + len(replacement)
    return out


def resolve_configured_omnimorph_root_dir(root_cfg: Dict[str, Any], cfg_parent_dir: Path) -> Path:
    configured_root_raw = str(
        root_cfg.get("omnimorph_root_dir", root_cfg.get("humanoid_rl_root_dir", ""))
    ).strip()
    if not configured_root_raw:
        return cfg_parent_dir.parent
    candidate = Path(expand_path_variables(configured_root_raw, {}, strict=True))
    if not candidate.is_absolute():
        candidate = cfg_parent_dir / candidate
    return candidate


def load_path_variables(root_cfg: Dict[str, Any], cfg_path: Path) -> Dict[str, str]:
    variables: Dict[str, str] = {}
    resolved_root_dir = resolve_configured_omnimorph_root_dir(root_cfg, cfg_path.parent)
    variables["omnimorph_root_dir"] = str(resolved_root_dir.resolve())
    variables["humanoid_rl_root_dir"] = variables["omnimorph_root_dir"]
    variables["rl_cfg_dir"] = str(cfg_path.parent.resolve())

    raw_path_variables = root_cfg.get("path_variables")
    if not isinstance(raw_path_variables, dict):
        return variables

    pending: Dict[str, str] = {}
    for key, value in raw_path_variables.items():
        key_str = str(key).strip()
        value_str = str(value).strip()
        if key_str and value_str:
            pending[key_str] = value_str

    for raw_value in pending.values():
        for placeholder_key in collect_path_variable_placeholders(raw_value):
            env_value = os.environ.get(placeholder_key)
            if env_value and placeholder_key not in variables:
                variables[placeholder_key] = env_value

    for _ in range(len(pending) + 2):
        if not pending:
            break
        progress = False
        for key in list(pending.keys()):
            expanded = expand_path_variables(pending[key], variables, strict=False)
            if "${" in expanded:
                continue
            value_path = Path(expanded)
            if not value_path.is_absolute():
                value_path = cfg_path.parent / value_path
            variables[key] = str(value_path.resolve())
            del pending[key]
            progress = True
        if not progress:
            break

    if pending:
        first_key = next(iter(pending))
        raise RuntimeError(
            f"failed to resolve path_variables entry '{first_key}': unresolved placeholder chain in '{pending[first_key]}'"
        )

    return variables


def validate_exact_token_order(
    values: Sequence[Any],
    expected_tokens: Sequence[str],
    issues: IssueCollector,
    context: str,
    field_name: str,
) -> List[str]:
    normalized = [normalize_token(x) for x in values]
    expected = [normalize_token(x) for x in expected_tokens]
    if len(normalized) != len(expected):
        issues.error(context, f"{field_name} must contain exactly {len(expected)} items")
        return normalized
    if len(set(normalized)) != len(normalized):
        issues.error(context, f"{field_name} contains duplicates")
        return normalized
    if set(normalized) != set(expected):
        issues.error(context, f"{field_name} must be a permutation of {list(expected_tokens)}")
    return normalized


def resolve_path(raw: str, root_dir: Path, path_variables: Optional[Dict[str, str]] = None) -> Path:
    path = Path(expand_path_variables(raw, path_variables or {}, strict=True))
    if path.is_absolute():
        return path
    return root_dir / path


def validate_logging_config(
    root_cfg: Dict[str, Any],
    root_dir: Path,
    path_variables: Dict[str, str],
    issues: IssueCollector,
) -> None:
    logging_cfg = to_dict(root_cfg.get("logging"))
    if not logging_cfg:
        issues.error("global", "top-level logging config is required")
        return

    backend = normalize_token(logging_cfg.get("backend", "mcap"))
    if backend not in SUPPORTED_LOGGING_BACKENDS:
        issues.error("global", f"logging.backend must be one of {sorted(SUPPORTED_LOGGING_BACKENDS)}")

    session_name_policy = normalize_token(logging_cfg.get("session_name_policy", "timestamp_policy"))
    if session_name_policy not in SUPPORTED_SESSION_NAME_POLICIES:
        issues.error("global", f"logging.session_name_policy must be one of {sorted(SUPPORTED_SESSION_NAME_POLICIES)}")
    if session_name_policy == "custom" and not str(logging_cfg.get("custom_session_name", "")).strip():
        issues.error("global", "logging.custom_session_name is required when session_name_policy=custom")

    output_dir_raw = str(logging_cfg.get("output_dir", ""))
    if not output_dir_raw:
        issues.error("global", "logging.output_dir is required")
    else:
        output_dir = resolve_path(output_dir_raw, root_dir, path_variables)
        parent = output_dir.parent
        if not parent.exists():
            issues.warn("global", f"logging.output_dir parent does not exist yet: {parent}")

    writer_cfg = to_dict(logging_cfg.get("writer"))
    if as_int(writer_cfg.get("queue_capacity", 256), 0) <= 0:
        issues.error("global", "logging.writer.queue_capacity must be > 0")
    if as_int(writer_cfg.get("flush_period_ms", 250), 0) <= 0:
        issues.error("global", "logging.writer.flush_period_ms must be > 0")
    compression = normalize_token(writer_cfg.get("compression", "zstd"))
    if compression not in SUPPORTED_LOGGING_COMPRESSIONS:
        issues.error("global", f"logging.writer.compression must be one of {sorted(SUPPORTED_LOGGING_COMPRESSIONS)}")

    tick_cfg = to_dict(logging_cfg.get("tick"))
    if as_int(tick_cfg.get("decimation", 1), 0) <= 0:
        issues.error("global", "logging.tick.decimation must be > 0")

    source_cfg = to_dict(logging_cfg.get("source_samples"))
    if source_cfg and not isinstance(source_cfg, dict):
        issues.error("global", "logging.source_samples must be a map when provided")

    export_cfg = to_dict(logging_cfg.get("export"))
    export_format = normalize_token(export_cfg.get("default_format", "none"))
    if export_format not in SUPPORTED_LOGGING_EXPORT_FORMATS:
        issues.error("global", f"logging.export.default_format must be one of {sorted(SUPPORTED_LOGGING_EXPORT_FORMATS)}")


def find_by_name(seq: Sequence[Tuple[str, Any]], key: str) -> Optional[Any]:
    for name, value in seq:
        if name == key:
            return value
    return None


def get_global_robot_joint_order(
    root_cfg: Dict[str, Any],
    issues: IssueCollector,
) -> List[str]:
    raw = root_cfg.get("robot_global_joint_order")
    if raw is None:
        issues.error("global", "robot_global_joint_order is required")
        return []
    if not isinstance(raw, list):
        issues.error("global", "robot_global_joint_order must be a sequence")
        return []

    out: List[str] = []
    seen: Set[str] = set()
    for item in raw:
        name = str(item).strip()
        if not name:
            issues.error("global", "robot_global_joint_order contains empty joint name")
            continue
        if name in seen:
            issues.error("global", f"robot_global_joint_order contains duplicate joint '{name}'")
            continue
        seen.add(name)
        out.append(name)
    return out


def get_joint_groups(
    root_cfg: Dict[str, Any],
    global_joint_order: Sequence[str],
    issues: IssueCollector,
) -> Dict[str, List[str]]:
    raw = root_cfg.get("joint_groups")
    groups: Dict[str, List[str]] = {"leg": [], "arm": [], "waist": []}
    if raw is None:
        issues.error("global", "joint_groups is required")
        return groups
    if not isinstance(raw, dict):
        issues.error("global", "joint_groups must be a map")
        return groups

    global_joint_set = {str(name) for name in global_joint_order}
    seen_owner: Dict[str, str] = {}
    for group_name in ("leg", "arm", "waist"):
        group_raw = raw.get(group_name, [])
        if not isinstance(group_raw, list):
            issues.error("global", f"joint_groups.{group_name} must be a sequence")
            continue
        names: List[str] = []
        seen_local: Set[str] = set()
        for item in group_raw:
            name = str(item).strip()
            if not name:
                issues.error("global", f"joint_groups.{group_name} contains empty joint name")
                continue
            if name in seen_local:
                issues.error("global", f"joint_groups.{group_name} contains duplicate joint '{name}'")
                continue
            seen_local.add(name)
            names.append(name)
            if global_joint_order and name not in global_joint_set:
                issues.error(
                    "global",
                    f"joint_groups.{group_name} contains joint not present in robot_global_joint_order: {name}",
                )
            owner = seen_owner.get(name)
            if owner is not None and owner != group_name:
                issues.error(
                    "global",
                    f"joint '{name}' is declared in both joint_groups.{owner} and joint_groups.{group_name}",
                )
            else:
                seen_owner[name] = group_name
        groups[group_name] = names
    return groups


def validate_zero_pose_contract(
    section_cfg: Dict[str, Any],
    global_joint_order: Sequence[str],
    issues: IssueCollector,
    context: str,
) -> None:
    if "zero_pose" in section_cfg:
        issues.error(
            context,
            "legacy top-level zero_pose vector is no longer supported; use robot.zero_joint_angles",
        )

    robot_cfg = to_dict(section_cfg.get("robot"))
    if not robot_cfg:
        return

    if "zero_joint_angles" not in robot_cfg:
        issues.error(
            context,
            "robot.zero_joint_angles is required and must cover robot_global_joint_order",
        )
        return

    zero_joint_angles = robot_cfg.get("zero_joint_angles")
    if not isinstance(zero_joint_angles, dict):
        issues.error(context, "robot.zero_joint_angles must be a map")
        return
    if not zero_joint_angles:
        issues.error(
            context,
            "robot.zero_joint_angles must not be empty and must cover robot_global_joint_order",
        )
        return

    global_joint_set = {str(name) for name in global_joint_order}
    zero_joint_set = {str(name) for name in zero_joint_angles.keys()}

    if not global_joint_order:
        issues.error(context, "robot_global_joint_order is required for zero pose validation")
        return

    unknown = sorted(zero_joint_set - global_joint_set)
    if unknown:
        issues.error(
            context,
            "robot.zero_joint_angles contains unknown joints: " + ", ".join(unknown),
        )

    missing = [name for name in global_joint_order if name not in zero_joint_set]
    if missing:
        issues.error(
            context,
            "robot.zero_joint_angles missing joints: " + ", ".join(missing),
        )


def validate_named_joints_against_global_joint_order(
    field_name: str,
    names: Sequence[str],
    global_joint_order: Sequence[str],
    issues: IssueCollector,
    context: str,
) -> None:
    if not global_joint_order:
        return

    global_joint_set = {str(name) for name in global_joint_order}
    unknown = sorted({str(name) for name in names} - global_joint_set)
    if unknown:
        issues.error(
            context,
            f"{field_name} contains joints not present in robot_global_joint_order: " + ", ".join(unknown),
        )


def validate_robot_cfg_against_global_joint_order(
    section_cfg: Dict[str, Any],
    global_joint_order: Sequence[str],
    issues: IssueCollector,
    context: str,
) -> None:
    robot_cfg = to_dict(section_cfg.get("robot"))
    if not robot_cfg:
        return

    if "joint_order" in robot_cfg:
        issues.error(
            context,
            "legacy robot.joint_order is no longer supported; use root robot_global_joint_order plus explicit action/obs/reference orders",
        )

    for field_name in ("default_joint_angles", "zero_joint_angles", "joint_limit_range", "motor_torque_limit"):
        raw = robot_cfg.get(field_name)
        if raw is None:
            continue
        if not isinstance(raw, dict):
            issues.error(context, f"robot.{field_name} must be a map")
            continue
        field_names = [str(name) for name in raw.keys()]
        validate_named_joints_against_global_joint_order(
            f"robot.{field_name}",
            field_names,
            global_joint_order,
            issues,
            context,
        )
        missing = [name for name in global_joint_order if name not in set(field_names)]
        if missing:
            issues.error(
                context,
                f"robot.{field_name} must exactly cover robot_global_joint_order; missing: "
                + ", ".join(missing),
            )
        unexpected = sorted(set(field_names) - set(global_joint_order))
        if unexpected:
            issues.error(
                context,
                f"robot.{field_name} contains joints not present in robot_global_joint_order: "
                + ", ".join(unexpected),
            )


def load_rl_cfg(path: Path) -> Dict[str, Any]:
    with path.open("r", encoding="utf-8") as f:
        data = yaml.safe_load(f) or {}
    if not isinstance(data, dict):
        raise RuntimeError(f"Top-level YAML must be a map: {path}")
    return data


def get_config_file_map(
    root_cfg: Dict[str, Any],
    cfg_path: Path,
    path_variables: Dict[str, str],
    issues: IssueCollector,
) -> Dict[str, Path]:
    raw = root_cfg.get("config_files")
    if raw is None:
        issues.error("global", "config_files is required in root rl config")
        return {}
    if not isinstance(raw, dict):
        issues.error("global", "config_files must be a map")
        return {}

    out: Dict[str, Path] = {}
    seen_paths: Dict[Path, str] = {}
    for key, value in raw.items():
        section = str(key).strip()
        raw_path = str(value).strip()
        if not section:
            issues.error("global", "config_files contains an empty config_section key")
            continue
        if not raw_path:
            issues.error("global", f"config_files['{section}'] must not be empty")
            continue

        resolved = resolve_path(raw_path, cfg_path.parent, path_variables).resolve()
        if resolved in seen_paths and seen_paths[resolved] != section:
            issues.error(
                "global",
                f"config_files maps both '{seen_paths[resolved]}' and '{section}' to the same file: {resolved}",
            )
            continue
        seen_paths[resolved] = section
        out[section] = resolved
    return out


def load_profile_section_cfg(
    cfg_path: Path,
    root_cfg: Dict[str, Any],
    path_variables: Dict[str, str],
    section_name: str,
    issues: IssueCollector,
    context: str,
) -> Tuple[Dict[str, Any], Optional[Path]]:
    config_files = get_config_file_map(root_cfg, cfg_path, path_variables, issues)
    profile_path = config_files.get(section_name)
    if profile_path is None:
        issues.error(context, f"config_files is missing mapping for config section '{section_name}'")
        return {}, None
    if not profile_path.exists():
        issues.error(context, f"profile file not found: {profile_path}")
        return {}, profile_path

    try:
        profile_root = load_rl_cfg(profile_path)
    except Exception as exc:
        issues.error(context, f"failed to parse profile YAML '{profile_path}': {exc}")
        return {}, profile_path

    if len(profile_root) != 1 or section_name not in profile_root:
        issues.error(
            context,
            f"profile file must contain exactly one top-level section named '{section_name}': {profile_path}",
        )
        return {}, profile_path

    section_cfg = to_dict(profile_root.get(section_name))
    if not section_cfg:
        issues.error(context, f"profile section '{section_name}' must be a non-empty map: {profile_path}")
        return {}, profile_path
    return section_cfg, profile_path


def get_mode_profile_specs(root_cfg: Dict[str, Any]) -> List[Tuple[int, str, str]]:
    raw = root_cfg.get("deploy_mode_profiles")
    specs: List[Tuple[int, str, str]] = []
    if isinstance(raw, list) and raw:
        for item in raw:
            node = to_dict(item)
            if "mode_id" not in node or "config_section" not in node:
                continue
            mode_id = as_int(node.get("mode_id"))
            section = str(node.get("config_section"))
            tag = str(node.get("tag", section))
            specs.append((mode_id, section, tag))
    if specs:
        return specs
    return [(0, "sim2real", "mode_0")]


def get_policy_file_path(
    section_cfg: Dict[str, Any],
    root_dir: Path,
    path_variables: Dict[str, str],
) -> Path:
    policy_name = str(section_cfg.get("policy_name", ""))
    policy_path_raw = str(section_cfg.get("policy_path", ""))
    policy_file_raw = str(section_cfg.get("policy_file", ""))
    if policy_path_raw:
        return resolve_path(policy_path_raw, root_dir, path_variables)
    if policy_file_raw:
        return resolve_path(policy_file_raw, root_dir, path_variables)
    return root_dir / "policies" / f"{policy_name}.onnx"


def get_manifest_path(
    section_cfg: Dict[str, Any],
    root_dir: Path,
    path_variables: Dict[str, str],
) -> Path:
    raw_manifest_path = str(section_cfg.get("observation_manifest_path", ""))
    if raw_manifest_path:
        candidate = resolve_path(raw_manifest_path, root_dir, path_variables)
    else:
        manifest_file = str(section_cfg.get("observation_manifest_file", "observation_manifest.yaml"))
        candidate = root_dir / "config" / manifest_file
    if candidate.exists():
        return candidate
    return root_dir / "config" / "observation_manifest.yaml"


def get_reference_motion_path(
    section_cfg: Dict[str, Any],
    root_dir: Path,
    path_variables: Dict[str, str],
) -> Path:
    reference_path_raw = str(section_cfg.get("reference_motion_path", ""))
    if reference_path_raw:
        return resolve_path(reference_path_raw, root_dir, path_variables)
    reference_file_raw = str(section_cfg.get("reference_motion_file", ""))
    if reference_file_raw:
        return resolve_path(reference_file_raw, root_dir, path_variables)
    return root_dir / "reference_motion" / "reference_motion.txt"


def manifest_term_name(term: Dict[str, Any]) -> str:
    if "name" in term:
        return str(term["name"])
    if "type" in term:
        return str(term["type"])
    return ""


def parse_manifest_dim(manifest_path: Path, issues: IssueCollector, context: str) -> int:
    if not manifest_path.exists():
        issues.error(context, f"manifest file not found: {manifest_path}")
        return 0
    try:
        with manifest_path.open("r", encoding="utf-8") as f:
            data = yaml.safe_load(f) or {}
    except Exception as exc:
        issues.error(context, f"failed to parse manifest YAML: {exc}")
        return 0

    root = to_dict(data.get("observation_manifest"))
    terms = to_list(root.get("terms"))
    if not terms:
        issues.error(context, "observation_manifest.terms is missing or empty")
        return 0

    total_dim = 0
    for idx, raw_term in enumerate(terms):
        term = to_dict(raw_term)
        name = manifest_term_name(term)
        term_context = f"{context} term[{idx}]"
        if not name:
            issues.error(term_context, "missing both 'name' and 'type'")
            continue
        enabled = as_bool(term.get("enabled", True), True)
        if not enabled:
            continue

        components = [str(x) for x in to_list(term.get("components"))]
        count_raw = term.get("count", None)
        constant_values: List[float] = []

        if name not in SUPPORTED_MANIFEST_TERMS:
            issues.error(term_context, f"unsupported term name '{name}'")
            continue

        if components and name not in SUPPORTED_COMPONENTS:
            issues.error(term_context, f"components is not supported by term '{name}'")
            continue
        if components:
            allowed = SUPPORTED_COMPONENTS[name]
            normalized_components = [normalize_token(x) for x in components]
            for component in normalized_components:
                if component not in allowed:
                    issues.error(
                        term_context,
                        f"unsupported component '{component}' for term '{name}', allowed={sorted(allowed)}",
                    )
            components = normalized_components

        if name == "phase":
            default_count = 2
        elif name in {"gait_phase_sin", "gait_phase_cos", "gait_phase_ratio"}:
            default_count = 2
        elif name == "command":
            default_count = len(components) if components else 3
        elif name in {"joint_pos", "joint_vel", "last_action"}:
            default_count = 12
        elif name in {"reference_joint_pos", "reference_joint_vel"}:
            default_count = 12
        elif name in {"base_ang_vel", "base_rpy", "base_euler", "projected_gravity"}:
            default_count = 3
        elif name == "base_quat":
            default_count = 4
        elif name in {"motion_anchor_pos_b", "motion_ref_pos_b"}:
            default_count = 3
        elif name in {"motion_anchor_ori_b", "motion_ref_ori_b"}:
            default_count = 6
        elif name == "opentrack_loco_command":
            default_count = 4
        elif name == "opentrack_loco_foot_height":
            default_count = 1
        elif name == "opentrack_loco_gait_phase":
            default_count = 4
        elif name == "constant":
            raw_values = to_list(term.get("values"))
            if not raw_values:
                issues.error(term_context, "constant requires a non-empty values list")
                continue
            try:
                constant_values = [float(value) for value in raw_values]
            except (TypeError, ValueError):
                issues.error(term_context, "constant values must all be numeric")
                continue
            if any(not math.isfinite(value) for value in constant_values):
                issues.error(term_context, "constant values must all be finite")
                continue
            default_count = len(constant_values)
        else:
            default_count = 0

        count = default_count if count_raw is None else as_int(count_raw, default_count)

        if name == "phase" and count > 2:
            issues.error(term_context, "phase count cannot exceed 2")
            continue
        if name in {"gait_phase_sin", "gait_phase_cos", "gait_phase_ratio"} and count > 2:
            issues.error(term_context, f"{name} count cannot exceed 2")
            continue
        if name in {"opentrack_loco_command", "opentrack_loco_gait_phase"} and count > 4:
            issues.error(term_context, f"{name} count cannot exceed 4")
            continue
        if name == "opentrack_loco_foot_height" and count > 1:
            issues.error(term_context, "opentrack_loco_foot_height count cannot exceed 1")
            continue
        if name == "constant":
            if count <= 0:
                issues.error(term_context, "constant requires count > 0")
                continue
            if count != len(constant_values):
                issues.error(term_context, "constant count must equal values length")
                continue
        if name == "command":
            if components and count != len(components):
                issues.error(term_context, "command count must equal components length")
                continue
            if not components and count > 3:
                issues.error(term_context, "command count cannot exceed 3 when components is empty")
                continue
        if name in {"base_ang_vel", "base_euler", "base_quat"}:
            if components and count != len(components):
                issues.error(term_context, f"{name} count must equal components length")
                continue
            if not components and count > default_count:
                issues.error(
                    term_context,
                    f"{name} count cannot exceed {default_count} when components is empty",
                )
                continue
        if name == "projected_gravity" and count > 3:
            issues.error(term_context, "projected_gravity count cannot exceed 3")
            continue
        if name in REQUIRES_POSITIVE_COUNT and count <= 0:
            issues.error(term_context, f"{name} requires count > 0")
            continue

        if name in SUPPORTED_COMPONENTS and components:
            dim = len(components)
        elif count > 0:
            dim = count
        else:
            dim = DEFAULT_TERM_DIM.get(name, 0)
        total_dim += max(dim, 0)

    return total_dim


def enabled_manifest_term_names(manifest_terms: Sequence[Dict[str, Any]]) -> List[str]:
    names: List[str] = []
    for raw_term in manifest_terms:
        term = to_dict(raw_term)
        if not as_bool(term.get("enabled", True), True):
            continue
        name = manifest_term_name(term)
        if name:
            names.append(name)
    return names


def check_observation_stack_layout(
    section_cfg: Dict[str, Any],
    issues: IssueCollector,
    context: str,
) -> str:
    layout = normalize_token(section_cfg.get("observation_stack_layout", "frame_major"))
    if layout not in SUPPORTED_OBSERVATION_STACK_LAYOUTS:
        issues.error(
            context,
            "observation_stack_layout must be one of "
            + str(sorted(SUPPORTED_OBSERVATION_STACK_LAYOUTS)),
        )
    return layout or "frame_major"


def check_isaaclab_locomotion_profile(
    section_name: str,
    section_cfg: Dict[str, Any],
    manifest_path: Path,
    manifest_dim: int,
    manifest_terms: Sequence[Dict[str, Any]],
    observation_stack_layout: str,
    action_order: Sequence[str],
    obs_order: Sequence[str],
    issues: IssueCollector,
    context: str,
) -> None:
    obs_dim = as_int(section_cfg.get("obs_dim"), 0)
    obs_stack_n = as_int(section_cfg.get("obs_stack_N"), 0)
    action_dim = as_int(section_cfg.get("action_dim"), 0)
    action_scale = float(section_cfg.get("action_scale", 0.0) or 0.0)
    action_filter = float(section_cfg.get("action_filter", 0.0) or 0.0)
    action_clip_stage = normalize_token(section_cfg.get("action_clip_stage", "raw_action"))
    target_q_clip = float(section_cfg.get("target_q_clip", 0.0) or 0.0)
    command_limits = to_dict(section_cfg.get("command_limits"))
    source_contract = to_dict(section_cfg.get("source_contract"))
    sim_base = to_dict(source_contract.get("sim_base"))
    velocity_source = normalize_token(sim_base.get("velocity_source", "freejoint_qvel"))
    actor_input_dim = obs_dim * obs_stack_n if obs_dim > 0 and obs_stack_n > 0 else 0

    if str(section_cfg.get("policy_name", "")) != section_name:
        issues.error(context, f"Jingchu01 formal policy_name must equal section name '{section_name}'")
    if manifest_path.name != "observation_manifest_jingchu01_formal.yaml":
        issues.error(
            context,
            "Jingchu01 formal profiles must use observation_manifest_jingchu01_formal.yaml",
        )
    if manifest_dim != 51:
        issues.error(context, f"Jingchu01 formal manifest dim must be 51, got {manifest_dim}")
    if obs_dim != 51:
        issues.error(context, f"Jingchu01 formal obs_dim must be 51, got {obs_dim}")
    if obs_stack_n != 15:
        issues.error(context, f"Jingchu01 formal obs_stack_N must be 15, got {obs_stack_n}")
    if observation_stack_layout != "frame_major":
        issues.error(context, "Jingchu01 formal profiles must set observation_stack_layout: frame_major")
    if actor_input_dim != 765:
        issues.error(context, f"Jingchu01 formal stacked actor input must be 765, got {actor_input_dim}")
    if action_dim != 12:
        issues.error(context, f"Jingchu01 formal action_dim must be 12, got {action_dim}")
    if not math.isclose(action_scale, 0.5, rel_tol=0.0, abs_tol=1.0e-6):
        issues.error(context, f"Jingchu01 formal action_scale must be 0.5, got {action_scale}")
    if action_clip_stage != "target_q":
        issues.error(context, f"Jingchu01 formal action_clip_stage must be target_q, got {action_clip_stage}")
    if not math.isclose(target_q_clip, 2.0, rel_tol=0.0, abs_tol=1.0e-6):
        issues.error(context, f"Jingchu01 formal target_q_clip must be 2.0, got {target_q_clip}")
    if not math.isclose(action_filter, 0.0, rel_tol=0.0, abs_tol=1.0e-6):
        issues.error(context, f"Jingchu01 formal action_filter must be 0.0, got {action_filter}")
    if velocity_source != "body_object_velocity_root_local":
        issues.error(
            context,
            "Jingchu01 formal sim_base.velocity_source must be body_object_velocity_root_local "
            f"for body-frame IMU angular velocity semantics, got {velocity_source}",
        )

    term_names = enabled_manifest_term_names(manifest_terms)
    forbidden_terms = sorted({"base_rpy", "projected_gravity"} & set(term_names))
    if forbidden_terms:
        issues.error(
            context,
            "Jingchu01 formal manifest must not include forbidden terms: "
            + ", ".join(forbidden_terms),
        )
    if term_names != ISAACLAB_LOCOMOTION_TERM_ORDER:
        issues.error(
            context,
            "Jingchu01 formal manifest term order must be "
            + ", ".join(ISAACLAB_LOCOMOTION_TERM_ORDER),
        )

    if list(action_order) != ISAACLAB_LEFT_FIRST_JOINT_ORDER:
        issues.error(context, "Jingchu01 formal action_joint_order must be left-first training order")
    effective_obs_order = list(obs_order) if obs_order else list(action_order)
    if effective_obs_order != ISAACLAB_LEFT_FIRST_JOINT_ORDER:
        issues.error(context, "Jingchu01 formal obs_joint_order must be left-first training order")

    if not as_bool(command_limits.get("enabled"), False):
        issues.error(context, "Jingchu01 formal command_limits.enabled must be true")
    expected_command_limits = {
        "vx": [-0.8, 0.8],
        "vy": [-0.3, 0.3],
        "dyaw": [-0.5, 0.5],
    }
    for key, expected in expected_command_limits.items():
        raw_range = to_list(command_limits.get(key))
        if len(raw_range) != 2:
            issues.error(context, f"Jingchu01 formal command_limits.{key} must be [min, max]")
            continue
        try:
            actual = [float(raw_range[0]), float(raw_range[1])]
        except Exception:
            issues.error(context, f"Jingchu01 formal command_limits.{key} must contain numeric values")
            continue
        if any(not math.isclose(a, b, rel_tol=0.0, abs_tol=1.0e-6) for a, b in zip(actual, expected)):
            issues.error(context, f"Jingchu01 formal command_limits.{key} must be {expected}, got {actual}")

    kps = to_dict(section_cfg.get("kps"))
    kds = to_dict(section_cfg.get("kds"))
    for joint_name in ISAACLAB_LEFT_FIRST_JOINT_ORDER:
        suffix = joint_name.removeprefix("left_").removeprefix("right_")
        expected_kp = ISAACLAB_FORMAL_PD_STIFFNESS[suffix]
        expected_kd = ISAACLAB_FORMAL_PD_DAMPING[suffix]
        actual_kp = float(kps.get(joint_name, float("nan")))
        actual_kd = float(kds.get(joint_name, float("nan")))
        if not math.isclose(actual_kp, expected_kp, rel_tol=0.0, abs_tol=1.0e-6):
            issues.error(context, f"Jingchu01 formal kps[{joint_name}] must be {expected_kp}, got {actual_kp}")
        if not math.isclose(actual_kd, expected_kd, rel_tol=0.0, abs_tol=1.0e-6):
            issues.error(context, f"Jingchu01 formal kds[{joint_name}] must be {expected_kd}, got {actual_kd}")

    sim_dc = to_dict(section_cfg.get("sim_dc_motor"))
    if not as_bool(sim_dc.get("enabled"), False):
        issues.error(context, "Jingchu01 formal sim_dc_motor.enabled must be true")
    saturation_effort = float(sim_dc.get("saturation_effort", float("nan")))
    effort_limit = float(sim_dc.get("effort_limit", float("nan")))
    if not math.isclose(saturation_effort, 300.0, rel_tol=0.0, abs_tol=1.0e-6):
        issues.error(context, f"Jingchu01 formal sim_dc_motor.saturation_effort must be 300.0, got {saturation_effort}")
    if not math.isclose(effort_limit, 300.0, rel_tol=0.0, abs_tol=1.0e-6):
        issues.error(context, f"Jingchu01 formal sim_dc_motor.effort_limit must be 300.0, got {effort_limit}")
    velocity_limit = to_dict(sim_dc.get("velocity_limit"))
    if set(str(k) for k in velocity_limit.keys()) != set(ISAACLAB_LEFT_FIRST_JOINT_ORDER):
        issues.error(context, "Jingchu01 formal sim_dc_motor.velocity_limit must cover all action joints")
    for joint_name in ISAACLAB_LEFT_FIRST_JOINT_ORDER:
        suffix = joint_name.removeprefix("left_").removeprefix("right_")
        expected_limit = ISAACLAB_FORMAL_VELOCITY_LIMIT[suffix]
        actual_limit = float(velocity_limit.get(joint_name, float("nan")))
        if not math.isclose(actual_limit, expected_limit, rel_tol=0.0, abs_tol=1.0e-6):
            issues.error(
                context,
                f"Jingchu01 formal sim_dc_motor.velocity_limit[{joint_name}] must be {expected_limit}, got {actual_limit}",
            )

    sim_pace = to_dict(section_cfg.get("sim_pace_motor"))
    if section_name == ISAACLAB_FORMAL_PACE_SECTION:
        if not as_bool(sim_pace.get("enabled"), False):
            issues.error(context, "Jingchu01 PaceDCMotor formal sim_pace_motor.enabled must be true")
        for field_name in ("armature", "frictionloss", "encoder_bias", "delay"):
            value_map = to_dict(sim_pace.get(field_name))
            joints = set(str(k) for k in value_map.keys())
            if joints != ISAACLAB_FORMAL_PACE_JOINTS:
                issues.error(
                    context,
                    f"Jingchu01 PaceDCMotor formal sim_pace_motor.{field_name} must cover hip/knee joints only",
                )
        if as_int(sim_pace.get("max_delay"), -1) != 4:
            issues.error(context, "Jingchu01 PaceDCMotor formal sim_pace_motor.max_delay must be 4")
    elif as_bool(sim_pace.get("enabled"), False):
        issues.error(context, "Jingchu01 DCMotor formal must not enable sim_pace_motor")


def load_manifest_terms(
    manifest_path: Path,
    issues: IssueCollector,
    context: str,
) -> List[Dict[str, Any]]:
    if not manifest_path.exists():
        issues.error(context, f"manifest file not found: {manifest_path}")
        return []
    try:
        with manifest_path.open("r", encoding="utf-8") as f:
            data = yaml.safe_load(f) or {}
    except Exception as exc:
        issues.error(context, f"failed to parse manifest YAML: {exc}")
        return []

    root = to_dict(data.get("observation_manifest"))
    terms = to_list(root.get("terms"))
    if not terms:
        issues.error(context, "observation_manifest.terms is missing or empty")
        return []
    return [to_dict(term) for term in terms]


def load_manifest_computed_features(
    manifest_path: Path,
    issues: IssueCollector,
    context: str,
) -> List[Dict[str, Any]]:
    if not manifest_path.exists():
        issues.error(context, f"manifest file not found: {manifest_path}")
        return []
    try:
        with manifest_path.open("r", encoding="utf-8") as f:
            data = yaml.safe_load(f) or {}
    except Exception as exc:
        issues.error(context, f"failed to parse manifest YAML: {exc}")
        return []

    root = to_dict(data.get("observation_manifest"))
    return [to_dict(feature) for feature in to_list(root.get("computed_features"))]


def empty_reference_requirements() -> Dict[str, bool]:
    return {
        "reference_motion": False,
        "reference_joint_pos": False,
        "reference_joint_vel": False,
        "reference_body_pos_w": False,
        "reference_body_quat_w": False,
        "named_body_layout": False,
    }


def mark_required_reference_feature(requirements: Dict[str, bool], source_name: str) -> None:
    source = normalize_token(source_name)
    if source in requirements:
        requirements[source] = True
        return
    if source in {
        "motion_anchor_pos_b",
        "motion_ref_pos_b",
        "motion_anchor_ori_b",
        "motion_ref_ori_b",
        "motion_body_pos_b",
        "motion_body_ori_b",
    }:
        requirements["reference_body_pos_w"] = True
        requirements["reference_body_quat_w"] = True
        requirements["named_body_layout"] = True
    elif source in {"robot_body_pos", "robot_body_ori"}:
        requirements["named_body_layout"] = True


def collect_required_reference_features(
    manifest_path: Path,
    issues: IssueCollector,
    context: str,
) -> Dict[str, bool]:
    requirements = empty_reference_requirements()
    for term in load_manifest_terms(manifest_path, issues, context):
        enabled = as_bool(term.get("enabled", True), True)
        if not enabled:
            continue

        name = manifest_term_name(term)
        source = str(term.get("source", "")).strip()
        if name == "reference_motion":
            requirements["reference_motion"] = True
        elif name == "reference_joint_pos":
            mark_required_reference_feature(requirements, source or "reference_joint_pos")
        elif name == "reference_joint_vel":
            mark_required_reference_feature(requirements, source or "reference_joint_vel")
        elif name in {
            "motion_anchor_pos_b",
            "motion_ref_pos_b",
            "motion_anchor_ori_b",
            "motion_ref_ori_b",
            "motion_body_pos_b",
            "motion_body_ori_b",
        }:
            mark_required_reference_feature(requirements, source or name)
        elif name in {"robot_body_pos", "robot_body_ori"}:
            requirements["named_body_layout"] = True
        elif name in {"feature", "external_sensor"} and source:
            mark_required_reference_feature(requirements, source)
    return requirements


def mark_computed_feature_reference_requirements(
    requirements: Dict[str, bool],
    computed_features: Sequence[Dict[str, Any]],
) -> None:
    for feature in [to_dict(x) for x in computed_features]:
        for part in [to_dict(x) for x in to_list(feature.get("parts"))]:
            source = normalize_token(part.get("source", ""))
            if source == "reference_joint_pos":
                requirements["reference_joint_pos"] = True
            elif source == "reference_joint_vel":
                requirements["reference_joint_vel"] = True
            elif source == "reference_anchor_ori6d":
                requirements["reference_body_quat_w"] = True
            elif source == "feature":
                mark_required_reference_feature(requirements, str(part.get("feature_name", "")).strip())


def augment_required_reference_features_for_policy_family(
    policy_family: str,
    requirements: Dict[str, bool],
) -> None:
    family = normalize_token(policy_family)
    if family == "sonic_tracker":
        requirements["reference_joint_pos"] = True
        requirements["reference_joint_vel"] = True
        requirements["reference_body_pos_w"] = True
        requirements["reference_body_quat_w"] = True


def check_computed_features(
    computed_features: Sequence[Dict[str, Any]],
    issues: IssueCollector,
    context: str,
    order_aliases: Optional[Dict[str, Sequence[str]]] = None,
) -> None:
    order_aliases = order_aliases or {}

    def validate_order_mapping(node: Dict[str, Any], item_context: str) -> None:
        source_order = normalize_token(node.get("source_order", ""))
        target_order = normalize_token(node.get("target_order", ""))
        if not source_order and not target_order:
            return
        if not source_order or not target_order:
            issues.error(item_context, "source_order and target_order must be set together")
            return
        if to_list(node.get("indices")):
            issues.warn(item_context, "indices takes precedence over source_order/target_order")
        if source_order not in SUPPORTED_JOINT_ORDER_ALIASES:
            issues.error(item_context, f"unknown source_order alias: {source_order}")
            return
        if target_order not in SUPPORTED_JOINT_ORDER_ALIASES:
            issues.error(item_context, f"unknown target_order alias: {target_order}")
            return
        source_names = list(order_aliases.get(source_order, []))
        target_names = list(order_aliases.get(target_order, []))
        if not source_names or not target_names:
            return
        missing = [name for name in target_names if name not in set(source_names)]
        if missing:
            issues.error(
                item_context,
                f"target_order joints missing from source_order: {', '.join(missing)}",
            )

    seen_names: Set[str] = set()
    for idx, raw_feature in enumerate(computed_features):
        feature = to_dict(raw_feature)
        feature_context = f"{context} computed_features[{idx}]"
        name = str(feature.get("name", "")).strip()
        if not name:
            issues.error(feature_context, "missing name")
        elif name in seen_names:
            issues.error(feature_context, f"duplicate name: {name}")
        else:
            seen_names.add(name)

        op = str(feature.get("op", "concat")).strip()
        if op != "concat":
            issues.error(feature_context, f"unsupported op: {op}")

        parts = [to_dict(x) for x in to_list(feature.get("parts"))]
        if not parts:
            issues.error(feature_context, "requires at least one part")
        for part_idx, part in enumerate(parts):
            part_context = f"{feature_context}.parts[{part_idx}]"
            source = normalize_token(part.get("source", ""))
            if source not in SUPPORTED_COMPUTED_FEATURE_SOURCES:
                issues.error(part_context, f"unsupported source: {source}")
            if source == "feature" and not str(part.get("feature_name", "")).strip():
                issues.error(part_context, "requires feature_name when source='feature'")
            if source == "policy_output" and not str(part.get("output_name", "action")).strip():
                issues.error(part_context, "requires output_name when source='policy_output'")
            if as_int(part.get("dim"), 0) < 0:
                issues.error(part_context, "dim must be >= 0")
            if as_int(part.get("body_quat_index"), 0) < 0:
                issues.error(part_context, "body_quat_index must be >= 0")
            validate_order_mapping(part, part_context)


def required_reference_source_any(required_reference_features: Dict[str, bool]) -> bool:
    return any(
        required_reference_features.get(name, False)
        for name in (
            "reference_motion",
            "reference_joint_pos",
            "reference_joint_vel",
            "reference_body_pos_w",
            "reference_body_quat_w",
        )
    )


def check_joint_order(
    action_dim: int,
    motor_n: int,
    action_order: List[str],
    obs_order_raw: List[str],
    issues: IssueCollector,
    context: str,
    policy_family: str = "",
) -> None:
    if action_dim <= 0:
        issues.error(context, "action_dim must be > 0")
    if motor_n <= 0:
        issues.error(context, "motor_N must be > 0")

    if not action_order:
        issues.error(context, "action_joint_order must not be empty")
    if action_order:
        if normalize_token(policy_family) == "iiwbc_tray":
            if action_dim != 33 or len(action_order) != motor_n:
                issues.error(context, "iiwbc_tray requires action_dim == 33 and len(action_joint_order) == motor_N")
        elif len(action_order) != action_dim:
            issues.error(context, "action_joint_order length must equal action_dim")
        if len(set(action_order)) != len(action_order):
            issues.error(context, "action_joint_order contains duplicates")
        for name in action_order:
            if name not in CANONICAL_JOINT_ORDER:
                issues.warn(context, f"action_joint_order contains non-canonical joint name '{name}'")

    obs_order = list(obs_order_raw) if obs_order_raw else list(action_order)
    if not obs_order:
        issues.error(context, "obs_joint_order must not be empty")
    if obs_order:
        if len(obs_order) != motor_n:
            issues.error(context, "obs_joint_order length must equal motor_N")
        if len(set(obs_order)) != len(obs_order):
            issues.error(context, "obs_joint_order contains duplicates")
        for name in obs_order:
            if name not in CANONICAL_JOINT_ORDER:
                issues.warn(context, f"obs_joint_order contains non-canonical joint name '{name}'")


def check_reference_joint_order(
    motor_n: int,
    action_order: List[str],
    reference_order_raw: List[str],
    issues: IssueCollector,
    context: str,
) -> List[str]:
    reference_order = list(reference_order_raw) if reference_order_raw else list(action_order)
    if not reference_order:
        issues.error(context, "reference_joint_order is empty and action_joint_order is also empty")
        return reference_order
    if len(set(reference_order)) != len(reference_order):
        issues.error(context, "reference_joint_order contains duplicates")
    for name in reference_order:
        if name not in CANONICAL_JOINT_ORDER:
            issues.warn(context, f"reference_joint_order contains non-canonical joint name '{name}'")
    return reference_order


def normalize_installed_joint_run_modes(
    raw: Any,
    global_joint_order: Sequence[str],
    issues: IssueCollector,
    context: str,
) -> Dict[str, str]:
    if raw is None:
        issues.error(context, "installed_joint_run_modes is required")
        return {}

    if not isinstance(raw, dict):
        issues.error(context, "installed_joint_run_modes must be a joint-name map")
        return {}

    named_modes = {str(k).strip(): str(v).strip().lower() for k, v in raw.items()}
    unknown = sorted(name for name in named_modes.keys() if name not in global_joint_order)
    if unknown:
        issues.error(
            context,
            "installed_joint_run_modes contains joints not present in robot_global_joint_order: " + ", ".join(unknown),
        )
    missing = [name for name in global_joint_order if name not in named_modes]
    if missing:
        issues.error(
            context,
            "installed_joint_run_modes must exactly cover robot_global_joint_order; missing: " + ", ".join(missing),
        )

    for joint_name, mode in named_modes.items():
        if mode not in {"csp", "cst", "r1"}:
            issues.error(
                context,
                f"installed_joint_run_modes[{joint_name}] must be 'csp', 'cst' or 'r1'",
            )
    return named_modes


def normalize_named_action_joint_value_map(
    raw: Any,
    field_name: str,
    action_order: Sequence[str],
    issues: IssueCollector,
    context: str,
) -> Dict[str, float]:
    if raw is None:
        issues.error(context, f"{field_name} is required")
        return {}

    if not isinstance(raw, dict):
        issues.error(context, f"{field_name} must be a joint-name map")
        return {}

    named_values: Dict[str, float] = {}
    for raw_key, raw_value in raw.items():
        joint_name = str(raw_key).strip()
        try:
            value = float(raw_value)
        except Exception:
            issues.error(context, f"{field_name}[{joint_name}] must be numeric")
            continue
        named_values[joint_name] = value

    action_names = set(action_order)
    for joint_name in named_values.keys():
        if joint_name not in action_names:
            issues.error(
                context,
                f"{field_name} contains joint not present in action_joint_order: {joint_name}",
            )

    missing = [joint_name for joint_name in action_order if joint_name not in named_values]
    if missing:
        issues.error(
            context,
            f"{field_name} missing action joints from action_joint_order: {', '.join(missing)}",
        )
    return named_values


def check_target_q_velocity_envelope(
    section_cfg: Dict[str, Any],
    action_order: Sequence[str],
    issues: IssueCollector,
    context: str,
) -> None:
    envelope = to_dict(section_cfg.get("target_q_velocity_envelope"))
    if not envelope:
        return
    if not as_bool(envelope.get("enabled"), False):
        return

    try:
        zero_velocity_epsilon = float(envelope.get("zero_velocity_epsilon", 0.01) or 0.0)
    except Exception:
        issues.error(context, "target_q_velocity_envelope.zero_velocity_epsilon must be numeric")
        zero_velocity_epsilon = 0.0
    if zero_velocity_epsilon < 0.0:
        issues.error(context, "target_q_velocity_envelope.zero_velocity_epsilon must be >= 0")

    maps = {
        name: normalize_named_action_joint_value_map(
            envelope.get(name),
            f"target_q_velocity_envelope.{name}",
            action_order,
            issues,
            context,
        )
        for name in ("x1", "x2", "y1", "y2")
    }

    for joint_name in action_order:
        if any(joint_name not in value_map for value_map in maps.values()):
            continue
        x1 = maps["x1"][joint_name]
        x2 = maps["x2"][joint_name]
        y1 = maps["y1"][joint_name]
        y2 = maps["y2"][joint_name]
        if x1 < 0.0:
            issues.error(context, f"target_q_velocity_envelope.x1[{joint_name}] must be >= 0")
        if x2 <= x1:
            issues.error(context, f"target_q_velocity_envelope.x2[{joint_name}] must be > x1")
        if y1 <= 0.0:
            issues.error(context, f"target_q_velocity_envelope.y1[{joint_name}] must be > 0")
        if y2 <= 0.0:
            issues.error(context, f"target_q_velocity_envelope.y2[{joint_name}] must be > 0")


def build_joint_order_aliases(
    global_joint_order: Sequence[str],
    action_order: Sequence[str],
    obs_order: Sequence[str],
    reference_order: Sequence[str],
) -> Dict[str, Sequence[str]]:
    obs = list(obs_order) if obs_order else list(action_order)
    aliases: Dict[str, Sequence[str]] = {
        "robot_global_joint_order": list(global_joint_order),
        "global_joint_order": list(global_joint_order),
        "action_joint_order": list(action_order),
        "action_order": list(action_order),
        "obs_joint_order": obs,
        "observation_joint_order": obs,
        "observation_order": obs,
        "reference_joint_order": list(reference_order),
        "reference_order": list(reference_order),
    }
    return aliases


def check_joint_order_mapping_fields(
    node: Dict[str, Any],
    prefix: str,
    order_aliases: Dict[str, Sequence[str]],
    issues: IssueCollector,
    context: str,
) -> None:
    source_order = normalize_token(node.get(f"{prefix}_source_order", ""))
    target_order = normalize_token(node.get(f"{prefix}_target_order", ""))
    if not source_order and not target_order:
        return
    if not source_order or not target_order:
        issues.error(context, f"{prefix}_source_order and {prefix}_target_order must be set together")
        return
    if to_list(node.get(f"{prefix}_indices")):
        issues.warn(context, f"{prefix}_indices takes precedence over {prefix}_source_order/{prefix}_target_order")
    if source_order not in SUPPORTED_JOINT_ORDER_ALIASES:
        issues.error(context, f"unknown {prefix}_source_order alias: {source_order}")
        return
    if target_order not in SUPPORTED_JOINT_ORDER_ALIASES:
        issues.error(context, f"unknown {prefix}_target_order alias: {target_order}")
        return
    source_names = list(order_aliases.get(source_order, []))
    target_names = list(order_aliases.get(target_order, []))
    if not source_names or not target_names:
        return
    source_set = set(source_names)
    missing = [name for name in target_names if name not in source_set]
    if missing:
        issues.error(
            context,
            f"{prefix}_target_order joints missing from {prefix}_source_order: {', '.join(missing)}",
        )


def build_feature_dim_map(
    section_cfg: Dict[str, Any],
    reference_order: List[str],
    computed_features: Sequence[Dict[str, Any]],
) -> Dict[str, int]:
    feature_dims: Dict[str, int] = {}
    policy_family = normalize_token(section_cfg.get("policy_family", ""))
    motor_n = as_int(section_cfg.get("motor_N"), 0)
    reference_dim = len(reference_order) if reference_order else motor_n

    if reference_dim > 0:
        feature_dims["reference_joint_pos"] = reference_dim
        feature_dims["reference_joint_vel"] = reference_dim

    reference_motion_dim = as_int(section_cfg.get("reference_motion_dim"), 0)
    if reference_motion_dim > 0:
        feature_dims["reference_motion"] = reference_motion_dim

    feature_dims["motion_anchor_pos_b"] = 3
    feature_dims["motion_ref_pos_b"] = 3
    feature_dims["motion_anchor_ori_b"] = 6
    feature_dims["motion_ref_ori_b"] = 6

    body_names = [str(x) for x in to_list(section_cfg.get("reference_body_names"))]
    if body_names:
        feature_dims["motion_body_pos_b"] = len(body_names) * 3
        feature_dims["motion_body_ori_b"] = len(body_names) * 6
        feature_dims["robot_body_pos"] = len(body_names) * 3
        feature_dims["robot_body_ori"] = len(body_names) * 6

    for spec in to_list(section_cfg.get("external_observations")):
        node = to_dict(spec)
        name = str(node.get("name", "")).strip()
        dim = as_int(node.get("dim"), 0)
        if name and dim > 0:
            feature_dims[name] = dim

    for source in (section_cfg, to_dict(section_cfg.get("policy_io"))):
        for name, dim_value in to_dict(source.get("feature_dims")).items():
            dim = as_int(dim_value, 0)
            if str(name).strip() and dim > 0:
                feature_dims[str(name).strip()] = dim

    for feature in [to_dict(x) for x in computed_features]:
        name = str(feature.get("name", "")).strip()
        if not name:
            continue
        total_dim = 0
        complete = True
        for part in [to_dict(x) for x in to_list(feature.get("parts"))]:
            dim = as_int(part.get("dim"), 0)
            if dim <= 0:
                complete = False
                break
            total_dim += dim
        if complete and total_dim > 0:
            feature_dims[name] = total_dim

    if policy_family == "sonic_tracker":
        feature_dims.update(
            {
                "token_state": 64,
                "encoder_mode_4": 4,
                "motion_joint_positions_10frame_step5": 290,
                "motion_joint_velocities_10frame_step5": 290,
                "motion_root_z_position_10frame_step5": 10,
                "motion_root_z_position": 1,
                "motion_anchor_orientation": 6,
                "motion_anchor_orientation_10frame_step5": 60,
                "motion_joint_positions_lowerbody_10frame_step5": 120,
                "motion_joint_velocities_lowerbody_10frame_step5": 120,
                "vr_3point_local_target": 9,
                "vr_3point_local_orn_target": 12,
                "smpl_joints_10frame_step1": 720,
                "smpl_anchor_orientation_10frame_step1": 60,
                "motion_joint_positions_wrists_10frame_step1": 60,
            }
        )

    return feature_dims


def check_source_contract(
    section_cfg: Dict[str, Any],
    required_reference_features: Dict[str, bool],
    issues: IssueCollector,
    context: str,
) -> None:
    source_contract = to_dict(section_cfg.get("source_contract"))
    if not source_contract:
        issues.error(context, "missing source_contract section")
        return
    reference_enabled = as_bool(section_cfg.get("enable_reference_motion", False), False)
    reference_source = normalize_token(section_cfg.get("reference_motion_source", "auto"))
    required_reference_any = required_reference_source_any(required_reference_features)

    imu_input = to_dict(source_contract.get("imu_input"))
    if not imu_input:
        issues.error(context, "missing source_contract.imu_input")
    else:
        source_type = normalize_token(imu_input.get("source_type", "sensor_msgs_imu"))
        if source_type not in SUPPORTED_IMU_SOURCE_TYPES:
            issues.error(
                context,
                f"source_contract.imu_input.source_type must be one of {sorted(SUPPORTED_IMU_SOURCE_TYPES)}",
            )
        topic = str(imu_input.get("topic", "")).strip()
        if not topic:
            issues.error(context, "source_contract.imu_input.topic must not be empty")

        payload = normalize_token(imu_input.get("payload", ""))
        if payload not in SUPPORTED_IMU_PAYLOADS:
            issues.error(
                context,
                f"source_contract.imu_input.payload must be one of {sorted(SUPPORTED_IMU_PAYLOADS)}",
            )

        validate_exact_token_order(
            to_list(imu_input.get("euler_order")),
            ["roll", "pitch", "yaw"],
            issues,
            context,
            "source_contract.imu_input.euler_order",
        )

        euler_unit = normalize_token(imu_input.get("euler_unit", ""))
        if euler_unit not in SUPPORTED_EULER_UNITS:
            issues.error(
                context,
                f"source_contract.imu_input.euler_unit must be one of {sorted(SUPPORTED_EULER_UNITS)}",
            )

        quat_order = normalize_token(imu_input.get("quat_order", ""))
        if quat_order not in SUPPORTED_QUAT_ORDERS:
            issues.error(
                context,
                f"source_contract.imu_input.quat_order must be one of {sorted(SUPPORTED_QUAT_ORDERS)}",
            )

        validate_exact_token_order(
            to_list(imu_input.get("ang_vel_order")),
            ["x", "y", "z"],
            issues,
            context,
            "source_contract.imu_input.ang_vel_order",
        )

        frame_alignment = to_list(imu_input.get("frame_alignment_rpy"))
        if len(frame_alignment) != 3:
            issues.error(context, "source_contract.imu_input.frame_alignment_rpy must contain exactly 3 items")
        else:
            for idx, value in enumerate(frame_alignment):
                try:
                    parsed = float(value)
                except Exception:
                    issues.error(
                        context,
                        f"source_contract.imu_input.frame_alignment_rpy[{idx}] is not numeric: {value}",
                    )
                    continue
                if not math.isfinite(parsed):
                    issues.error(
                        context,
                        f"source_contract.imu_input.frame_alignment_rpy[{idx}] is not finite: {value}",
                    )

    sim_base = to_dict(source_contract.get("sim_base"))
    if not sim_base:
        issues.error(context, "missing source_contract.sim_base")
    else:
        quat_source_order = normalize_token(sim_base.get("quat_source_order", ""))
        if quat_source_order != "wxyz":
            issues.error(context, "source_contract.sim_base.quat_source_order must be 'wxyz' for MuJoCo qpos")

    base_velocity_estimator = to_dict(source_contract.get("base_velocity_estimator"))
    if base_velocity_estimator:
        imu_accel_frame = normalize_token(base_velocity_estimator.get("imu_accel_frame", "body"))
        if imu_accel_frame not in SUPPORTED_BASE_VELOCITY_FRAMES:
            issues.error(
                context,
                "source_contract.base_velocity_estimator.imu_accel_frame must be 'body' or 'world'",
            )
        odom_velocity_frame = normalize_token(base_velocity_estimator.get("odom_velocity_frame", "world"))
        if odom_velocity_frame not in SUPPORTED_BASE_VELOCITY_FRAMES:
            issues.error(
                context,
                "source_contract.base_velocity_estimator.odom_velocity_frame must be 'body' or 'world'",
            )
        positive_fields = (
            "gravity_mps2",
            "input_velocity_measurement_noise",
            "odom_velocity_measurement_noise",
            "zero_velocity_measurement_noise",
            "initial_variance",
        )
        for field_name in positive_fields:
            value = float(base_velocity_estimator.get(field_name, 1.0) or 0.0)
            if not math.isfinite(value) or value <= 0.0:
                issues.error(
                    context,
                    f"source_contract.base_velocity_estimator.{field_name} must be > 0",
                )
        min_dt = float(base_velocity_estimator.get("min_dt", 0.0001) or 0.0)
        max_dt = float(base_velocity_estimator.get("max_dt", 0.05) or 0.0)
        if min_dt < 0.0 or max_dt < min_dt:
            issues.error(
                context,
                "source_contract.base_velocity_estimator requires 0 <= min_dt <= max_dt",
            )

    reference_file = to_dict(source_contract.get("reference_file"))
    if reference_enabled and required_reference_any and reference_source != "policy_outputs":
        if not reference_file:
            issues.error(context, "missing source_contract.reference_file")
        else:
            for feature_name, field_name in (
                ("reference_motion", "reference_motion_key"),
                ("reference_joint_pos", "reference_joint_pos_key"),
                ("reference_joint_vel", "reference_joint_vel_key"),
                ("reference_body_pos_w", "reference_body_pos_w_key"),
                ("reference_body_quat_w", "reference_body_quat_w_key"),
            ):
                if required_reference_features.get(feature_name, False) and not str(reference_file.get(field_name, "")).strip():
                    issues.error(context, f"source_contract.reference_file.{field_name} must be non-empty")
            body_quat_order = normalize_token(reference_file.get("body_quat_order", ""))
            if body_quat_order not in SUPPORTED_QUAT_ORDERS:
                issues.error(
                    context,
                    f"source_contract.reference_file.body_quat_order must be one of {sorted(SUPPORTED_QUAT_ORDERS)}",
                )
    elif reference_file:
        body_quat_order = normalize_token(reference_file.get("body_quat_order", ""))
        if body_quat_order not in SUPPORTED_QUAT_ORDERS:
            issues.error(
                context,
                f"source_contract.reference_file.body_quat_order must be one of {sorted(SUPPORTED_QUAT_ORDERS)}",
            )

    policy_extra_outputs = to_dict(source_contract.get("policy_extra_outputs"))
    if reference_enabled and required_reference_any and reference_source != "file":
        if not policy_extra_outputs:
            issues.error(context, "missing source_contract.policy_extra_outputs")
        else:
            for feature_name, field_name in (
                ("reference_motion", "reference_motion_key"),
                ("reference_joint_pos", "reference_joint_pos_key"),
                ("reference_joint_vel", "reference_joint_vel_key"),
                ("reference_body_pos_w", "reference_body_pos_w_key"),
                ("reference_body_quat_w", "reference_body_quat_w_key"),
            ):
                if required_reference_features.get(feature_name, False) and not str(policy_extra_outputs.get(field_name, "")).strip():
                    issues.error(context, f"source_contract.policy_extra_outputs.{field_name} must be non-empty")
            body_quat_order = normalize_token(policy_extra_outputs.get("body_quat_order", ""))
            if body_quat_order not in SUPPORTED_QUAT_ORDERS:
                issues.error(
                    context,
                    "source_contract.policy_extra_outputs.body_quat_order must be one of "
                    f"{sorted(SUPPORTED_QUAT_ORDERS)}",
                )
    elif policy_extra_outputs:
        body_quat_order = normalize_token(policy_extra_outputs.get("body_quat_order", ""))
        if body_quat_order not in SUPPORTED_QUAT_ORDERS:
            issues.error(
                context,
                "source_contract.policy_extra_outputs.body_quat_order must be one of "
                f"{sorted(SUPPORTED_QUAT_ORDERS)}",
            )


def check_reference_contract(
    section_cfg: Dict[str, Any],
    root_dir: Path,
    path_variables: Dict[str, str],
    required_reference_features: Dict[str, bool],
    reference_order: List[str],
    issues: IssueCollector,
    context: str,
) -> None:
    reference_source = normalize_token(section_cfg.get("reference_motion_source", "auto"))
    if reference_source not in SUPPORTED_REFERENCE_SOURCES:
        issues.error(
            context,
            f"reference_motion_source must be one of {sorted(SUPPORTED_REFERENCE_SOURCES)}",
        )

    body_names = [str(x) for x in to_list(section_cfg.get("reference_body_names"))]
    if body_names and len(set(body_names)) != len(body_names):
        issues.error(context, "reference_body_names contains duplicates")

    anchor_body = str(section_cfg.get("reference_anchor_body", "")).strip()
    if body_names and anchor_body and anchor_body not in body_names:
        issues.error(context, "reference_anchor_body must be listed in reference_body_names")

    if not as_bool(section_cfg.get("enable_reference_motion", False), False):
        return
    if not required_reference_source_any(required_reference_features):
        return

    if reference_source in {"file", "auto"}:
        reference_path = get_reference_motion_path(section_cfg, root_dir, path_variables)
        if not reference_path.exists():
            issues.error(context, f"reference motion file not found: {reference_path}")
            return

        if reference_path.suffix.lower() == ".npz":
            reference_file_contract = to_dict(to_dict(section_cfg.get("source_contract")).get("reference_file"))
            required_fields = []
            if required_reference_features.get("reference_motion", False):
                required_fields.append(str(reference_file_contract.get("reference_motion_key", "reference_motion")).strip())
            if required_reference_features.get("reference_joint_pos", False):
                required_fields.append(str(reference_file_contract.get("reference_joint_pos_key", "joint_pos")).strip())
            if required_reference_features.get("reference_joint_vel", False):
                required_fields.append(str(reference_file_contract.get("reference_joint_vel_key", "joint_vel")).strip())
            if required_reference_features.get("reference_body_pos_w", False):
                required_fields.append(str(reference_file_contract.get("reference_body_pos_w_key", "body_pos_w")).strip())
            if required_reference_features.get("reference_body_quat_w", False):
                required_fields.append(str(reference_file_contract.get("reference_body_quat_w_key", "body_quat_w")).strip())
            try:
                with zipfile.ZipFile(reference_path) as zf:
                    entry_names = {Path(info.filename).stem for info in zf.infolist()}
            except Exception as exc:
                issues.error(context, f"failed to parse npz reference motion file: {exc}")
                return
            for key in required_fields:
                if key and key not in entry_names:
                    issues.error(context, f"npz reference motion file is missing required key '{key}'")
            return

        if reference_path.suffix.lower() not in {".yaml", ".yml", ".json"}:
            return

        try:
            with reference_path.open("r", encoding="utf-8") as f:
                raw = yaml.safe_load(f) or {}
        except Exception as exc:
            issues.error(context, f"failed to parse structured reference motion file: {exc}")
            return

        motion_root = to_dict(raw.get("reference_motion", raw))
        file_body_names = [str(x) for x in to_list(motion_root.get("body_names"))]
        file_anchor = str(motion_root.get("anchor_body", "")).strip()
        file_quat_order = normalize_token(motion_root.get("body_quat_format", ""))
        reference_file_contract = to_dict(to_dict(section_cfg.get("source_contract")).get("reference_file"))
        configured_reference_motion_key = str(reference_file_contract.get("reference_motion_key", "reference_motion")).strip()
        configured_joint_pos_key = str(reference_file_contract.get("reference_joint_pos_key", "joint_pos")).strip()
        configured_joint_vel_key = str(reference_file_contract.get("reference_joint_vel_key", "joint_vel")).strip()
        configured_body_pos_key = str(reference_file_contract.get("reference_body_pos_w_key", "body_pos_w")).strip()
        configured_body_quat_key = str(reference_file_contract.get("reference_body_quat_w_key", "body_quat_w")).strip()

        if body_names and file_body_names and body_names != file_body_names:
            issues.error(
                context,
                "reference_body_names does not match structured reference file body_names",
            )
        if anchor_body and file_anchor and anchor_body != file_anchor:
            issues.warn(
                context,
                f"reference_anchor_body='{anchor_body}' differs from file anchor_body='{file_anchor}'; runtime currently uses file anchor_body when present",
            )

        contract_quat_order = normalize_token(reference_file_contract.get("body_quat_order", ""))
        if file_quat_order and contract_quat_order and file_quat_order != contract_quat_order:
            issues.warn(
                context,
                "reference file body_quat_format differs from source_contract.reference_file.body_quat_order; "
                "runtime uses config as source of truth",
            )

        frames = to_list(motion_root.get("frames"))
        if not frames:
            issues.error(context, "structured reference file frames is missing or empty")
            return

        required_fields = []
        if required_reference_features.get("reference_motion", False):
            required_fields.append(("reference_motion_key", configured_reference_motion_key))
        if required_reference_features.get("reference_joint_pos", False):
            required_fields.append(("reference_joint_pos_key", configured_joint_pos_key))
        if required_reference_features.get("reference_joint_vel", False):
            required_fields.append(("reference_joint_vel_key", configured_joint_vel_key))
        if required_reference_features.get("reference_body_pos_w", False):
            required_fields.append(("reference_body_pos_w_key", configured_body_pos_key))
        if required_reference_features.get("reference_body_quat_w", False):
            required_fields.append(("reference_body_quat_w_key", configured_body_quat_key))

        for frame_index, raw_frame in enumerate(frames):
            frame = to_dict(raw_frame)
            for field_name, configured_key in required_fields:
                if not configured_key:
                    continue
                raw_value = frame.get(configured_key, None)
                if raw_value is None:
                    issues.error(
                        context,
                        f"structured reference file frame[{frame_index}] is missing configured {field_name}='{configured_key}'",
                    )
                    continue
                if not to_list(raw_value):
                        issues.error(
                            context,
                            f"structured reference file frame[{frame_index}] configured {field_name}='{configured_key}' is empty",
                        )


def check_named_body_layout_contract(
    section_cfg: Dict[str, Any],
    root_dir: Path,
    path_variables: Dict[str, str],
    required_reference_features: Dict[str, bool],
    issues: IssueCollector,
    context: str,
) -> None:
    if not required_reference_features.get("named_body_layout", False):
        return

    body_names = [str(x) for x in to_list(section_cfg.get("reference_body_names"))]
    anchor_body = str(section_cfg.get("reference_anchor_body", "")).strip()
    reference_enabled = as_bool(section_cfg.get("enable_reference_motion", False), False)
    reference_source = normalize_token(section_cfg.get("reference_motion_source", "auto"))

    file_body_names: List[str] = []
    file_anchor = ""
    if reference_enabled and reference_source in {"file", "auto"}:
        reference_path = get_reference_motion_path(section_cfg, root_dir, path_variables)
        if reference_path.exists() and reference_path.suffix.lower() in {".yaml", ".yml", ".json"}:
            try:
                with reference_path.open("r", encoding="utf-8") as f:
                    raw = yaml.safe_load(f) or {}
                motion_root = to_dict(raw.get("reference_motion", raw))
                file_body_names = [str(x) for x in to_list(motion_root.get("body_names"))]
                file_anchor = str(motion_root.get("anchor_body", "")).strip()
            except Exception:
                return

    effective_body_names = file_body_names if file_body_names else body_names
    effective_anchor = file_anchor if file_anchor else anchor_body

    if not effective_body_names:
        issues.error(
            context,
            "enabled body-name-based observation terms require reference_body_names or structured reference file body_names",
        )
        return
    if not effective_anchor:
        issues.error(
            context,
            "enabled body-name-based observation terms require reference_anchor_body or structured reference file anchor_body",
        )
        return
    if effective_anchor not in effective_body_names:
        issues.error(
            context,
            f"enabled body-name-based observation terms require anchor_body '{effective_anchor}' to be present in effective body_names",
        )


def check_reference_anchor_fk_contract(
    section_cfg: Dict[str, Any],
    root_dir: Path,
    path_variables: Dict[str, str],
    issues: IssueCollector,
    context: str,
) -> None:
    source = normalize_token(section_cfg.get("reference_anchor_current_source", "base_quat"))
    if source not in {"base_quat", "fk_onnx"}:
        issues.error(context, "reference_anchor_current_source must be 'base_quat' or 'fk_onnx'")
        return
    if source != "fk_onnx":
        return

    fk_path_raw = str(section_cfg.get("reference_anchor_fk_path", "")).strip()
    fk_file_raw = str(section_cfg.get("reference_anchor_fk_file", "")).strip()
    if fk_path_raw:
        fk_path = resolve_path(fk_path_raw, root_dir, path_variables)
    elif fk_file_raw:
        fk_path = resolve_path(fk_file_raw, root_dir, path_variables)
    else:
        issues.error(context, "reference_anchor_fk_path/reference_anchor_fk_file is required for fk_onnx")
        fk_path = None
    if fk_path is not None and not fk_path.exists():
        issues.error(context, f"reference_anchor_fk ONNX file not found: {fk_path}")

    joint_indices = [as_int(x, -1) for x in to_list(section_cfg.get("reference_anchor_fk_joint_indices"))]
    if not joint_indices:
        issues.error(context, "reference_anchor_fk_joint_indices must be non-empty for fk_onnx")
    for idx, joint_index in enumerate(joint_indices):
        if joint_index < 0:
            issues.error(context, f"reference_anchor_fk_joint_indices[{idx}] must be >= 0")

    base_pos = to_list(section_cfg.get("reference_anchor_fk_base_pos"))
    if len(base_pos) != 3:
        issues.error(context, "reference_anchor_fk_base_pos must contain exactly 3 values")
    for idx, value in enumerate(base_pos):
        try:
            parsed = float(value)
        except Exception:
            issues.error(context, f"reference_anchor_fk_base_pos[{idx}] is not numeric: {value}")
            continue
        if not math.isfinite(parsed):
            issues.error(context, f"reference_anchor_fk_base_pos[{idx}] is not finite: {value}")

    for key in (
        "reference_anchor_fk_joint_angles_input_name",
        "reference_anchor_fk_base_pos_input_name",
        "reference_anchor_fk_base_quat_input_name",
        "reference_anchor_fk_output_quat_name",
    ):
        if not str(section_cfg.get(key, "")).strip():
            issues.error(context, f"{key} must be non-empty for fk_onnx")

    quat_order = normalize_token(section_cfg.get("reference_anchor_fk_output_quat_order", "wxyz"))
    if quat_order not in SUPPORTED_QUAT_ORDERS:
        issues.error(context, "reference_anchor_fk_output_quat_order must be 'wxyz' or 'xyzw'")


def parse_int_metadata(value: str) -> Optional[int]:
    try:
        return int(str(value).strip())
    except Exception:
        return None


def get_model_metadata_map(session: "ort.InferenceSession") -> Dict[str, str]:
    meta = session.get_modelmeta()
    if not meta or not hasattr(meta, "custom_metadata_map"):
        return {}
    raw = getattr(meta, "custom_metadata_map")
    if not isinstance(raw, dict):
        return {}
    out: Dict[str, str] = {}
    for key, value in raw.items():
        out[str(key)] = str(value)
    return out


def check_metadata_contract(
    custom_metadata: Dict[str, str],
    model_cfg: Dict[str, Any],
    issues: IssueCollector,
    context: str,
) -> None:
    if not as_bool(model_cfg.get("enable_metadata_check", False), False):
        return
    strict = as_bool(model_cfg.get("metadata_check_strict", True), True)

    def add_metadata_issue(message: str) -> None:
        if strict:
            issues.error(context, message)
        else:
            issues.warn(context, message)

    if not custom_metadata:
        add_metadata_issue("metadata check enabled but custom metadata map is empty")
        return

    required_keys = [str(x) for x in to_list(model_cfg.get("required_metadata_keys"))]
    for key in required_keys:
        if key and key not in custom_metadata:
            add_metadata_issue(f"missing required metadata key '{key}'")

    expected_metadata = to_dict(model_cfg.get("expected_metadata"))
    for key, expected in expected_metadata.items():
        key_str = str(key)
        expected_str = str(expected).strip()
        actual = custom_metadata.get(key_str)
        if actual is None:
            add_metadata_issue(f"missing expected metadata key '{key_str}'")
            continue
        if str(actual).strip() != expected_str:
            add_metadata_issue(
                f"metadata value mismatch for '{key_str}': expected '{expected_str}', got '{actual}'"
            )

    if "obs_dim" in custom_metadata:
        parsed = parse_int_metadata(custom_metadata["obs_dim"])
        obs_dim = as_int(model_cfg.get("obs_dim"), 0)
        if parsed is None:
            add_metadata_issue(f"metadata 'obs_dim' is not an integer: '{custom_metadata['obs_dim']}'")
        elif obs_dim > 0 and parsed != obs_dim:
            add_metadata_issue(f"metadata 'obs_dim' mismatch: expected {obs_dim}, got {parsed}")

    if "action_dim" in custom_metadata:
        parsed = parse_int_metadata(custom_metadata["action_dim"])
        action_dim = as_int(model_cfg.get("action_dim"), 0)
        if parsed is None:
            add_metadata_issue(
                f"metadata 'action_dim' is not an integer: '{custom_metadata['action_dim']}'"
            )
        elif action_dim > 0 and parsed != action_dim:
            add_metadata_issue(f"metadata 'action_dim' mismatch: expected {action_dim}, got {parsed}")

    obs_stack = as_int(model_cfg.get("obs_stack_N"), 0)
    if "obs_stack_n" in custom_metadata:
        parsed = parse_int_metadata(custom_metadata["obs_stack_n"])
        if parsed is None:
            add_metadata_issue(
                f"metadata 'obs_stack_n' is not an integer: '{custom_metadata['obs_stack_n']}'"
            )
        elif obs_stack > 0 and parsed != obs_stack:
            add_metadata_issue(f"metadata 'obs_stack_n' mismatch: expected {obs_stack}, got {parsed}")
    if "obs_stack_N" in custom_metadata:
        parsed = parse_int_metadata(custom_metadata["obs_stack_N"])
        if parsed is None:
            add_metadata_issue(
                f"metadata 'obs_stack_N' is not an integer: '{custom_metadata['obs_stack_N']}'"
            )
        elif obs_stack > 0 and parsed != obs_stack:
            add_metadata_issue(f"metadata 'obs_stack_N' mismatch: expected {obs_stack}, got {parsed}")

    onnx_inputs = to_list(model_cfg.get("onnx_inputs"))
    if not onnx_inputs and "obs_input_name" in custom_metadata:
        expected = str(model_cfg.get("obs_input_name", "obs")).strip()
        actual = str(custom_metadata["obs_input_name"]).strip()
        if expected and actual != expected:
            add_metadata_issue(
                f"metadata 'obs_input_name' mismatch: expected '{expected}', got '{actual}'"
            )
    if "action_output_name" in custom_metadata:
        expected = str(model_cfg.get("action_output_name", "actions")).strip()
        actual = str(custom_metadata["action_output_name"]).strip()
        if expected and actual != expected:
            add_metadata_issue(
                f"metadata 'action_output_name' mismatch: expected '{expected}', got '{actual}'"
            )


def normalize_runtime_shape(shape: Sequence[Any]) -> List[int]:
    normalized: List[int] = []
    for dim in list(shape or []):
        if isinstance(dim, int) and dim > 0:
            normalized.append(dim)
        else:
            normalized.append(1)
    return normalized or [1]


def has_nonbatch_dynamic_dim(shape: Sequence[Any]) -> bool:
    for idx, dim in enumerate(list(shape or [])):
        if idx == 0:
            continue
        if not isinstance(dim, int) or dim <= 0:
            return True
    return False


def element_count_from_shape(shape: Sequence[int]) -> int:
    count = 1
    for dim in shape:
        count *= max(int(dim), 1)
    return count


def validate_shape_list(shape_value: Any, issues: IssueCollector, context: str, field_name: str) -> List[int]:
    raw = to_list(shape_value)
    if not raw:
        issues.error(context, f"{field_name} must be a non-empty list")
        return []
    parsed: List[int] = []
    for idx, value in enumerate(raw):
        try:
            dim = int(value)
        except Exception:
            issues.error(context, f"{field_name}[{idx}] is not an integer: {value}")
            continue
        if dim <= 0:
            issues.error(context, f"{field_name}[{idx}] must be > 0")
            continue
        parsed.append(dim)
    return parsed


def check_onnx_contract(
    model_path: Path,
    model_cfg: Dict[str, Any],
    issues: IssueCollector,
    context: str,
    skip_onnx: bool,
) -> None:
    strict_model_io = as_bool(model_cfg.get("strict_model_io", False), False)
    obs_input_name = str(model_cfg.get("obs_input_name", "obs"))
    action_output_name = str(model_cfg.get("action_output_name", "actions"))
    enable_time_step_input = as_bool(model_cfg.get("enable_time_step_input", False), False)
    time_step_input_name = str(model_cfg.get("time_step_input_name", "time_step"))
    action_dim = as_int(model_cfg.get("action_dim"), 0)
    obs_dim = as_int(model_cfg.get("obs_dim"), 0)
    obs_stack_n = as_int(model_cfg.get("obs_stack_N"), 0)
    stacked_observation_dim = as_int(model_cfg.get("stacked_observation_dim"), 0)
    feature_dims = to_dict(model_cfg.get("feature_dims"))
    configured_inputs = [to_dict(x) for x in to_list(model_cfg.get("onnx_inputs"))]

    session = None
    inputs: List[Any] = []
    outputs: List[Any] = []
    input_names: List[str] = []
    output_names: List[str] = []

    if not skip_onnx:
        if ort is None:
            issues.error(context, "onnxruntime is not installed. Install with: pip install onnxruntime")
            return
        if not model_path.exists():
            issues.error(context, f"ONNX model file not found: {model_path}")
            return

        session_options = ort.SessionOptions()
        session_options.intra_op_num_threads = max(1, as_int(model_cfg.get("onnx_intra_threads", 1), 1))
        session_options.inter_op_num_threads = max(1, as_int(model_cfg.get("onnx_inter_threads", 1), 1))
        providers = resolve_onnxruntime_providers(model_cfg)

        try:
            session = ort.InferenceSession(
                str(model_path),
                sess_options=session_options,
                providers=providers,
            )
        except Exception:
            try:
                session = ort.InferenceSession(
                    str(model_path),
                    sess_options=session_options,
                    providers=["CPUExecutionProvider"],
                )
            except Exception as exc:
                issues.error(context, f"failed to load ONNX model: {exc}")
                return

        inputs = list(session.get_inputs())
        outputs = list(session.get_outputs())
        if not inputs or not outputs:
            issues.error(context, "invalid ONNX model IO count")
            return

        input_names = [x.name for x in inputs]
        output_names = [x.name for x in outputs]

    if configured_inputs:
        seen_configured_inputs = set()
        for idx, spec in enumerate(configured_inputs):
            spec_context = f"{context} onnx_inputs[{idx}]"
            name = str(spec.get("name", "")).strip()
            source = normalize_token(spec.get("source", "stacked_observation"))
            feature_name = str(spec.get("feature_name", "")).strip()
            feature_names = [str(x).strip() for x in to_list(spec.get("feature_names")) if str(x).strip()]
            constant_values: List[float] = []
            for const_idx, value in enumerate(to_list(spec.get("constant"))):
                try:
                    constant_values.append(float(value))
                except Exception:
                    issues.error(
                        spec_context,
                        f"constant[{const_idx}] is not numeric: {value}",
                    )

            if not name:
                issues.error(spec_context, "missing name")
                continue
            if name in seen_configured_inputs:
                issues.error(spec_context, f"duplicate input binding name '{name}'")
            seen_configured_inputs.add(name)

            if source not in SUPPORTED_ONNX_INPUT_SOURCES:
                issues.error(
                    spec_context,
                    f"source must be one of {sorted(SUPPORTED_ONNX_INPUT_SOURCES)}",
                )

            if source == "feature" and not feature_name:
                issues.error(spec_context, "feature source requires non-empty feature_name")
            if source == "feature_concat" and not feature_names:
                issues.error(spec_context, "feature_concat source requires non-empty feature_names")
            if source != "feature" and feature_name:
                issues.warn(spec_context, "feature_name is ignored unless source='feature'")
            if source != "feature_concat" and feature_names:
                issues.warn(spec_context, "feature_names is ignored unless source='feature_concat'")

            explicit_shape: List[int] = []
            if "shape" in spec:
                explicit_shape = validate_shape_list(spec.get("shape"), issues, spec_context, "shape")

            resolved_shape = list(explicit_shape)
            model_input = None
            if input_names:
                if name not in input_names:
                    issues.error(spec_context, f"configured input '{name}' not found in model inputs")
                    continue
                model_input = inputs[input_names.index(name)]
                model_shape = normalize_runtime_shape(list(model_input.shape or []))
                if explicit_shape:
                    if len(explicit_shape) != len(model_shape):
                        issues.error(
                            spec_context,
                            f"shape rank {len(explicit_shape)} does not match model rank {len(model_shape)}",
                        )
                    else:
                        for dim_idx, (cfg_dim, model_dim) in enumerate(zip(explicit_shape, model_shape)):
                            if model_dim > 0 and cfg_dim != model_dim:
                                issues.error(
                                    spec_context,
                                    f"shape[{dim_idx}]={cfg_dim} does not match model shape[{dim_idx}]={model_dim}",
                                )
                else:
                    resolved_shape = model_shape
            elif not explicit_shape:
                issues.warn(spec_context, "shape omitted; validator cannot check tensor size without loading ONNX")

            if not resolved_shape:
                continue

            target_count = element_count_from_shape(resolved_shape)
            expected_source_count: Optional[int] = None
            if source == "stacked_observation":
                if stacked_observation_dim > 0:
                    expected_source_count = stacked_observation_dim
                elif obs_dim > 0 and obs_stack_n > 0:
                    expected_source_count = obs_dim * obs_stack_n
            elif source == "observation":
                if obs_dim > 0:
                    expected_source_count = obs_dim
            elif source == "time_step":
                expected_source_count = 1
            elif source == "feature":
                if feature_name in feature_dims:
                    expected_source_count = as_int(feature_dims[feature_name], 0)
                else:
                    issues.warn(
                        spec_context,
                        f"feature_name '{feature_name}' is not in known feature dim map; size cannot be checked statically",
                    )
            elif source == "feature_concat":
                resolved_feature_count = 0
                missing_feature_dims: List[str] = []
                for item_name in feature_names:
                    if item_name == "__last_action__":
                        if action_dim > 0:
                            resolved_feature_count += action_dim
                        else:
                            missing_feature_dims.append(item_name)
                    elif item_name in feature_dims:
                        resolved_feature_count += as_int(feature_dims[item_name], 0)
                    else:
                        missing_feature_dims.append(item_name)
                if missing_feature_dims:
                    issues.warn(
                        spec_context,
                        "feature_names size cannot be checked statically for: " + ", ".join(missing_feature_dims),
                    )
                else:
                    expected_source_count = resolved_feature_count

            if source == "constant":
                if not constant_values:
                    issues.error(spec_context, "constant source requires constant values")
                if constant_values and len(constant_values) > target_count:
                    issues.error(
                        spec_context,
                        f"constant values length {len(constant_values)} exceeds target tensor size {target_count}",
                    )
                if constant_values and len(constant_values) < target_count:
                    issues.error(
                        spec_context,
                        f"constant values length {len(constant_values)} is smaller than target tensor size {target_count}",
                    )
            elif expected_source_count is not None and expected_source_count > 0:
                if expected_source_count != target_count:
                    issues.error(
                        spec_context,
                        f"source '{source}' provides {expected_source_count} values but target tensor size is {target_count}",
                    )

        if input_names:
            missing_inputs = [name for name in input_names if name not in seen_configured_inputs]
            if missing_inputs:
                issues.error(
                    context,
                    "onnx_inputs does not cover model inputs: " + ", ".join(missing_inputs),
                )
    else:
        if not obs_input_name.strip():
            issues.error(context, "obs_input_name must be non-empty when onnx_inputs is not configured")
        if enable_time_step_input and not time_step_input_name.strip():
            issues.error(context, "time_step_input_name must be non-empty when enable_time_step_input=true")

        if input_names:
            obs_input_index = input_names.index(obs_input_name) if obs_input_name in input_names else -1
            if obs_input_index < 0 and not strict_model_io:
                obs_input_index = 0
                issues.warn(
                    context,
                    f"obs input '{obs_input_name}' not found, fallback to first input '{input_names[0]}'",
                )
            if obs_input_index < 0:
                issues.error(context, f"obs input '{obs_input_name}' not found")

            timestep_input_index = (
                input_names.index(time_step_input_name) if time_step_input_name in input_names else -1
            )
            if enable_time_step_input and timestep_input_index < 0:
                issues.error(context, f"time_step input '{time_step_input_name}' not found")
            if timestep_input_index == obs_input_index:
                timestep_input_index = -1

            unknown_inputs: List[str] = []
            for idx, name in enumerate(input_names):
                if idx == obs_input_index or idx == timestep_input_index:
                    continue
                unknown_inputs.append(name)
            if unknown_inputs:
                message = "unknown model inputs: " + ", ".join(unknown_inputs)
                if strict_model_io:
                    issues.error(context, message)
                else:
                    issues.warn(context, message + " (runtime fills zeros)")

    if output_names:
        action_output_index = output_names.index(action_output_name) if action_output_name in output_names else -1
        if action_output_index < 0 and not strict_model_io:
            action_output_index = 0
            issues.warn(
                context,
                f"action output '{action_output_name}' not found, fallback to first output '{output_names[0]}'",
            )
        if action_output_index < 0:
            issues.error(context, f"action output '{action_output_name}' not found")

        for name in [str(x) for x in to_list(model_cfg.get("extra_output_names"))]:
            if name and name not in output_names:
                if strict_model_io:
                    issues.error(context, f"extra output '{name}' not found")
                else:
                    issues.warn(context, f"extra output '{name}' not found (ignored by runtime)")

        if action_output_index >= 0 and action_output_index < len(outputs) and action_dim > 0:
            raw_shape = list(outputs[action_output_index].shape or [])
            if has_nonbatch_dynamic_dim(raw_shape):
                issues.warn(
                    context,
                    f"action output shape {raw_shape} has dynamic non-batch dims; static action_dim check skipped",
                )
            else:
                shape = normalize_runtime_shape(raw_shape)
                static_count = element_count_from_shape(shape)
                if static_count < action_dim:
                    issues.error(
                        context,
                        f"action output static element count {static_count} is smaller than action_dim {action_dim}",
                    )
                elif static_count != action_dim:
                    issues.warn(
                        context,
                        f"action output static element count {static_count} differs from action_dim {action_dim}",
                    )

    if session is None:
        return

    metadata_cfg = {
        "enable_metadata_check": model_cfg.get("enable_metadata_check", False),
        "metadata_check_strict": model_cfg.get("metadata_check_strict", True),
        "required_metadata_keys": model_cfg.get("required_metadata_keys", []),
        "expected_metadata": model_cfg.get("expected_metadata", {}),
        "obs_dim": model_cfg.get("obs_dim", 0),
        "action_dim": model_cfg.get("action_dim", 0),
        "obs_stack_N": model_cfg.get("obs_stack_N", 0),
        "obs_input_name": model_cfg.get("obs_input_name", "obs"),
        "action_output_name": model_cfg.get("action_output_name", "actions"),
        "onnx_inputs": model_cfg.get("onnx_inputs", []),
    }
    custom_metadata = get_model_metadata_map(session)
    check_metadata_contract(custom_metadata, metadata_cfg, issues, context)


def merge_policy_io(base_cfg: Dict[str, Any], node: Dict[str, Any]) -> Dict[str, Any]:
    sub_io = to_dict(node.get("policy_io", node))
    merged = dict(base_cfg)
    merged["obs_input_name"] = str(sub_io.get("obs_input_name", merged.get("obs_input_name", "obs")))
    merged["action_output_name"] = str(
        sub_io.get("action_output_name", merged.get("action_output_name", "actions"))
    )
    merged["time_step_input_name"] = str(
        sub_io.get("time_step_input_name", merged.get("time_step_input_name", "time_step"))
    )
    merged["enable_time_step_input"] = as_bool(
        sub_io.get("enable_time_step_input", merged.get("enable_time_step_input", False)),
        False,
    )
    merged["strict_model_io"] = as_bool(
        sub_io.get("strict_model_io", merged.get("strict_model_io", False)),
        False,
    )
    merged["extra_output_names"] = list(
        sub_io.get("extra_output_names", merged.get("extra_output_names", []))
    )
    if "onnx_inputs" in sub_io:
        merged["onnx_inputs"] = to_list(sub_io.get("onnx_inputs"))
    if "feature_dims" in sub_io:
        merged["feature_dims"] = to_dict(sub_io.get("feature_dims"))
    merged["enable_metadata_check"] = as_bool(
        sub_io.get("enable_metadata_check", merged.get("enable_metadata_check", False)),
        False,
    )
    merged["metadata_check_strict"] = as_bool(
        sub_io.get("metadata_check_strict", merged.get("metadata_check_strict", True)),
        True,
    )
    merged["required_metadata_keys"] = list(
        sub_io.get("required_metadata_keys", merged.get("required_metadata_keys", []))
    )
    if "expected_metadata" in sub_io:
        merged["expected_metadata"] = to_dict(sub_io.get("expected_metadata"))
    return merged


def validate_profile(
    cfg_path: Path,
    root_cfg: Dict[str, Any],
    root_dir: Path,
    path_variables: Dict[str, str],
    mode_id: int,
    section_name: str,
    tag: str,
    issues: IssueCollector,
    skip_onnx: bool,
) -> None:
    context = f"profile(mode_id={mode_id}, tag={tag}, section={section_name})"
    section_cfg, _ = load_profile_section_cfg(
        cfg_path, root_cfg, path_variables, section_name, issues, context
    )
    if not section_cfg:
        return
    if "save_data_flag" in section_cfg:
        issues.error(
            context,
            "legacy save_data_flag is no longer supported; use top-level logging.enabled",
        )

    obs_dim = as_int(section_cfg.get("obs_dim"), 0)
    action_dim = as_int(section_cfg.get("action_dim"), 0)
    motor_n = as_int(section_cfg.get("motor_N"), 0)
    obs_stack_n = as_int(section_cfg.get("obs_stack_N"), 0)
    observation_stack_layout = check_observation_stack_layout(section_cfg, issues, context)

    if obs_stack_n <= 0:
        issues.error(context, "obs_stack_N must be > 0")
    if obs_dim <= 0:
        issues.error(context, "obs_dim must be > 0")
    action_order = [str(x) for x in to_list(section_cfg.get("action_joint_order"))]
    obs_order = [str(x) for x in to_list(section_cfg.get("obs_joint_order"))]
    if "policy_control_run_mode" in section_cfg:
        issues.error(
            context,
            "legacy policy_control_run_mode is no longer supported; use installed_joint_run_modes",
        )
    if "policy_control_run_modes" in section_cfg:
        issues.error(
            context,
            "legacy policy_control_run_modes is no longer supported; use installed_joint_run_modes",
        )
    if "auto_start_policy" in section_cfg:
        issues.error(
            context,
            "auto_start_policy is no longer supported; use startup_completion_action: hold|running",
        )

    policy_family = str(section_cfg.get("policy_family", "")).strip()
    if not policy_family:
        issues.error(context, "policy_family is required")
    normalized_policy_family = normalize_token(policy_family)

    startup_completion_action = normalize_token(
        section_cfg.get("startup_completion_action", "hold")
    )
    if startup_completion_action not in SUPPORTED_STARTUP_COMPLETION_ACTIONS:
        issues.error(
            context,
            "startup_completion_action must be one of "
            + str(sorted(SUPPORTED_STARTUP_COMPLETION_ACTIONS)),
        )

    solver_control_hz = as_int(section_cfg.get("solver_control_hz", 500), 0)
    if solver_control_hz <= 0:
        issues.error(context, "solver_control_hz must be > 0")

    zeroing_duration_s = float(section_cfg.get("zeroing_duration_s", 2.0) or 0.0)
    if zeroing_duration_s <= 0.0:
        issues.error(context, "zeroing_duration_s must be > 0")

    zeroing_position_tolerance = float(
        section_cfg.get("zeroing_position_tolerance", 0.05) or 0.0
    )
    if zeroing_position_tolerance < 0.0:
        issues.error(context, "zeroing_position_tolerance must be >= 0")

    zeroing_velocity_tolerance = float(
        section_cfg.get("zeroing_velocity_tolerance", 0.2) or 0.0
    )
    if zeroing_velocity_tolerance < 0.0:
        issues.error(context, "zeroing_velocity_tolerance must be >= 0")

    check_joint_order(
        action_dim,
        motor_n,
        action_order,
        obs_order,
        issues,
        context,
        policy_family=policy_family,
    )
    check_target_q_velocity_envelope(section_cfg, action_order, issues, context)
    kps_map = normalize_named_action_joint_value_map(
        section_cfg.get("kps"),
        "kps",
        action_order,
        issues,
        context,
    )
    kds_map = normalize_named_action_joint_value_map(
        section_cfg.get("kds"),
        "kds",
        action_order,
        issues,
        context,
    )
    tau_limit_map = normalize_named_action_joint_value_map(
        section_cfg.get("tau_limit"),
        "tau_limit",
        action_order,
        issues,
        context,
    )
    reference_order = check_reference_joint_order(
        motor_n,
        action_order,
        [str(x) for x in to_list(section_cfg.get("reference_joint_order"))],
        issues,
        context,
    )
    if as_int(section_cfg.get("reference_motion_step_offset"), 0) < 0:
        issues.error(context, "reference_motion_step_offset must be >= 0")
    global_joint_order = get_global_robot_joint_order(root_cfg, issues)
    joint_groups = get_joint_groups(root_cfg, global_joint_order, issues)
    if len(global_joint_order) > 30:
        issues.error("global", "robot_global_joint_order size exceeds kMotorShmSlotCount=30")
    normalize_installed_joint_run_modes(
        section_cfg.get("installed_joint_run_modes"),
        global_joint_order,
        issues,
        context,
    )
    validate_named_joints_against_global_joint_order(
        "action_joint_order", action_order, global_joint_order, issues, context
    )
    validate_named_joints_against_global_joint_order(
        "kps", list(kps_map.keys()), global_joint_order, issues, context
    )
    validate_named_joints_against_global_joint_order(
        "kds", list(kds_map.keys()), global_joint_order, issues, context
    )
    validate_named_joints_against_global_joint_order(
        "tau_limit", list(tau_limit_map.keys()), global_joint_order, issues, context
    )
    validate_named_joints_against_global_joint_order(
        "obs_joint_order",
        obs_order if obs_order else action_order,
        global_joint_order,
        issues,
        context,
    )
    validate_named_joints_against_global_joint_order(
        "reference_joint_order", reference_order, global_joint_order, issues, context
    )
    validate_robot_cfg_against_global_joint_order(section_cfg, global_joint_order, issues, context)
    validate_zero_pose_contract(section_cfg, global_joint_order, issues, context)
    manifest_path = get_manifest_path(section_cfg, root_dir, path_variables)
    manifest_terms = load_manifest_terms(manifest_path, issues, context)
    computed_features = (
        load_manifest_computed_features(manifest_path, issues, context)
        + [to_dict(x) for x in to_list(section_cfg.get("computed_features"))]
    )
    joint_order_aliases = build_joint_order_aliases(
        global_joint_order,
        action_order,
        obs_order if obs_order else action_order,
        reference_order,
    )
    check_computed_features(computed_features, issues, context, joint_order_aliases)
    required_reference_features = collect_required_reference_features(manifest_path, issues, context)
    mark_computed_feature_reference_requirements(required_reference_features, computed_features)
    augment_required_reference_features_for_policy_family(policy_family, required_reference_features)
    check_source_contract(section_cfg, required_reference_features, issues, context)
    check_reference_contract(
        section_cfg,
        root_dir,
        path_variables,
        required_reference_features,
        reference_order,
        issues,
        context,
    )
    check_named_body_layout_contract(
        section_cfg,
        root_dir,
        path_variables,
        required_reference_features,
        issues,
        context,
    )
    check_reference_anchor_fk_contract(section_cfg, root_dir, path_variables, issues, context)
    feature_dims = build_feature_dim_map(section_cfg, reference_order, computed_features)

    manifest_dim = parse_manifest_dim(manifest_path, issues, context)
    if obs_dim > 0 and manifest_dim > 0 and manifest_dim != obs_dim:
        issues.error(
            context,
            f"manifest dim {manifest_dim} does not match cfg obs_dim {obs_dim}. manifest={manifest_path}",
        )
    if section_name in ISAACLAB_LOCOMOTION_SECTIONS:
        check_isaaclab_locomotion_profile(
            section_name,
            section_cfg,
            manifest_path,
            manifest_dim,
            manifest_terms,
            observation_stack_layout,
            action_order,
            obs_order,
            issues,
            context,
        )

    policy_io_cfg = to_dict(section_cfg.get("policy_io", section_cfg))
    main_model_cfg = {
        "obs_input_name": str(policy_io_cfg.get("obs_input_name", "obs")),
        "action_output_name": str(policy_io_cfg.get("action_output_name", "actions")),
        "enable_time_step_input": as_bool(policy_io_cfg.get("enable_time_step_input", False), False),
        "time_step_input_name": str(policy_io_cfg.get("time_step_input_name", "time_step")),
        "strict_model_io": as_bool(policy_io_cfg.get("strict_model_io", False), False),
        "extra_output_names": [str(x) for x in to_list(policy_io_cfg.get("extra_output_names"))],
        "onnx_inputs": to_list(policy_io_cfg.get("onnx_inputs")),
        "enable_metadata_check": as_bool(policy_io_cfg.get("enable_metadata_check", False), False),
        "metadata_check_strict": as_bool(policy_io_cfg.get("metadata_check_strict", True), True),
        "required_metadata_keys": [str(x) for x in to_list(policy_io_cfg.get("required_metadata_keys"))],
        "expected_metadata": to_dict(policy_io_cfg.get("expected_metadata")),
        "obs_dim": obs_dim,
        "action_dim": action_dim,
        "obs_stack_N": obs_stack_n,
        "stacked_observation_dim": (64 + obs_dim * obs_stack_n) if normalize_token(policy_family) == "sonic_tracker" else 0,
        "feature_dims": feature_dims,
        "onnx_intra_threads": as_int(section_cfg.get("onnx_intra_threads", 1), 1),
        "onnx_inter_threads": as_int(section_cfg.get("onnx_inter_threads", 1), 1),
        "onnx_execution_providers": to_list(section_cfg.get("onnx_execution_providers")),
    }
    check_joint_order_mapping_fields(
        policy_io_cfg,
        "action_output",
        joint_order_aliases,
        issues,
        context + " main_model policy_io",
    )

    policy_path = get_policy_file_path(section_cfg, root_dir, path_variables)
    check_onnx_contract(policy_path, main_model_cfg, issues, context + " main_model", skip_onnx)

    enabled_sub_models = [
        to_dict(node)
        for node in to_list(section_cfg.get("sub_models"))
        if as_bool(to_dict(node).get("enabled", True), True)
    ]
    if normalized_policy_family == "sonic_tracker":
        encoder_nodes = [
            node
            for node in enabled_sub_models
            if normalize_token(node.get("name", "")) == "encoder"
        ]
        if not encoder_nodes:
            issues.error(context, "sonic_tracker requires one enabled sub_model named 'encoder'")
        elif len(encoder_nodes) > 1:
            issues.error(context, "sonic_tracker expects exactly one enabled sub_model named 'encoder'")
        else:
            encoder_action_dim = as_int(encoder_nodes[0].get("action_dim", -1), -1)
            if encoder_action_dim != 64:
                issues.error(
                    context,
                    f"sonic_tracker encoder sub_model action_dim must be 64, got {encoder_action_dim}",
                )

    for spec in to_list(section_cfg.get("external_observations")):
        node = to_dict(spec)
        name = str(node.get("name", ""))
        required = as_bool(node.get("required", False), False)
        if name and required:
            issues.warn(
                context,
                f"external_observations '{name}' sets required=true, but runtime currently pads missing data with zeros",
            )

    base_sub_cfg = dict(main_model_cfg)
    for idx, raw_sub in enumerate(to_list(section_cfg.get("sub_models"))):
        node = to_dict(raw_sub)
        if not as_bool(node.get("enabled", True), True):
            continue
        sub_name = str(node.get("name", f"sub_model_{idx}"))
        sub_context = context + f" sub_model[{sub_name}]"
        sub_io = to_dict(node.get("policy_io", node))
        check_joint_order_mapping_fields(
            sub_io,
            "action_output",
            joint_order_aliases,
            issues,
            sub_context + " policy_io",
        )
        check_joint_order_mapping_fields(
            sub_io,
            "primary_action",
            joint_order_aliases,
            issues,
            sub_context + " policy_io",
        )
        sub_cfg = merge_policy_io(base_sub_cfg, node)
        sub_action_dim = as_int(node.get("action_dim", -1), -1)
        if sub_action_dim > 0:
            sub_cfg["action_dim"] = sub_action_dim

        sub_path_raw = str(node.get("policy_path", ""))
        sub_file_raw = str(node.get("policy_file", ""))
        if sub_path_raw:
            sub_path = resolve_path(sub_path_raw, root_dir, path_variables)
        elif sub_file_raw:
            sub_path = resolve_path(sub_file_raw, root_dir, path_variables)
        else:
            issues.error(sub_context, "missing policy_path/policy_file")
            continue
        check_onnx_contract(sub_path, sub_cfg, issues, sub_context, skip_onnx)

def build_arg_parser(default_cfg: Path) -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Validate rl_cfg_jc01.yaml + observation manifest + ONNX model contracts."
    )
    parser.add_argument(
        "--rl-cfg",
        default=str(default_cfg),
        help="Path to rl_cfg_jc01.yaml",
    )
    parser.add_argument(
        "--mode-id",
        dest="mode_ids",
        action="append",
        type=int,
        default=[],
        help="Validate specific mode_id (repeatable).",
    )
    parser.add_argument(
        "--config-section",
        dest="sections",
        action="append",
        default=[],
        help="Validate specific config section name (repeatable).",
    )
    parser.add_argument(
        "--skip-onnx",
        action="store_true",
        help="Skip ONNX file/session checks (YAML/manifest only).",
    )
    parser.add_argument(
        "--fail-on-warning",
        action="store_true",
        help="Return non-zero when warnings exist.",
    )
    return parser


def main() -> int:
    default_cfg = Path(__file__).resolve().parents[2] / "config" / "rl_cfg_jc01.yaml"
    parser = build_arg_parser(default_cfg)
    args = parser.parse_args()

    cfg_path = Path(args.rl_cfg).expanduser().resolve()
    if not cfg_path.exists():
        print(f"[ERROR] rl_cfg path not found: {cfg_path}")
        return 2

    issues = IssueCollector()
    try:
        root_cfg = load_rl_cfg(cfg_path)
    except Exception as exc:
        print(f"[ERROR] failed to parse rl_cfg: {exc}")
        return 2

    try:
        path_variables = load_path_variables(root_cfg, cfg_path)
    except Exception as exc:
        print(f"[ERROR] failed to resolve path_variables: {exc}")
        return 2

    root_dir_raw = str(root_cfg.get("omnimorph_root_dir", root_cfg.get("humanoid_rl_root_dir", "")))
    if not root_dir_raw:
        issues.warn("global", "missing omnimorph_root_dir in rl_cfg, fallback to local rl_master path")
        root_dir = cfg_path.parent.parent
    else:
        configured_root = resolve_path(root_dir_raw, cfg_path.parent, path_variables)
        configured_root_error: Optional[OSError] = None
        try:
            configured_root_exists = configured_root.exists()
        except OSError as exc:
            configured_root_exists = False
            configured_root_error = exc
        if configured_root_exists:
            root_dir = configured_root
        else:
            root_dir = cfg_path.parent.parent
            if configured_root_error is not None:
                issues.warn(
                    "global",
                    f"configured omnimorph_root_dir is not accessible: {configured_root} ({configured_root_error}). "
                    f"fallback to local path: {root_dir}",
                )
            else:
                issues.warn(
                    "global",
                    f"configured omnimorph_root_dir does not exist: {configured_root}. "
                    f"fallback to local path: {root_dir}",
                )

    validate_logging_config(root_cfg, root_dir, path_variables, issues)

    specs = get_mode_profile_specs(root_cfg)
    if not specs:
        issues.error("global", "no deploy mode profiles resolved")

    config_files = get_config_file_map(root_cfg, cfg_path, path_variables, issues)
    selected_specs: List[Tuple[int, str, str]] = []
    selected_sections: Set[str] = set()
    for mode_id, section, tag in specs:
        if args.mode_ids and mode_id not in args.mode_ids:
            continue
        if args.sections and section not in args.sections:
            continue
        selected_specs.append((mode_id, section, tag))
        selected_sections.add(section)

    for section in args.sections:
        if section in selected_sections:
            continue
        if section not in config_files:
            issues.error("global", f"config section not found in config_files: '{section}'")
            continue
        selected_specs.append((-1, section, section))
        selected_sections.add(section)

    if not selected_specs:
        issues.error("global", "no profiles matched the filters")

    for mode_id, section, tag in selected_specs:
        validate_profile(
            cfg_path=cfg_path,
            root_cfg=root_cfg,
            root_dir=root_dir,
            path_variables=path_variables,
            mode_id=mode_id,
            section_name=section,
            tag=tag,
            issues=issues,
            skip_onnx=args.skip_onnx,
        )

    issues.print()
    print(
        f"[SUMMARY] errors={issues.error_count}, warnings={issues.warning_count}, profiles={len(selected_specs)}"
    )

    if issues.error_count > 0:
        return 2
    if args.fail_on_warning and issues.warning_count > 0:
        return 3
    return 0


if __name__ == "__main__":
    sys.exit(main())
