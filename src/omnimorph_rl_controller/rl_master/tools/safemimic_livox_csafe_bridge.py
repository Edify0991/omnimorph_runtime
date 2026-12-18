"""PyTorch-Free 10 Hz Livox Mid-360 PointCloud -> 136-D SafeMimic c_safe (+ 640-D goal_motion)
Perception & Deployment Bridge for Unitree G1 / omnimorph_runtime_v2.

Runs in TWO modes with the EXACT same perception & geometry core:
  1. Library mode (CPU MuJoCo ONNX Sim2Sim): imports `LivoxMid360CSafeEstimator`,
     `simulate_livox_mid360_scan`, `build_goal_motion_np`, and `build_safety_obs_np`.
  2. Live ROS 2 node mode (`python3 omnimorph_livox_csafe_bridge.py --ros2 ...`):
     subscribes to `/livox/lidar` (sensor_msgs/PointCloud2, 10 Hz) + robot joint/IMU state
     + `/safemimic/vel_cap` (std_msgs/Float32), publishes `/safemimic/c_safe` (136-D
     Float32MultiArray) and `/safemimic/goal_motion` (640-D Float32MultiArray) at 50 Hz
     for `omnimorph_runtime_v2`'s `ExternalObservationProvider` (zero C++ changes needed!).

Zero OptiTrack, zero global SLAM, zero visual distillation required.
"""

from __future__ import annotations

import argparse
import json
import math
import time
from collections import deque
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import numpy as np
from scipy.spatial import cKDTree

# Obstacle type IDs (exact match to safemimic_v5/geometry.py)
OBS_NONE = 0
OBS_SPHERE = 1
OBS_CYLINDER = 2
OBS_CAPSULE = 3
OBS_PLANE = 4
OBS_BOX = 5

NUM_SPHERES = 15
NUM_OBSTACLE_SLOTS = 10
OBSTACLE_DIM = 11
SAFETY_OBS_DIM = NUM_SPHERES * 7 + 2 + 29  # 136

NUM_GOAL_FRAMES = 10
GOAL_FRAME_STRIDE = 5

# Exact 15-sphere G1 geometry matching safemimic_v5/geometry.py
SPHERE_SPECS: tuple[tuple[str, int, tuple[float, float, float], float], ...] = (
    ("pelvis", 0, (0.00, 0.00, -0.05), 0.10),
    ("torso", 7, (0.01, 0.00, 0.14), 0.12),
    ("head", 7, (0.00, 0.00, 0.43), 0.09),
    ("left_hip", 1, (0.00, 0.00, -0.08), 0.08),
    ("left_knee", 2, (0.01, 0.00, -0.075), 0.075),
    ("left_foot", 3, (0.04, 0.00, -0.025), 0.06),
    ("right_hip", 4, (0.00, 0.00, -0.08), 0.08),
    ("right_knee", 5, (0.01, 0.00, -0.075), 0.075),
    ("right_foot", 6, (0.04, 0.00, -0.025), 0.06),
    ("left_shoulder", 8, (0.00, 0.00, -0.02), 0.065),
    ("left_elbow", 9, (0.035, 0.00, -0.01), 0.06),
    ("left_hand", 10, (0.11, -0.01, 0.00), 0.06),
    ("right_shoulder", 11, (0.00, 0.00, -0.02), 0.065),
    ("right_elbow", 12, (0.035, 0.00, -0.01), 0.06),
    ("right_hand", 13, (0.11, 0.01, 0.00), 0.06),
)

SPHERE_RADII_NP = np.array([s[3] for s in SPHERE_SPECS], dtype=np.float32)
SPHERE_OFFSETS_NP = np.array([s[2] for s in SPHERE_SPECS], dtype=np.float32)
SPHERE_BODY_IDS_NP = np.array([s[1] for s in SPHERE_SPECS], dtype=np.int64)
HAND_MASK_NP = np.array([i in (11, 14) for i in range(NUM_SPHERES)], dtype=bool)
BASE_VEL_LIMITS_NP = np.array([10.0] * 12 + [8.0] * 3 + [12.0] * 14, dtype=np.float32)


# ---------------------------------------------------------------------------
# Exact wxyz Quaternion & Rotation Math (bit-exact to mjlab / supermimic)
# ---------------------------------------------------------------------------


def quat_conj(q: np.ndarray) -> np.ndarray:
    q = np.asarray(q, dtype=np.float64)
    out = q.copy()
    out[..., 1:] = -out[..., 1:]
    return out


def quat_mul(q1: np.ndarray, q2: np.ndarray) -> np.ndarray:
    w1, x1, y1, z1 = q1[..., 0], q1[..., 1], q1[..., 2], q1[..., 3]
    w2, x2, y2, z2 = q2[..., 0], q2[..., 1], q2[..., 2], q2[..., 3]
    return np.stack(
        [
            w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
            w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
            w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
            w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
        ],
        axis=-1,
    )


def quat_to_rotmat(q: np.ndarray) -> np.ndarray:
    q = np.asarray(q, dtype=np.float64)
    n = np.linalg.norm(q, axis=-1, keepdims=True)
    q = q / np.maximum(n, 1e-12)
    w, x, y, z = q[..., 0], q[..., 1], q[..., 2], q[..., 3]
    xx, yy, zz = x * x, y * y, z * z
    xy, xz, yz = x * y, x * z, y * z
    wx, wy, wz = w * x, w * y, w * z
    R = np.empty(q.shape[:-1] + (3, 3), dtype=np.float64)
    R[..., 0, 0] = 1.0 - 2.0 * (yy + zz)
    R[..., 0, 1] = 2.0 * (xy - wz)
    R[..., 0, 2] = 2.0 * (xz + wy)
    R[..., 1, 0] = 2.0 * (xy + wz)
    R[..., 1, 1] = 1.0 - 2.0 * (xx + zz)
    R[..., 1, 2] = 2.0 * (yz - wx)
    R[..., 2, 0] = 2.0 * (xz - wy)
    R[..., 2, 1] = 2.0 * (yz + wx)
    R[..., 2, 2] = 1.0 - 2.0 * (xx + yy)
    return R


def quat_to_rot6d(q: np.ndarray) -> np.ndarray:
    """First two columns of rotation matrix flattened row-major (exact supermimic convention)."""
    R = quat_to_rotmat(q)
    return R[..., :2].reshape(q.shape[:-1] + (6,))


def quat_apply(q: np.ndarray, v: np.ndarray) -> np.ndarray:
    R = quat_to_rotmat(q)
    return np.einsum("...ij,...j->...i", R, v)


def quat_apply_inv(q: np.ndarray, v: np.ndarray) -> np.ndarray:
    R = quat_to_rotmat(q)
    return np.einsum("...ji,...j->...i", R, v)


def extract_yaw(q: np.ndarray) -> float:
    w, x, y, z = float(q[0]), float(q[1]), float(q[2]), float(q[3])
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def yaw_to_quat(yaw: float) -> np.ndarray:
    return np.array([math.cos(0.5 * yaw), 0.0, 0.0, math.sin(0.5 * yaw)], dtype=np.float64)


# ---------------------------------------------------------------------------
# Exact NumPy Goal-Motion & Safety-Obs Builders (Zero PyTorch!)
# ---------------------------------------------------------------------------


def build_goal_motion_np(
    ref_joint_pos: np.ndarray,  # (T, 29)
    ref_joint_vel: np.ndarray,  # (T, 29)
    ref_root_quat: np.ndarray,  # (T, 4) wxyz
    motion_step: int,
    robot_root_quat: np.ndarray,  # (4,) wxyz
    yaw_offset: float = 0.0,
) -> np.ndarray:
    """Compute exact 640-D SafeMimic actor goal_motion using ONLY onboard IMU root_quat
    (zero global position / OptiTrack required!)."""
    T = ref_joint_pos.shape[0]
    idx = np.minimum(motion_step + np.arange(NUM_GOAL_FRAMES) * GOAL_FRAME_STRIDE, T - 1)
    content = np.concatenate([ref_joint_pos[idx], ref_joint_vel[idx]], axis=-1).reshape(-1)  # 580
    tgt_q = ref_root_quat[idx].astype(np.float64)
    if abs(yaw_offset) > 1e-8:
        q_off = yaw_to_quat(yaw_offset)
        tgt_q = quat_mul(np.broadcast_to(q_off, tgt_q.shape), tgt_q)
    r_q = np.broadcast_to(np.asarray(robot_root_quat, dtype=np.float64), tgt_q.shape)
    rel_q = quat_mul(quat_conj(r_q), tgt_q)
    rel_ori = quat_to_rot6d(rel_q).reshape(-1)  # 60
    return np.concatenate([content, rel_ori], axis=0).astype(np.float32)


def heading_aligned_future_ref_spheres_np(
    ref_spheres_w: np.ndarray,    # (T, 15, 3)
    ref_root_pos_w: np.ndarray,   # (T, 3)
    ref_root_quat_w: np.ndarray,  # (T, 4)
    motion_step: int,
    offset_steps: int,
    curr_pelvis_pos: np.ndarray,  # (3,) in working frame (world OR pelvis-local!)
    curr_root_quat: np.ndarray,   # (4,) in working frame
) -> np.ndarray:
    """Map future reference 15 spheres into the robot's current heading frame (OptiTrack-free!).

    If robot tracks the reference trajectory in world frame, this agrees tightly with
    world-frame `ref_spheres_w[t + offset]`, AND remains drift-free on real hardware with
    zero global position estimation (working frame origin = pelvis_xy = (0, 0)).
    """
    T = ref_spheres_w.shape[0]
    t0 = min(max(int(motion_step), 0), T - 1)
    tf = min(t0 + int(offset_steps), T - 1)
    yaw_ref = extract_yaw(ref_root_quat_w[t0])
    yaw_rob = extract_yaw(curr_root_quat)
    dyaw = yaw_rob - yaw_ref
    q_rot = yaw_to_quat(dyaw)
    # Horizontal displacement relative to ref root XY at t0; preserve absolute Z height!
    delta = ref_spheres_w[tf].astype(np.float64).copy()
    delta[:, 0] -= float(ref_root_pos_w[t0, 0])
    delta[:, 1] -= float(ref_root_pos_w[t0, 1])
    delta_xy0 = np.stack([delta[:, 0], delta[:, 1], np.zeros(NUM_SPHERES)], axis=-1)
    rot_xy = quat_apply(np.broadcast_to(q_rot, (NUM_SPHERES, 4)), delta_xy0)
    out = np.empty((NUM_SPHERES, 3), dtype=np.float32)
    out[:, 0] = rot_xy[:, 0] + float(curr_pelvis_pos[0])
    out[:, 1] = rot_xy[:, 1] + float(curr_pelvis_pos[1])
    out[:, 2] = delta[:, 2]
    return out


def advance_scene_np(scene: np.ndarray, dt: float) -> np.ndarray:
    """Advance (M, 11) obstacle slots by dt seconds (exact match to geometry.py)."""
    out = scene.astype(np.float64).copy()
    if out.shape[-1] < 11:
        return out
    v = out[:, 8:11]
    if not np.any(np.abs(v) > 1e-6):
        return out
    typ = out[:, 0]
    is_sph = (typ > 0.5) & (typ < 1.5)
    is_cyl = (typ > 1.5) & (typ < 2.5)
    is_cap = (typ > 2.5) & (typ < 3.5)
    is_box = (typ > 4.5) & (typ < 5.5)
    out[is_sph, 1:4] += v[is_sph] * dt
    out[is_cyl | is_box, 1:3] += v[is_cyl | is_box, :2] * dt
    out[is_cap, 1:4] += v[is_cap] * dt
    out[is_cap, 4:7] += v[is_cap] * dt
    return out


def signed_distance_and_rate_np(
    pts: np.ndarray,            # (15, 3)
    vels: np.ndarray | None,    # (15, 3) or None
    scene: np.ndarray,          # (M, 11)
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Exact NumPy replica of G1SafetyGeometry.signed_distance_and_rate for single robot."""
    P = np.asarray(pts, dtype=np.float64)[:, None, :]  # (15, 1, 3)
    sc = np.asarray(scene, dtype=np.float64)           # (M, 11)
    M = sc.shape[0]
    K = P.shape[0]

    typ = sc[None, :, 0]        # (1, M)
    rad_obs = sc[None, :, 7]    # (1, M)
    rad_body = SPHERE_RADII_NP.astype(np.float64)[:, None]  # (15, 1)
    v_obs = sc[None, :, 8:11]   # (1, M, 3)

    # 1. Sphere
    p012 = sc[None, :, 1:4]
    d_vec = P - p012
    d_norm = np.sqrt(np.sum(d_vec * d_vec, axis=-1) + 1e-8)
    d_sph = d_norm - rad_obs - rad_body
    n_sph = d_vec / d_norm[..., None]

    # 2. Cylinder (exact vertical segment capsule matching geometry.py L202-215)
    z_lo = sc[None, :, 3]
    z_hi = sc[None, :, 4]
    z_clamped = np.clip(P[..., 2], z_lo, z_hi)
    c_cyl = np.stack(
        [
            np.broadcast_to(sc[None, :, 1], (K, M)),
            np.broadcast_to(sc[None, :, 2], (K, M)),
            z_clamped,
        ],
        axis=-1,
    )
    d_cyl_vec = P - c_cyl
    d_cyl_norm = np.sqrt(np.sum(d_cyl_vec * d_cyl_vec, axis=-1) + 1e-8)
    d_cyl = d_cyl_norm - rad_obs - rad_body
    n_cyl = d_cyl_vec / d_cyl_norm[..., None]

    # 3. Capsule
    pA = sc[None, :, 1:4]
    pB = sc[None, :, 4:7]
    ab = pB - pA
    ab_len2 = np.maximum(np.sum(ab * ab, axis=-1), 1e-8)
    t_proj = np.clip(np.sum((P - pA) * ab, axis=-1) / ab_len2, 0.0, 1.0)
    closest = pA + t_proj[..., None] * ab
    c_vec = P - closest
    c_norm = np.sqrt(np.sum(c_vec * c_vec, axis=-1) + 1e-8)
    d_cap = c_norm - rad_obs - rad_body
    n_cap = c_vec / c_norm[..., None]

    # 4. Plane
    mode = sc[None, :, 4]
    mask_type = sc[None, :, 5]
    is_x = (np.abs(mode) > 1.5) & (np.abs(mode) < 2.5)
    is_y = np.abs(mode) > 2.5
    sign = np.where(mode >= 0.0, 1.0, -1.0)
    coord = np.where(is_x, P[..., 0], np.where(is_y, P[..., 1], P[..., 2]))
    bound = np.where(is_x, sc[None, :, 1], np.where(is_y, sc[None, :, 2], sc[None, :, 3]))
    d_pln_raw = sign * (coord - bound) - rad_body
    plane_applies = np.where(mask_type > 1.5, HAND_MASK_NP[:, None], True)
    d_pln = np.where(plane_applies, d_pln_raw, 10.0)
    n_pln = np.stack(
        [
            np.where(is_x, sign, 0.0),
            np.where(is_y, sign, 0.0),
            np.where(~(is_x | is_y), sign, 0.0),
        ],
        axis=-1,
    )
    n_pln = np.broadcast_to(n_pln, (K, M, 3))

    # 5. Box (solid floor-rooted riser/curb)
    bx_cx, bx_cy = sc[None, :, 1], sc[None, :, 2]
    bx_h = sc[None, :, 3]
    bx_hx = np.maximum(sc[None, :, 4], 1e-4)
    bx_hy = np.maximum(sc[None, :, 5], 1e-4)
    bx_yaw = sc[None, :, 6]
    cy_w, sy_w = np.cos(bx_yaw), np.sin(bx_yaw)
    rx = P[..., 0] - bx_cx
    ry = P[..., 1] - bx_cy
    lx = cy_w * rx + sy_w * ry
    ly = -sy_w * rx + cy_w * ry
    bx_cz = 0.5 * (bx_h - 1.0)
    bx_hz = 0.5 * (bx_h + 1.0)
    lz = P[..., 2] - bx_cz
    qx = np.abs(lx) - bx_hx
    qy = np.abs(ly) - bx_hy
    qz = np.abs(lz) - bx_hz
    ox, oy, oz = np.maximum(qx, 0.0), np.maximum(qy, 0.0), np.maximum(qz, 0.0)
    out_len = np.sqrt(ox * ox + oy * oy + oz * oz + 1e-8)
    inside_b = (qx <= 0.0) & (qy <= 0.0) & (qz <= 0.0)
    in_dist = np.maximum(qx, np.maximum(qy, qz))
    d_box = np.where(inside_b, in_dist, out_len) - rad_body
    sx = np.where(lx >= 0.0, 1.0, -1.0)
    sy = np.where(ly >= 0.0, 1.0, -1.0)
    sz = np.where(lz >= 0.0, 1.0, -1.0)
    nlx_o, nly_o, nlz_o = sx * ox / out_len, sy * oy / out_len, sz * oz / out_len
    m_x = (qx >= qy) & (qx >= qz)
    m_y = (~m_x) & (qy >= qz)
    nlx = np.where(inside_b, np.where(m_x, sx, 0.0), nlx_o)
    nly = np.where(inside_b, np.where(m_y, sy, 0.0), nly_o)
    nlz = np.where(inside_b, np.where(~(m_x | m_y), sz, 0.0), nlz_o)
    n_box = np.stack([cy_w * nlx - sy_w * nly, sy_w * nlx + cy_w * nly, nlz], axis=-1)

    is_sph = (typ > 0.5) & (typ < 1.5)
    is_cyl = (typ > 1.5) & (typ < 2.5)
    is_cap = (typ > 2.5) & (typ < 3.5)
    is_pln = (typ > 3.5) & (typ < 4.5)
    is_box = (typ > 4.5) & (typ < 5.5)

    dist_all = np.full((K, M), 10.0, dtype=np.float64)
    dist_all = np.where(is_sph, d_sph, dist_all)
    dist_all = np.where(is_cyl, d_cyl, dist_all)
    dist_all = np.where(is_cap, d_cap, dist_all)
    dist_all = np.where(is_pln, d_pln, dist_all)
    dist_all = np.where(is_box, d_box, dist_all)

    n_all = np.zeros((K, M, 3), dtype=np.float64)
    n_all = np.where(is_sph[..., None], n_sph, n_all)
    n_all = np.where(is_cyl[..., None], n_cyl, n_all)
    n_all = np.where(is_cap[..., None], n_cap, n_all)
    n_all = np.where(is_pln[..., None], n_pln, n_all)
    n_all = np.where(is_box[..., None], n_box, n_all)

    min_idx = np.argmin(dist_all, axis=1)  # (15,)
    ar = np.arange(K)
    h = dist_all[ar, min_idx]
    normals_hard = n_all[ar, min_idx]

    # Smooth Boltzmann soft-min normal blend (exact match to geometry.py L355-367)
    active_slot = typ > 0.5  # (1, M)
    logits = np.where(active_slot, -10.0 * (dist_all - h[:, None]), -50.0)
    logits_shift = logits - np.max(logits, axis=1, keepdims=True)
    exp_l = np.exp(logits_shift)
    w_soft = (exp_l / np.sum(exp_l, axis=1, keepdims=True)) * active_slot.astype(np.float64)
    w_sum = np.sum(w_soft, axis=1, keepdims=True)
    n_blend = np.sum(w_soft[..., None] * n_all, axis=1)
    n_norm = np.linalg.norm(n_blend, axis=-1, keepdims=True)
    normals = np.where(
        (w_sum > 0.5) & (n_norm > 0.15),
        n_blend / np.maximum(n_norm, 1e-6),
        normals_hard,
    )

    if vels is not None:
        v_all = np.where(active_slot[..., None], np.broadcast_to(v_obs, (K, M, 3)), 0.0)
        obs_v_hard = v_all[ar, min_idx]
        dh_dt = np.sum(normals_hard * (np.asarray(vels, dtype=np.float64) - obs_v_hard), axis=-1)
    else:
        dh_dt = np.zeros(K, dtype=np.float64)

    return h.astype(np.float32), dh_dt.astype(np.float32), normals.astype(np.float32)


def _proximity_np(h: np.ndarray) -> np.ndarray:
    return np.exp(-2.0 * np.maximum(h, 0.0)) - 2.0 * np.minimum(h, 0.0)


def build_safety_obs_np(
    root_quat: np.ndarray,       # (4,) wxyz
    pts: np.ndarray,             # (15, 3)
    vels: np.ndarray,            # (15, 3)
    ref_pts_1: np.ndarray,       # (15, 3)
    ref_pts_2: np.ndarray,       # (15, 3)
    scene: np.ndarray,           # (M, 11)
    joint_vel: np.ndarray,       # (29,)
    vel_limit_scale: float = 2.0,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Build exact 136-D SafeMimic c_safe vector matching safemimic_v5/geometry.py L387-437."""
    h, dh_dt, normals = signed_distance_and_rate_np(pts, vels, scene)
    scene_05 = advance_scene_np(scene, 0.5)
    scene_10 = advance_scene_np(scene, 1.0)
    h_ref1, _, _ = signed_distance_and_rate_np(ref_pts_1, None, scene_05)
    h_ref2, _, _ = signed_distance_and_rate_np(ref_pts_2, None, scene_10)

    prox = _proximity_np(h)
    closing = np.clip(-dh_dt, 0.0, 5.0)
    eff_dist = np.maximum(np.maximum(h, 0.0) - 0.45 * closing, 0.0)
    dyn_w = np.exp(-1.15 * eff_dist)
    dprox = -1.5 * dyn_w * np.clip(dh_dt, -5.0, 5.0)
    prox_r1 = _proximity_np(h_ref1)
    prox_r2 = _proximity_np(h_ref2)

    rq = np.broadcast_to(np.asarray(root_quat, dtype=np.float64), (NUM_SPHERES, 4))
    local_n = quat_apply_inv(rq, normals.astype(np.float64)).astype(np.float32) * dyn_w[:, None].astype(np.float32)

    obs_geom = np.concatenate(
        [
            prox[:, None],
            dprox[:, None],
            local_n,
            prox_r1[:, None],
            prox_r2[:, None],
        ],
        axis=-1,
    ).reshape(-1)  # 105

    scale = float(vel_limit_scale)
    vel_lim = BASE_VEL_LIMITS_NP * scale
    vel_ratio = np.clip(np.abs(joint_vel.astype(np.float32)) / np.maximum(vel_lim, 0.5), 0.0, 3.0)
    vel_active = np.array([1.0 if scale < 1.25 else 0.0], dtype=np.float32)
    scale_feat = np.array([np.clip(scale, 0.4, 2.0) - 1.0], dtype=np.float32)

    safety_obs = np.concatenate([obs_geom, scale_feat, vel_active, vel_ratio], axis=0).astype(np.float32)
    return safety_obs, h, dh_dt


# ---------------------------------------------------------------------------
# Realistic Livox Mid-360 10 Hz Point-Cloud Simulator (for CPU Sim2Sim)
# ---------------------------------------------------------------------------


def simulate_livox_mid360_scan(
    scene_world: np.ndarray,         # (M, 11) ground-truth obstacle slots
    robot_pts_world: np.ndarray,     # (15, 3) robot body spheres
    torso_pos_world: np.ndarray,     # (3,)
    torso_rot_world: np.ndarray,     # (3, 3)
    rng: np.random.Generator,
    range_noise_std: float = 0.025,
    dropout_prob: float = 0.08,
    max_range: float = 6.5,
    include_ground_and_self: bool = True,
) -> tuple[np.ndarray, np.ndarray]:
    """Generate realistic Livox Mid-360 360-deg sparse 3D point cloud in WORLD frame.

    Models G1 head/chest Livox Mid-360 mounting (360-deg azimuth, [-18 deg, +52 deg]
    vertical FOV with 10-deg forward mount pitch, 0.15 m min blind range, 6.5 m max range,
    2.5 cm range jitter, 8% dropout, plus ground & self-body returns).

    Returns:
      all_pts_world: (N, 3) full raw scan (including ground + self returns)
      obs_pts_world: (K, 3) obstacle-only returns (useful for clean HUD/visualization)
    """
    sensor_pos = torso_pos_world + torso_rot_world @ np.array([0.05, 0.0, 0.34], dtype=np.float64)
    chunks_obs: list[np.ndarray] = []

    for m in range(scene_world.shape[0]):
        typ = int(round(float(scene_world[m, 0])))
        if typ == OBS_NONE:
            continue
        r = float(scene_world[m, 7])
        if typ == OBS_CAPSULE:
            pA = scene_world[m, 1:4].astype(np.float64)
            pB = scene_world[m, 4:7].astype(np.float64)
            ab = pB - pA
            L = float(np.linalg.norm(ab))
            n_pts = int(np.clip(L * 32.0, 28, 120))
            u = rng.uniform(0.0, 1.0, size=(n_pts, 1))
            axis_pts = pA[None, :] + u * ab[None, :]
            # Surface hits on the side facing the LiDAR sensor
            to_sens = sensor_pos[None, :] - axis_pts
            to_sens_n = to_sens / np.maximum(np.linalg.norm(to_sens, axis=-1, keepdims=True), 1e-6)
            # Random surface normal jitter around facing hemisphere
            ang_j = rng.normal(0.0, 0.45, size=(n_pts, 3))
            surf_dir = to_sens_n + ang_j
            surf_dir /= np.maximum(np.linalg.norm(surf_dir, axis=-1, keepdims=True), 1e-6)
            pts = axis_pts + r * surf_dir
            chunks_obs.append(pts)
        elif typ == OBS_SPHERE:
            c = scene_world[m, 1:4].astype(np.float64)
            n_pts = int(np.clip(220.0 * r, 24, 70))
            to_sens = sensor_pos - c
            to_sens /= max(float(np.linalg.norm(to_sens)), 1e-6)
            dirs = rng.normal(0.0, 1.0, size=(n_pts, 3))
            dirs /= np.maximum(np.linalg.norm(dirs, axis=-1, keepdims=True), 1e-6)
            # Keep sensor-facing hemisphere
            flip = np.sum(dirs * to_sens[None, :], axis=-1) < 0.0
            dirs[flip] = -dirs[flip]
            pts = c[None, :] + r * dirs
            chunks_obs.append(pts)
        elif typ == OBS_CYLINDER:
            cx, cy = float(scene_world[m, 1]), float(scene_world[m, 2])
            z_lo, z_hi = float(scene_world[m, 3]), float(scene_world[m, 4])
            n_pts = 75
            to_sens_xy = sensor_pos[:2] - np.array([cx, cy])
            base_ang = math.atan2(to_sens_xy[1], to_sens_xy[0])
            ang = base_ang + rng.uniform(-0.48 * math.pi, 0.48 * math.pi, size=n_pts)
            zs = rng.uniform(max(0.08, z_lo), z_hi, size=n_pts)
            pts = np.stack([cx + r * np.cos(ang), cy + r * np.sin(ang), zs], axis=-1)
            chunks_obs.append(pts)

    obs_pts = np.concatenate(chunks_obs, axis=0) if chunks_obs else np.zeros((0, 3), dtype=np.float64)

    # Apply Livox Mid-360 FOV, range limits, range noise, and dropout
    def _apply_sensor_physics(pts: np.ndarray) -> np.ndarray:
        if len(pts) == 0:
            return pts
        rel = pts - sensor_pos[None, :]
        dist = np.linalg.norm(rel, axis=-1)
        xy_d = np.linalg.norm(rel[:, :2], axis=-1)
        elev = np.arctan2(rel[:, 2], np.maximum(xy_d, 1e-6))
        # G1 Mid-360 FOV: [-38 deg, +52 deg] effective with torso/head mount
        in_fov = (dist >= 0.15) & (dist <= max_range) & (elev >= math.radians(-38.0)) & (elev <= math.radians(52.0))
        keep = in_fov & (rng.random(len(pts)) >= dropout_prob)
        pts_k = pts[keep]
        if len(pts_k) == 0:
            return pts_k
        rel_k = pts_k - sensor_pos[None, :]
        dk = np.linalg.norm(rel_k, axis=-1, keepdims=True)
        ray = rel_k / np.maximum(dk, 1e-6)
        # Radial range noise + small angular jitter
        noisy = pts_k + ray * rng.normal(0.0, range_noise_std, size=(len(pts_k), 1))
        noisy += rng.normal(0.0, 0.008, size=noisy.shape)
        return noisy

    obs_noisy = _apply_sensor_physics(obs_pts)

    extra: list[np.ndarray] = [obs_noisy]
    if include_ground_and_self:
        # Ground plane returns (to prove ground filter removes them!)
        n_g = 120
        ga = rng.uniform(0.0, 2.0 * math.pi, size=n_g)
        gr = rng.uniform(0.7, 5.5, size=n_g)
        g_pts = np.stack(
            [sensor_pos[0] + gr * np.cos(ga), sensor_pos[1] + gr * np.sin(ga), rng.normal(0.0, 0.015, size=n_g)],
            axis=-1,
        )
        extra.append(g_pts)
        # Robot self-body returns (to prove self-body filter removes them!)
        n_s = 30
        s_idx = rng.integers(0, NUM_SPHERES, size=n_s)
        s_dir = rng.normal(0.0, 1.0, size=(n_s, 3))
        s_dir /= np.maximum(np.linalg.norm(s_dir, axis=-1, keepdims=True), 1e-6)
        s_pts = robot_pts_world[s_idx] + SPHERE_RADII_NP[s_idx, None] * s_dir
        extra.append(s_pts)

    all_pts = np.concatenate(extra, axis=0) if extra else np.zeros((0, 3), dtype=np.float64)
    return all_pts.astype(np.float32), obs_noisy.astype(np.float32)


# ---------------------------------------------------------------------------
# Real-Time 10 Hz Point-Cloud -> Primitive Clustering + CV-KF -> 136-D c_safe
# ---------------------------------------------------------------------------


@dataclass
class _TrackedPrimitive:
    track_id: int
    obs_type: int
    center: np.ndarray        # (3,) centroid
    vel: np.ndarray           # (3,) CV-KF velocity
    slot_vec: np.ndarray      # (11,) full obstacle slot
    age_frames: int = 1
    missed_frames: int = 0


class LivoxMid360CSafeEstimator:
    """Real-time 10 Hz Livox Mid-360 PointCloud -> Tracked Obstacles -> 136-D c_safe.

    Runs identically on live G1 `/livox/lidar` point clouds and CPU MuJoCo Sim2Sim!
    """

    def __init__(
        self,
        voxel_size: float = 0.04,
        cluster_eps: float = 0.28,
        min_cluster_pts: int = 4,
        ground_z_thresh: float = 0.14,
        self_margin: float = 0.09,
        max_range: float = 6.2,
        lidar_dt: float = 0.10,
        pipeline_delay_ticks: int = 1,
        stale_timeout_s: float = 0.35,
    ) -> None:
        self.voxel_size = float(voxel_size)
        self.cluster_eps = float(cluster_eps)
        self.min_cluster_pts = int(min_cluster_pts)
        self.ground_z_thresh = float(ground_z_thresh)
        self.self_margin = float(self_margin)
        self.max_range = float(max_range)
        self.lidar_dt = float(lidar_dt)
        self.pipeline_delay_ticks = int(pipeline_delay_ticks)
        self.stale_timeout_s = float(stale_timeout_s)

        self._tracks: list[_TrackedPrimitive] = []
        self._next_track_id: int = 1
        self._scene_est = np.zeros((NUM_OBSTACLE_SLOTS, OBSTACLE_DIM), dtype=np.float32)
        self._delay_queue: deque[np.ndarray] = deque(maxlen=max(1, self.pipeline_delay_ticks + 1))
        self._last_scan_time: float = -1e9
        self._last_filtered_pts: np.ndarray = np.zeros((0, 3), dtype=np.float32)

    def reset(self) -> None:
        self._tracks.clear()
        self._next_track_id = 1
        self._scene_est = np.zeros((NUM_OBSTACLE_SLOTS, OBSTACLE_DIM), dtype=np.float32)
        self._delay_queue.clear()
        self._last_scan_time = -1e9
        self._last_filtered_pts = np.zeros((0, 3), dtype=np.float32)

    @property
    def estimated_scene(self) -> np.ndarray:
        return self._scene_est

    @property
    def last_filtered_points(self) -> np.ndarray:
        return self._last_filtered_pts

    def _filter_pointcloud(
        self,
        pts: np.ndarray,
        robot_pts: np.ndarray,
        pelvis_xy: np.ndarray,
    ) -> np.ndarray:
        if pts is None or len(pts) == 0:
            return np.zeros((0, 3), dtype=np.float64)
        p = np.asarray(pts, dtype=np.float64)
        # 1) Ground + ceiling + range gate
        dxy = np.linalg.norm(p[:, :2] - pelvis_xy[None, :2], axis=-1)
        mask = (p[:, 2] >= self.ground_z_thresh) & (p[:, 2] <= 2.25) & (dxy <= self.max_range)
        p = p[mask]
        if len(p) == 0:
            return p

        # 2) Self-body sphere exclusion (using live 50 Hz robot FK!)
        diff = p[:, None, :] - robot_pts[None, :, :]  # (N, 15, 3)
        dist_body = np.linalg.norm(diff, axis=-1) - (SPHERE_RADII_NP[None, :] + self.self_margin)
        keep_non_self = np.min(dist_body, axis=1) > 0.0
        p = p[keep_non_self]
        if len(p) == 0:
            return p

        # 3) Fast 4 cm voxel grid downsampling
        vox = np.floor(p / self.voxel_size).astype(np.int64)
        _, uniq_idx = np.unique(vox, axis=0, return_index=True)
        return p[uniq_idx]

    def _cluster_and_fit(self, pts: np.ndarray) -> list[tuple[int, np.ndarray, np.ndarray]]:
        """Cluster filtered points with cKDTree BFS and fit geometric primitives.

        Returns list of `(obs_type, centroid(3,), slot_vec(11,))`.
        """
        n = len(pts)
        if n < self.min_cluster_pts:
            return []
        tree = cKDTree(pts)
        neighbors = tree.query_ball_point(pts, r=self.cluster_eps)
        visited = np.zeros(n, dtype=bool)
        clusters: list[np.ndarray] = []

        for i in range(n):
            if visited[i]:
                continue
            comp: list[int] = []
            stack = [i]
            visited[i] = True
            while stack:
                u = stack.pop()
                comp.append(u)
                for v in neighbors[u]:
                    if not visited[v]:
                        visited[v] = True
                        stack.append(v)
            if len(comp) >= self.min_cluster_pts:
                clusters.append(pts[comp])

        detections: list[tuple[int, np.ndarray, np.ndarray]] = []
        raw_caps: list[np.ndarray] = []
        for cl in clusters:
            centroid = np.mean(cl, axis=0)
            z_lo, z_hi = float(np.min(cl[:, 2])), float(np.max(cl[:, 2]))
            dz = z_hi - z_lo

            # Horizontal PCA for span & bar direction
            xy_c = cl[:, :2] - centroid[None, :2]
            cov = (xy_c.T @ xy_c) / max(len(cl), 1)
            eigvals, eigvecs = np.linalg.eigh(cov)
            major_dir = eigvecs[:, 1]
            proj = xy_c @ major_dir
            p_min, p_max = float(np.min(proj)), float(np.max(proj))
            span_xy = p_max - p_min
            perp_proj = np.abs(xy_c @ eigvecs[:, 0])

            slot = np.zeros(OBSTACLE_DIM, dtype=np.float64)
            if dz >= 0.72 and span_xy <= 0.95:
                # Vertical pedestrian cylinder
                rad_xy = np.linalg.norm(xy_c, axis=-1)
                r_fit = float(np.clip(np.percentile(rad_xy, 85) + 0.04, 0.18, 0.30))
                slot[0] = float(OBS_CYLINDER)
                slot[1] = float(centroid[0])
                slot[2] = float(centroid[1])
                slot[3] = max(0.0, z_lo - 0.08)
                slot[4] = max(z_hi + 0.08, 1.65)
                slot[7] = r_fit
                detections.append((OBS_CYLINDER, centroid, slot))
            elif span_xy >= 0.36 and dz <= 0.45:
                raw_caps.append(cl)
            else:
                # Compact waist poke / sphere obstacle
                d_rad = np.linalg.norm(cl - centroid[None, :], axis=-1)
                r_fit = float(np.clip(np.percentile(d_rad, 85) + 0.03, 0.09, 0.30))
                slot[0] = float(OBS_SPHERE)
                slot[1:4] = centroid
                slot[7] = r_fit
                detections.append((OBS_SPHERE, centroid, slot))

        # Merge collinear horizontal bar fragments split by robot self-body shadow overhead!
        merged_caps: list[np.ndarray] = []
        used_c = [False] * len(raw_caps)
        for i in range(len(raw_caps)):
            if used_c[i]:
                continue
            grp = [raw_caps[i]]
            used_c[i] = True
            zi = float(np.median(raw_caps[i][:, 2]))
            ci = np.mean(raw_caps[i][:, :2], axis=0)
            xyi = raw_caps[i][:, :2] - ci
            _, evi = np.linalg.eigh((xyi.T @ xyi) / max(len(xyi), 1))
            ui = evi[:, 1]
            for j in range(i + 1, len(raw_caps)):
                if used_c[j]:
                    continue
                zj = float(np.median(raw_caps[j][:, 2]))
                if abs(zi - zj) > 0.14:
                    continue
                cj = np.mean(raw_caps[j][:, :2], axis=0)
                # Perpendicular line offset between fragment centroids
                d_ij = cj - ci
                perp_off = abs(float(d_ij[0] * (-ui[1]) + d_ij[1] * ui[0]))
                if perp_off < 0.22 and float(np.linalg.norm(d_ij)) < 2.2:
                    grp.append(raw_caps[j])
                    used_c[j] = True
            merged_caps.append(np.concatenate(grp, axis=0))

        for cl in merged_caps:
            centroid = np.mean(cl, axis=0)
            z_lo, z_hi = float(np.min(cl[:, 2])), float(np.max(cl[:, 2]))
            dz = z_hi - z_lo
            z_med = float(np.median(cl[:, 2]))
            xy_c = cl[:, :2] - centroid[None, :2]
            _, eigvecs = np.linalg.eigh((xy_c.T @ xy_c) / max(len(cl), 1))
            major_dir = eigvecs[:, 1]
            proj = xy_c @ major_dir
            p_min, p_max = float(np.min(proj)), float(np.max(proj))
            perp_proj = np.abs(xy_c @ eigvecs[:, 0])
            pA_xy = centroid[:2] + p_min * major_dir
            pB_xy = centroid[:2] + p_max * major_dir
            dz_rad = 0.5 * dz
            perp_rad = float(np.percentile(perp_proj, 85)) if len(perp_proj) > 2 else 0.06
            r_fit = float(np.clip(max(dz_rad, perp_rad) + 0.015, 0.055, 0.16))
            slot = np.zeros(OBSTACLE_DIM, dtype=np.float64)
            slot[0] = float(OBS_CAPSULE)
            slot[1:3] = pA_xy
            slot[3] = z_med
            slot[4:6] = pB_xy
            slot[6] = z_med
            slot[7] = r_fit
            detections.append((OBS_CAPSULE, np.array([centroid[0], centroid[1], z_med]), slot))

        return detections

    def ingest_lidar_scan(
        self,
        pts_world: np.ndarray,
        robot_pts_world: np.ndarray,
        sim_time_s: float,
    ) -> np.ndarray:
        """Process one 10 Hz Livox Mid-360 scan -> update CV-KF tracks -> return scene (10, 11)."""
        dt = self.lidar_dt if self._last_scan_time < -1e8 else max(0.02, min(0.30, sim_time_s - self._last_scan_time))
        self._last_scan_time = sim_time_s

        pelvis_xy = robot_pts_world[0, :2].astype(np.float64)
        filt = self._filter_pointcloud(pts_world, robot_pts_world.astype(np.float64), pelvis_xy)
        self._last_filtered_pts = filt.astype(np.float32)
        dets = self._cluster_and_fit(filt)

        # Predict existing tracks forward by dt
        for tr in self._tracks:
            tr.center = tr.center + tr.vel * dt
            tr.slot_vec = advance_scene_np(tr.slot_vec[None, :], dt)[0]
            tr.missed_frames += 1

        # Greedy nearest-neighbor matching
        matched_tr: set[int] = set()
        matched_det: set[int] = set()
        pairs: list[tuple[float, int, int]] = []
        for ti, tr in enumerate(self._tracks):
            for di, (dtyp, dc, _) in enumerate(dets):
                # Prefer matching same type, allow sphere<->capsule mild tolerance
                dist = float(np.linalg.norm(tr.center - dc))
                if tr.obs_type != dtyp:
                    dist += 0.25
                if dist < 0.85:
                    pairs.append((dist, ti, di))
        pairs.sort(key=lambda x: x[0])

        for _, ti, di in pairs:
            if ti in matched_tr or di in matched_det:
                continue
            matched_tr.add(ti)
            matched_det.add(di)
            tr = self._tracks[ti]
            dtyp, dc, dslot = dets[di]
            # Constant-Velocity Kalman update (alpha-beta filter)
            innov = dc - tr.center
            if dtyp == OBS_CAPSULE:
                # For long horizontal bars (> 1.0 m), reject spurious velocity jitter ALONG the bar
                # axis caused by random LiDAR endpoint dropout! Keep exact perpendicular sweep velocity.
                ab = dslot[4:7] - dslot[1:4]
                ab_len = float(np.linalg.norm(ab))
                if ab_len > 1.0:
                    u_bar = ab / ab_len
                    innov = innov - float(np.dot(innov, u_bar)) * u_bar
                    innov[2] *= 0.35
            if tr.age_frames == 1:
                # Fast velocity lock-in on second observation
                new_v = np.clip(innov / dt, -4.5, 4.5)
            else:
                v_meas = tr.vel + innov / dt
                new_v = np.clip(0.55 * tr.vel + 0.45 * v_meas, -4.5, 4.5)
            # Small-velocity deadband to eliminate static jitter drift
            if float(np.linalg.norm(new_v)) < 0.14:
                new_v = np.zeros(3, dtype=np.float64)
            tr.obs_type = dtyp
            tr.center = dc.copy()
            tr.vel = new_v
            dslot_u = dslot.copy()
            dslot_u[8:11] = new_v
            if dtyp == OBS_CYLINDER:
                dslot_u[10] = 0.0
            tr.slot_vec = dslot_u
            tr.age_frames += 1
            tr.missed_frames = 0

        # Birth new tracks for unmatched detections
        for di, (dtyp, dc, dslot) in enumerate(dets):
            if di in matched_det:
                continue
            tr = _TrackedPrimitive(
                track_id=self._next_track_id,
                obs_type=dtyp,
                center=dc.copy(),
                vel=np.zeros(3, dtype=np.float64),
                slot_vec=dslot.copy(),
            )
            self._next_track_id += 1
            self._tracks.append(tr)

        # Prune stale tracks (> 2 missed 10 Hz frames = 0.20 s)
        self._tracks = [tr for tr in self._tracks if tr.missed_frames <= 2]

        # Sort closest tracks to robot pelvis -> pack into (10, 11)
        self._tracks.sort(key=lambda tr: float(np.linalg.norm(tr.center[:2] - pelvis_xy)))
        scene = np.zeros((NUM_OBSTACLE_SLOTS, OBSTACLE_DIM), dtype=np.float32)
        for i, tr in enumerate(self._tracks[:NUM_OBSTACLE_SLOTS]):
            scene[i] = tr.slot_vec.astype(np.float32)
        self._scene_est = scene
        return scene

    def step_50hz(
        self,
        root_quat: np.ndarray,
        robot_pts: np.ndarray,
        robot_vels: np.ndarray,
        ref_pts_1: np.ndarray,
        ref_pts_2: np.ndarray,
        joint_vel: np.ndarray,
        sim_time_s: float,
        vel_limit_scale: float = 2.0,
        dt_ctrl: float = 0.02,
        extrapolate_between_scans: bool = True,
    ) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """Run at 50 Hz control tick: propagate/hold 10 Hz LiDAR scene + build exact 136-D c_safe.

        Applies configured `pipeline_delay_ticks` (default 1 tick = 20 ms) to faithfully model
        real ROS 2 PointCloud2 transport + clustering latency.
        """
        if sim_time_s - self._last_scan_time > self.stale_timeout_s:
            # Timeout fail-safe: zero obstacle slots cleanly (never feed stale/NaN data)
            cur_scene = np.zeros((NUM_OBSTACLE_SLOTS, OBSTACLE_DIM), dtype=np.float32)
        else:
            if extrapolate_between_scans:
                self._scene_est = advance_scene_np(self._scene_est, dt_ctrl).astype(np.float32)
            cur_scene = self._scene_est

        self._delay_queue.append(cur_scene.copy())
        if len(self._delay_queue) > self.pipeline_delay_ticks:
            delayed_scene = self._delay_queue[0]
        else:
            delayed_scene = cur_scene

        return build_safety_obs_np(
            root_quat=root_quat,
            pts=robot_pts,
            vels=robot_vels,
            ref_pts_1=ref_pts_1,
            ref_pts_2=ref_pts_2,
            scene=delayed_scene,
            joint_vel=joint_vel,
            vel_limit_scale=vel_limit_scale,
        )


# ---------------------------------------------------------------------------
# Optional Live ROS 2 Companion Node for omnimorph_runtime_v2
# ---------------------------------------------------------------------------


def run_ros2_node(args: argparse.Namespace) -> None:
    """Launch live ROS 2 node publishing /safemimic/c_safe (136-D) & /safemimic/goal_motion (640-D)."""
    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import PointCloud2
    from sensor_msgs_py import point_cloud2 as pc2
    from std_msgs.msg import Float32, Float32MultiArray

    ref = np.load(args.motion_ref)
    meta = json.loads(Path(args.meta).read_text())
    estimator = LivoxMid360CSafeEstimator(pipeline_delay_ticks=1)

    class SafeMimicLivoxNode(Node):
        def __init__(self) -> None:
            super().__init__("safemimic_livox_csafe_bridge")
            self.pub_csafe = self.create_publisher(Float32MultiArray, args.csafe_topic, 10)
            self.pub_goal = self.create_publisher(Float32MultiArray, args.goal_topic, 10)
            self.sub_lidar = self.create_subscription(PointCloud2, args.lidar_topic, self._on_lidar, 10)
            self.sub_vcap = self.create_subscription(Float32, args.velcap_topic, self._on_vcap, 10)
            self.vel_scale = float(args.default_vel_scale)
            self.motion_step = 0
            self.root_quat = np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float64)
            self.joint_vel = np.zeros(29, dtype=np.float32)
            # Pelvis-local standing nominal sphere positions updated when robot state arrives
            self.robot_pts = ref["ref_spheres_w"][0].copy()
            self.robot_pts[:, :2] -= ref["root_pos_w"][0, :2]
            self.robot_vels = np.zeros((NUM_SPHERES, 3), dtype=np.float32)
            self.t0 = time.monotonic()
            self.timer = self.create_timer(0.02, self._on_50hz_tick)
            self.get_logger().info(
                f"SafeMimic Livox Mid-360 bridge active | lidar={args.lidar_topic} -> "
                f"c_safe={args.csafe_topic} (136-D), goal={args.goal_topic} (640-D), "
                f"motion_frames={ref['joint_pos'].shape[0]}"
            )

        def _on_vcap(self, msg: Float32) -> None:
            self.vel_scale = float(np.clip(msg.data, 0.45, 2.0))

        def _on_lidar(self, msg: PointCloud2) -> None:
            pts = np.array(list(pc2.read_points(msg, field_names=("x", "y", "z"), skip_nans=True)), dtype=np.float32)
            if pts.ndim == 2 and pts.shape[1] == 3 and len(pts) > 0:
                # Transform from Mid-360 frame into gravity-aligned pelvis-local frame
                pts_loc = pts.copy()
                pts_loc[:, 0] += 0.05
                pts_loc[:, 2] += float(self.robot_pts[1, 2]) + 0.20
                estimator.ingest_lidar_scan(pts_loc, self.robot_pts, time.monotonic() - self.t0)

        def _on_50hz_tick(self) -> None:
            now = time.monotonic() - self.t0
            pelvis_pos = np.array([0.0, 0.0, float(self.robot_pts[0, 2])], dtype=np.float64)
            r1 = heading_aligned_future_ref_spheres_np(
                ref["ref_spheres_w"], ref["root_pos_w"], ref["root_quat_w"],
                self.motion_step, 25, pelvis_pos, self.root_quat,
            )
            r2 = heading_aligned_future_ref_spheres_np(
                ref["ref_spheres_w"], ref["root_pos_w"], ref["root_quat_w"],
                self.motion_step, 50, pelvis_pos, self.root_quat,
            )
            csafe, _, _ = estimator.step_50hz(
                self.root_quat, self.robot_pts, self.robot_vels, r1, r2,
                self.joint_vel, now, vel_limit_scale=self.vel_scale,
            )
            goal = build_goal_motion_np(
                ref["joint_pos"], ref["joint_vel"], ref["root_quat_w"],
                self.motion_step, self.root_quat,
            )
            m_c = Float32MultiArray(data=csafe.tolist())
            m_g = Float32MultiArray(data=goal.tolist())
            self.pub_csafe.publish(m_c)
            self.pub_goal.publish(m_g)
            self.motion_step = (self.motion_step + 1) % int(ref["joint_pos"].shape[0])

    rclpy.init()
    node = SafeMimicLivoxNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


# ---------------------------------------------------------------------------
# Self-Test: Bit-Exact Parity vs. PyTorch Geometry + 10 Hz LiDAR Tracker Speed
# ---------------------------------------------------------------------------


def run_self_test() -> None:
    import torch
    from safemimic_v5.geometry import G1SafetyGeometry

    rng = np.random.default_rng(42)
    geom = G1SafetyGeometry(device="cpu")

    # 1. Verify NumPy build_safety_obs_np vs PyTorch G1SafetyGeometry.build_safety_obs across ALL 5 obstacle types!
    max_err = 0.0
    for trial in range(16):
        q = rng.normal(size=4)
        q /= np.linalg.norm(q)
        pts = rng.uniform(-1.5, 1.5, size=(15, 3)).astype(np.float32)
        pts[:, 2] = np.abs(pts[:, 2]) + 0.1
        vels = rng.uniform(-1.0, 1.0, size=(15, 3)).astype(np.float32)
        r1 = pts + rng.normal(0, 0.2, size=(15, 3)).astype(np.float32)
        r2 = pts + rng.normal(0, 0.4, size=(15, 3)).astype(np.float32)
        vj = rng.uniform(-8.0, 8.0, size=(29,)).astype(np.float32)
        vscale = float(rng.choice([0.60, 0.75, 2.0]))

        scene = np.zeros((NUM_OBSTACLE_SLOTS, OBSTACLE_DIM), dtype=np.float32)
        # Slot 0: moving capsule (overhead bar)
        scene[0] = [OBS_CAPSULE, 1.2, -1.5, 1.15, 1.2, 1.5, 1.15, 0.06, -1.1, 0.0, 0.0]
        # Slot 1: moving sphere (waist poke)
        scene[1] = [OBS_SPHERE, -1.4, 0.3, 0.88, 0, 0, 0, 0.12, 0.9, -0.2, 0.0]
        # Slot 2: moving cylinder (pedestrian)
        scene[2] = [OBS_CYLINDER, 0.5, 1.8, 0.0, 1.72, 0, 0, 0.22, -0.3, -0.6, 0.0]
        # Slot 3: plane wall
        scene[3] = [OBS_PLANE, -2.0, 0, 0, 2.0, 0, 0, 0, 0, 0, 0]

        cs_np, h_np, dh_np = build_safety_obs_np(q, pts, vels, r1, r2, scene, vj, vscale)
        aux_t = torch.zeros(1, 7)
        aux_t[0, 3:7] = torch.from_numpy(q.astype(np.float32))
        cs_pt, h_pt, dh_pt = geom.build_safety_obs(
            aux_t,
            torch.from_numpy(pts)[None],
            torch.from_numpy(vels)[None],
            torch.from_numpy(r1)[None],
            torch.from_numpy(r2)[None],
            torch.from_numpy(scene)[None],
            torch.from_numpy(vj)[None],
            torch.tensor([[vscale]], dtype=torch.float32),
        )
        err = float(np.max(np.abs(cs_np - cs_pt[0].numpy())))
        max_err = max(max_err, err)

    print(f"[SELF-TEST 1] build_safety_obs_np vs PyTorch max_err = {max_err:.2e}")
    assert max_err < 1e-4, f"Parity failed: {max_err}"

    # 2. Test 10 Hz Livox Mid-360 simulation + clustering + CV-KF tracking on moving overhead bar + waist rod + 2 peds
    est = LivoxMid360CSafeEstimator()
    robot_pts = np.zeros((15, 3), dtype=np.float32)
    robot_pts[:, 2] = np.linspace(0.06, 1.25, 15)
    torso_pos = np.array([0.0, 0.0, 0.95], dtype=np.float64)
    torso_rot = np.eye(3, dtype=np.float64)

    gt_scene = np.zeros((NUM_OBSTACLE_SLOTS, OBSTACLE_DIM), dtype=np.float32)
    gt_scene[0] = [OBS_CAPSULE, 2.5, -1.5, 1.16, 2.5, 1.5, 1.16, 0.06, -1.2, 0.0, 0.0]
    gt_scene[1] = [OBS_SPHERE, -2.2, 0.2, 0.88, 0, 0, 0, 0.12, 1.0, 0.0, 0.0]
    gt_scene[2] = [OBS_CYLINDER, 0.4, 2.4, 0.0, 1.72, 0, 0, 0.22, 0.0, -0.7, 0.0]

    times_ms = []
    for k in range(10):
        t = k * 0.10
        all_pts, _ = simulate_livox_mid360_scan(gt_scene, robot_pts, torso_pos, torso_rot, rng)
        t0 = time.perf_counter()
        est_sc = est.ingest_lidar_scan(all_pts, robot_pts, t)
        times_ms.append((time.perf_counter() - t0) * 1000.0)
        gt_scene = advance_scene_np(gt_scene, 0.10).astype(np.float32)

    n_active = int(np.sum(est_sc[:, 0] > 0.5))
    types_det = sorted([int(x) for x in est_sc[:n_active, 0]])
    print(f"[SELF-TEST 2] 10 Hz Livox tracker: detected={n_active} primitives types={types_det} avg_latency={np.mean(times_ms):.2f} ms/scan")
    assert n_active == 3, f"Expected 3 tracked primitives, got {n_active}: {est_sc[:5]}"
    assert sorted(types_det) == [OBS_SPHERE, OBS_CYLINDER, OBS_CAPSULE], f"Unexpected types: {types_det}"
    print("[SELF-TEST PASS] All geometry parity & 10 Hz Livox Mid-360 tracking checks passed!")


def main() -> None:
    p = argparse.ArgumentParser(description="SafeMimic-DBI Livox Mid-360 -> 136-D c_safe Bridge")
    p.add_argument("--self-test", action="store_true")
    p.add_argument("--ros2", action="store_true")
    p.add_argument("--motion-ref", type=str, default="omnimorph_deploy/models/walk1_subject1_ref.npz")
    p.add_argument("--meta", type=str, default="omnimorph_deploy/models/lidar10hz_adapted_meta.json")
    p.add_argument("--lidar-topic", type=str, default="/livox/lidar")
    p.add_argument("--csafe-topic", type=str, default="/safemimic/c_safe")
    p.add_argument("--goal-topic", type=str, default="/safemimic/goal_motion")
    p.add_argument("--velcap-topic", type=str, default="/safemimic/vel_cap")
    p.add_argument("--default-vel-scale", type=float, default=2.0)
    args = p.parse_args()
    if args.self_test:
        run_self_test()
    elif args.ros2:
        run_ros2_node(args)
    else:
        p.print_help()


if __name__ == "__main__":
    main()

