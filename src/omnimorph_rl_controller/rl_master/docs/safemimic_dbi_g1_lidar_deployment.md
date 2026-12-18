# SafeMimic-DBI (10 Hz Livox Mid-360 LiDAR) Deployment on Unitree G1

This guide documents deploying the **SafeMimic-DBI** safety-conditioned whole-body motion
tracking policy (`mode_id: 7`, profile `safemimic_dbi_g1_lidar`) on **Unitree G1 EDU (29-DoF)**
using only onboard sensing (**Livox Mid-360 10 Hz LiDAR + onboard IMU + 29-DoF joint encoders**),
with **zero OptiTrack/motion capture**, **zero visual distillation**, and **zero `omnimorph_core`
C++ changes**.

## 1. Architecture & ONNX I/O Contract

`SafeMimic-DBI` binds directly onto `omnimorph_runtime_v2`'s native `policy_io.onnx_inputs`
and `external_observations` (`ExternalObservationProvider`):

| ONNX Input | Shape | Source in `omnimorph_runtime_v2` | Semantics |
|---|---|---|---|
| `history` | `[1, 10, 93]` | `stacked_observation` (`frame_major`, `obs_stack_N: 10`) | 10-frame proprio history `[projected_gravity(3), base_ang_vel(3), q-q_def(29), dq(29), a_prev(29)]` |
| `goal_motion` | `[1, 640]` | `feature: safemimic_goal_motion` (`/safemimic/goal_motion`) | 10-frame lookahead `[ref_q(29), ref_dq(29)]` + IMU-relative `rel_ori_rot6d(6)` (OptiTrack-free) |
| `safety` | `[1, 136]` | `feature: safemimic_c_safe` (`/safemimic/c_safe`) | 15-sphere barrier obs (`prox, dprox, local_n, prox_r1, prox_r2` = 105-D) + $r=1$ velocity cap margin (31-D) |
| **Output** `actions` | `[1, 29]` | Native Unitree G1 SDK2 / MuJoCo DFS joint order | Zero permutation vs `robot_global_joint_order` |

## 2. Asset Staging (`policies/MANIFEST.yaml`)

Binary ONNX weights are excluded by `.gitignore` and registered in
`src/omnimorph_rl_controller/rl_master/policies/MANIFEST.yaml`:

- `safemimic_dbi_g1_lidar10hz.onnx` (`size_bytes: 35879310`, `sha256: 591a87dbba0ae06b0c1bdf4fe8a8f3f7faff6b89857558161c7c45bc8b5484b5`)

Place the exported ONNX file into `src/omnimorph_rl_controller/rl_master/policies/` (or fetch via
`script/fetch_assets.py`), and verify the full deployment configuration before enabling real motors:

```bash
python3 src/omnimorph_rl_controller/rl_master/tools/analysis/validate_deploy_config.py \
  --rl-cfg src/omnimorph_rl_controller/rl_master/config/rl_cfg_unitree_g1.yaml
```

## 3. Running the 10 Hz Livox Mid-360 Perception Bridge

Launch the PyTorch-free companion ROS 2 node (`numpy` + `scipy` + `rclpy` only; `< 2 ms` per 10 Hz scan):

```bash
python3 src/omnimorph_rl_controller/rl_master/tools/safemimic_livox_csafe_bridge.py --ros2 \
  --lidar-topic /livox/lidar \
  --motion-ref <path/to/walk1_subject1_ref.npz> \
  --meta <path/to/lidar10hz_adapted_meta.json> \
  --default-vel-scale 2.0
```

Live runtime $r=1$ joint velocity capping (no restart required):

```bash
ros2 topic pub --once /safemimic/vel_cap std_msgs/msg/Float32 "{data: 0.60}"
ros2 topic pub --once /safemimic/vel_cap std_msgs/msg/Float32 "{data: 2.0}"
```

## 4. Real-Hardware Safety & Validation Protocol

1. **Always tether the G1 with an overhead gantry harness** and keep the `omnimorph_runtime_v2`
   passive-damping E-Stop (`kp=0, kd>0`) ready in hand.
2. **Staged escalation**:
   - Stage 0: Empty-space Walk / Dance verification (`c_safe[0:105] = 0`).
   - Stage 1: Live $r=1$ speed capping via `/safemimic/vel_cap` (`2.0 -> 0.60 -> 2.0`).
   - Stage 2: Lightweight EPE foam overhead bar (`z = 1.08鈥?.24 m`, length `2.0鈥?.5 m`; for dynamic dance, keep `z = 1.15鈥?.24 m`).
   - Stage 3: Padded foam waist/torso poke rod (`z = 0.76鈥?.98 m`) and 360掳 walking human obstacles.
3. **Fail-safe**: If `/livox/lidar` drops out for `> 0.35 s`, `safemimic_livox_csafe_bridge.py`
   zeros `c_safe[0:105]` cleanly so the robot degrades safely to nominal tracking without stale
   ghost obstacles or NaNs.
4. **Sensor envelope note**: Ground points below `z < 0.14 m` are filtered out to prevent false floor
   returns; do **not** run ground-skimming (`z = 3鈥? cm`) ankle-level sweeping sticks on single
   Mid-360 LiDAR alone.
