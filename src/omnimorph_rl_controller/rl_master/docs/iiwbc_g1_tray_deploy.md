# II-WBC Unitree G1 Deployment Guide (`omnimorph_runtime`)

This package integrates the converged **II-WBC v4.1** whole-body tray-stabilization policy (`50 Hz` ONNX actor + `500 Hz` C++ Pinocchio Kinematics-Only Inertial-Impedance inner loop) into `omnimorph_runtime` for both **MuJoCo Sim2Sim** and **real Unitree G1 (SDK2)** deployment — with **zero external motion capture required**.

## Architecture & Mixed-Mode Control

| Subsystem | Joints (29 DoF) | Loop Rate | `omnimorph_runtime` Mode | Hardware Command (`rt/lowcmd`) |
| --- | --- | --- | --- | --- |
| Lower Body + Waist + Left Arm | `0..21` (`left_hip_pitch..left_wrist_yaw`) | `50 Hz` ONNX -> `500 Hz` PD | `csp` | `q_des`, `dq=0`, `kp`, `kd`, `tau=0` |
| Right Tray-Carrying Arm | `22..28` (`right_shoulder_pitch..right_wrist_yaw`) | `500 Hz` C++ Pinocchio II-WBC | `cst` | `q=0`, `dq=0`, `kp=0`, `kd=0`, `tau=tau_imp` (clamped `[25,25,25,25,25,5,5] Nm`) |

- **Policy ONNX (`122 -> 33`)**: `artifacts/iiwbc_g1_tray/iiwbc_g1_tray_v41.onnx` (`EmpiricalNormalization` baked in; PyTorch-to-ONNX max error `2.38e-6`).
- **C++ 500 Hz Inner Loop**: `rl_master::IIWbcInertialImpedance` (`iiwbc_inertial_impedance.h / .cpp`):
  - Kinematics-only Jacobian transpose $J_a^\top$, $C^0$ substep interpolation of $(K_x, D_x, \tau_{\mathrm{ff}})$, zero-differentiation leaky world-frame integral ($k_{I,z}=95$, $k_{I,\text{rp}}=8$, leak $2.0\,\text{s}^{-1}$), nominal empty-arm URDF gravity (`pinocchio::computeGeneralizedGravity`, zero payload mass parameter), damped nullspace regularization, and passive motor damping.
  - **Zero-Mocap Onboard Mode (Real G1)**: Automatically activates when `base_pos_w` is absent — computes pelvis height directly from Pinocchio ankle-roll foot kinematics and integrates bounded short-term horizontal odometry (`0.16 m` reachability disc cancels long-term drift).
  - **Verified Parity & Real-Time Budget**:
    - C++ vs Python MuJoCo parity: `1.5e-5 Nm` max torque diff, `2.8e-17` IMU linear velocity diff.
    - 500 Hz substep latency (`N=5000`, zero-mocap mode): **`11.99 us` mean, `14.89 us` p99** (`0.60%` of the `2000 us` 500 Hz real-time budget).
    - Live `mujoco_sim_bridge` closed-loop rollout (`0.75 kg` tray payload, Stand -> Walk `0.45 m/s` -> Stop): `100%` upright (`min pelvis_z=0.740 m`), `vx=+0.448 m/s`, `tray_z RMS=0.77 mm`, `tilt=0.60 deg (max 1.00 deg)`, peak right-arm torque `6.16 Nm`.

## 1. Run MuJoCo Sim2Sim (`500 Hz`)

```bash
cd ~/wmd/omnimorph_runtime
./script/run_iiwbc_g1_sim2sim.sh --enable-viewer true --auto-start-mode
```

In a second terminal, publish velocity commands on `/omnimorph/rl/teleop`:
```bash
ros2 topic pub -r 20 /omnimorph/rl/teleop geometry_msgs/msg/Twist "{linear: {x: 0.45, y: 0.0, z: 0.0}, angular: {z: 0.0}}"
```

## 2. Deploy on Real Unitree G1 (`unitree_sdk2`, `500 Hz`)

> **Hardware Pre-Flight Safety Checklist**:
> 1. Build `rl_master` on the G1 onboard PC with Unitree SDK2 enabled (`-DRL_MASTER_ENABLE_UNITREE_SDK2=ON`).
> 2. Set `source_contract.unitree_sdk2.network_interface` in `src/omnimorph_rl_controller/rl_master/config/profiles/iiwbc_g1_tray_real.yaml` to the G1 Ethernet NIC (e.g., `eth0` or `enp3s0`).
> 3. Suspend the G1 lightly on the gantry for startup zeroing (`zeroing_run_mode: csp`, stiffened right-arm HOLD PD gains `[85, 85, 85, 85, 60, 45, 45]`): confirm the right wrist smoothly rotates palm-up (`right_wrist_roll = +1.65 rad`) in `HOLD` before releasing onto the floor and commanding `START` (`mode_control = 1000`).
> 4. Keep the hardware E-stop ready; verify unloaded standing and gentle walking (`vx <= 0.35 m/s`) before placing a tray on the open palm.

```bash
cd ~/wmd/omnimorph_runtime
./script/run_iiwbc_g1_real.sh
```

## 3. Zero-Mocap Free-Tray + Free-Cup Sim2Real Preview Verification

In addition to the rigid-carrier scene (`artifacts/iiwbc_g1_tray/g1_tray_sim2sim.xml`), an unbolted unilateral-contact scene (`artifacts/iiwbc_g1_tray/g1_tray_sim2sim_free_cup.xml`: free `0.35 kg` tray + free `0.40 kg` cup resting on the open right palm) is included.

```bash
# Optional: override Unitree G1 STL mesh folder on another machine
export G1_MESH_DIR=/path/to/unitree_g1/xmls/assets
# Run the unbolted free-tray + free-cup scene in forced zero-mocap onboard mode
IIWBC_FORCE_ZERO_MOCAP=1 \
IIWBC_TRAY_SIM_XML="$PWD/artifacts/iiwbc_g1_tray/g1_tray_sim2sim_free_cup.xml" \
  ./script/run_iiwbc_g1_sim2sim.sh --enable-viewer true --auto-start-mode
```

Verified 15.5 s Zero-Mocap (`IIWBC_FORCE_ZERO_MOCAP=1`) omnidirectional rollout (`0.8 s` cosine soft-start from `HOLD` with pre-placed tray+cup -> Stand -> Forward `+0.45 m/s` -> Left Strafe `+0.25 m/s` -> Curved Turn -> Reverse `-0.30 m/s` -> Stop):
- **Robot & Payload Survival**: `100%` upright (`min pelvis_z = 0.746 m`), `100%` unbolted tray & cup retention.
- **Forward (`+0.45 m/s`)**: `tray_z RMS = 0.88 mm`, `cup_tilt = 0.54 deg (max 1.06 deg)`, `|tau|max = 6.20 Nm`.
- **Left Strafe (`+0.24 m/s`)**: `tray_z RMS = 1.17 mm`, `cup_tilt = 0.65 deg (max 1.12 deg)`.
- **Curved Turn**: `tray_z RMS = 1.02 mm`, `cup_tilt = 0.41 deg (max 1.21 deg)`.
- **Reverse (`-0.27 m/s`)**: `tray_z RMS = 0.83 mm`, `cup_tilt = 0.72 deg (max 1.65 deg)`.
- **Stop & Pin**: `tray_z RMS = 0.32 mm`, `cup_tilt = 0.65 deg (max 0.85 deg)`.
