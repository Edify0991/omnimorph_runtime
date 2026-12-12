# OmniMorph Runtime

<p align="center">
  <img src="./assets/readme/OmniMorph Runtime.png" alt="OmniMorph Runtime illustration" width="100%" />
</p>

<p align="center">
  Unified policy deployment runtime for humanoid, wheel-legged, and quadruped robots.
</p>

<p align="center">
  <img alt="ROS 2 Humble" src="https://img.shields.io/badge/ROS%202-Humble-22314A?style=flat-square" />
  <img alt="ONNX Runtime" src="https://img.shields.io/badge/ONNX-Runtime-EA7A33?style=flat-square" />
  <img alt="MuJoCo" src="https://img.shields.io/badge/MuJoCo-Sim2Sim-4B9ECF?style=flat-square" />
  <img alt="Policies" src="https://img.shields.io/badge/Policies-RL%20%7C%20Imitation%20%7C%20Generative-4FAF7A?style=flat-square" />
</p>

OmniMorph Runtime is the deployment shell around the actual controller/runtime
packages already in this repository. The goal is simple: keep one explicit,
inspectable runtime that can serve different robot bodies, different
observation contracts, and different policy families without cloning the whole
stack every time.

It is already being used for:

- `Jingchu01` humanoid policies
- `Unitree G1` humanoid policies
- MuJoCo `sim2sim` validation
- real-robot `sim2real` execution
- RL / AMP / BeyondMimic / OpenTrack / GMT / SONIC / Instinct Parkour style policies
- future diffusion or flow-matching style generative policies

## Required Environment Variables

The YAML configs use environment-variable placeholders for robot assets. `script/dev_env.sh`
does not guess these paths for you anymore, because those directories are machine-specific.
Set them explicitly before startup, and preserve them with `sudo -E` when a command needs root.

ROS 2/DDS traffic is also intentionally domain-gated. Pick one non-zero
`ROS_DOMAIN_ID` per robot or test setup before sourcing `script/dev_env.sh`;
domain `0` is blocked by default because it is the ROS 2 default and can
collide with other machines on the same LAN. Unitree G1 ROS2 is the explicit
exception: use `script/unitree_g1_env.sh` when matching Unitree's default
domain `0`.

JC01:

```bash
export OMNIMORPH_RUNTIME_ROOT=/abs/path/to/omnimorph_runtime
export ROS_DOMAIN_ID=73
export ROBOT_ASSETS_DIR=/abs/path/to/jc01-model
export MUJOCO_MODEL_PATH="${ROBOT_ASSETS_DIR}/scene_jingchu01.xml"
```

Unitree G1:

```bash
export OMNIMORPH_RUNTIME_ROOT=/abs/path/to/omnimorph_runtime
export ROS_DOMAIN_ID=0
export OMNIMORPH_ALLOW_ROS_DOMAIN_ID_ZERO=1
export G1_PINOCCHIO_URDF=/abs/path/to/g1_29dof.urdf
export G1_SCENE_XML=/abs/path/to/scene_29dof.xml
export MUJOCO_MODEL_PATH="${G1_SCENE_XML}"
source ./script/unitree_g1_env.sh
```

Unitree's official ROS 2 stack commonly uses DDS domain `0`. This repository
blocks domain `0` by default for lab safety, so G1 terminals should either use
`script/unitree_g1_env.sh` or explicitly set
`OMNIMORPH_ALLOW_ROS_DOMAIN_ID_ZERO=1` before sourcing `script/dev_env.sh`.

These variables are consumed here:

- `src/omnimorph_rl_controller/rl_master/config/rl_cfg_jc01.yaml`: `${ROBOT_ASSETS_DIR}`
- `src/omnimorph_rl_controller/rl_master/config/rl_cfg_unitree_g1.yaml`: `${G1_PINOCCHIO_URDF}`, `${G1_SCENE_XML}`
- sim2sim CLI examples below: `${MUJOCO_MODEL_PATH}`

If you want this to persist across sessions, add those `export` lines to `~/.bashrc` or a machine-local startup file.

Before bringing up hardware, you can check whether the chosen domain already
sees ROS nodes:

```bash
./script/check_ros_domain.sh --domain "${ROS_DOMAIN_ID}" --strict
```

Startup scripts run the same scan in warning mode by default. Set
`OMNIMORPH_ROS_DOMAIN_SCAN=off` only after manually verifying the domain is
expected to be shared.

## Edge-Safe Build & Non-Sudo Setup

### 1. Edge / Low-Memory Compilation (Jetson / ARM64 / Small Hosts)

Use `./script/build_edge.sh` to bound both RAM and CPU load while keeping `-O2`
runtime performance. By default it builds only the core runtime packages
(`SharedMemory`, `rl_master`), disables optional Pinocchio/Unitree SDK2/Sim2Sim
targets, runs under `nice -n 15` / `ionice -c 3`, auto-enables `ccache`, and
caps compiler concurrency from available RAM:

```bash
# Edge robot runtime only (lowest RAM/CPU footprint)
./script/build_edge.sh --edge-only

# Optionally enforce hard systemd CPU & RAM caps on constrained boards
./script/build_edge.sh --edge-only --jobs 1 --cpu-quota 60% --mem-max 3G

# Full workstation build (with Pinocchio, Sim2Sim, and unit tests)
./script/build_edge.sh --full --with-pinocchio --with-tests --jobs 4
```

`./script/build_low_memory.sh` remains supported as a `--jobs 1` wrapper over `build_edge.sh`.

### 2. One-Time Non-Sudo Real-Time Permissions

Instead of running every runtime terminal with `sudo -E`, configure Linux RT
scheduling limits (`SCHED_FIFO`, `mlockall`) and device udev rules once:

```bash
sudo ./script/setup_rt_permissions.sh "$USER"
# Log out and log back in, then verify: ulimit -r -l
```

### 3. Policy Assets (Manifest-Managed)

Large `.onnx` checkpoints are tracked by SHA256 in
`src/omnimorph_rl_controller/rl_master/policies/MANIFEST.yaml` rather than committed
directly to Git. Inspect or fetch checkpoints from a mirror/local directory:

```bash
python3 script/fetch_assets.py --list
python3 script/fetch_assets.py --mirror /path/to/checkpoint_mirror --only gmt_g1_general_tracker.onnx
```

### 4. Reproducible Docker Environment

```bash
docker compose -f docker/docker-compose.yml build
docker compose -f docker/docker-compose.yml run --rm omnimorph-runtime
```

## Terminal Workflow

### Real robot

Terminal 1:

```bash
source ./script/dev_env.sh
sudo -E ./script/start_driver_jc01.sh  # JC01 only
```

For Unitree G1, Terminal 1 is the official Unitree low-level runtime/DDS check
instead of a repository driver:

```bash
source ./script/unitree_g1_env.sh
ros2 topic echo lowstate --once
```

Terminal 2:

```bash
source ./script/dev_env.sh
sudo -E ./script/start_imu_yesense.sh
```

Terminal 3:

```bash
source ./script/dev_env.sh
sudo -E ./script/start_jc01_policy.sh --mode-id 0
# Unitree G1:
sudo -E ./script/start_unitree_g1_policy.sh --mode-id 0
```

Terminal 4:

```bash
source ./script/dev_env.sh
sudo -E ./script/start_joylaunch.sh
```

Start policy manually:

```bash
./script/publish_mode_control.sh start --mode-id 0
# Equivalent raw ROS 2 publish:
# ros2 topic pub --once /omnimorph/rl/mode_control std_msgs/msg/Int32 "{data: 1000}"
```


> Note: real-robot driver startup is robot-specific. JC01 uses the local shared-memory driver script. Unitree G1 selects the low-level transport in `config/rl_cfg_unitree_g1.yaml` with `robot_identity.unitree_transport: sdk2` or `ros2`. The same selector switches both motor IO and Unitree lowstate IMU input.
### MuJoCo sim2sim (Python viewer frontend)

Terminal 1:

```bash
ros2 run mujoco_sim2sim mujoco_sim_bridge --ros-args \
  --params-file /path/to/omnimorph_runtime/src/omnimorph_sim2sim/mujoco_sim2sim/config/unitree_g1_beyondmimic_sim2sim.yaml \
  -p rl_cfg_path:=/path/to/omnimorph_runtime/src/omnimorph_rl_controller/rl_master/config/rl_cfg_unitree_g1.yaml \
  -p startup_mode_id:=1 \
  -p enable_viewer:=false \
  -p enable_python_viewer_stream:=true \
  -p enable_python_viewer_inspector:=true
```

Terminal 2:

```bash
source ./script/dev_env.sh
ros2 run mujoco_sim2sim mujoco_sim_viewer_frontend.py --ros-args \
  -p model_path:="${MUJOCO_MODEL_PATH}" \
  -p enable_viewer:=true \
  -p viewer_fps:=500.0
```

Start policy manually:

```bash
./script/publish_mode_control.sh start --mode-id 0
```

### GMT on Unitree G1

GMT is registered as Unitree G1 `mode_id=5`. The checked-in default motion is
the official `walk_stand.pkl`, converted to the runtime's 600D future-reference
format. Convert another official GMT motion with:

```bash
python3 src/omnimorph_rl_controller/rl_master/tools/convert_gmt_motion_pkl_to_npz.py \
  --input /path/to/gmt/assets/motions/dance.pkl \
  --output src/omnimorph_rl_controller/rl_master/data/reference_motion/gmt/dance_runtime.npz
```

Then set `reference_motion_path` in
`src/omnimorph_rl_controller/rl_master/config/profiles/gmt_g1_general_tracker.yaml`.
Run sim2sim with:

```bash
ros2 run mujoco_sim2sim mujoco_sim_bridge --ros-args \
  --params-file src/omnimorph_sim2sim/mujoco_sim2sim/config/unitree_g1_gmt_sim2sim.yaml \
  -p rl_cfg_path:=src/omnimorph_rl_controller/rl_master/config/rl_cfg_unitree_g1.yaml \
  -p startup_mode_id:=5 \
  -p enable_viewer:=true
```

In another terminal:

```bash
./script/publish_mode_control.sh start --mode-id 5
```

For sim2real, first verify the same motion in sim2sim, suspend the robot, and
start the G1 runtime in hold state before issuing the start command:

```bash
sudo -E ./script/start_unitree_g1_policy.sh --mode-id 5
./script/publish_mode_control.sh start --mode-id 5
```

### SONIC on Unitree G1

SONIC is registered as Unitree G1 `mode_id=6`. This integration follows the
official `GR00T-WholeBodyControl/gear_sonic_deploy` release split:

- decoder: `policies/sonic_g1_model_decoder.onnx`
- encoder: `policies/sonic_g1_model_encoder.onnx`
- profile: `src/omnimorph_rl_controller/rl_master/config/profiles/sonic_g1_release.yaml`

The checked-in profile expects a runtime motion `npz` containing:
`joint_pos`, `joint_vel`, `body_pos_w`, `body_quat_w`.

You can convert an official SONIC motion directory or pickle with:

```bash
python3 src/omnimorph_rl_controller/rl_master/tools/convert_sonic_motion_to_npz.py \
  --input /path/to/GR00T-WholeBodyControl/gear_sonic_deploy/reference/example/macarena_001__A545 \
  --output src/omnimorph_rl_controller/rl_master/data/reference_motion/sonic/macarena_runtime.npz
```

If the official `reference/example` files are still Git LFS pointers, run
`git lfs pull` inside `GR00T-WholeBodyControl` first.

If the input is a multi-motion pickle, also pass `--motion-name <name>`.
Then set `reference_motion_path` in
`src/omnimorph_rl_controller/rl_master/config/profiles/sonic_g1_release.yaml`.

Run sim2sim with:

```bash
ros2 run mujoco_sim2sim mujoco_sim_bridge --ros-args \
  --params-file src/omnimorph_sim2sim/mujoco_sim2sim/config/unitree_g1_sonic_sim2sim.yaml \
  -p rl_cfg_path:=src/omnimorph_rl_controller/rl_master/config/rl_cfg_unitree_g1.yaml \
  -p startup_mode_id:=6 \
  -p enable_viewer:=true
```

In another terminal:

```bash
./script/publish_mode_control.sh start --mode-id 6
```

For sim2real, first verify the exact same motion in sim2sim:

```bash
sudo -E ./script/start_unitree_g1_policy.sh --mode-id 6
./script/publish_mode_control.sh start --mode-id 6
```

## What Lives Here

- `src/omnimorph_rl_controller/rl_master`: fused runtime, policy adapter, observation builder, deploy mode/profile registry
- `src/omnimorph_sim2sim/mujoco_sim2sim`: fused MuJoCo backend and Python viewer frontend path
- `src/omnimorph_rl_controller/joint_motor_test`: standalone joint/motor trajectory verification tooling
- `script/`: low-level helpers for environment setup, operator tools, IMU, and mode control

## Runtime Principles

- One runtime core, many robots
- One mode/profile system, many policy contracts
- Keep joint-order, observation-order, and reference-order rules explicit
- Keep sim2sim and sim2real as close as possible at runtime boundaries
- Remove split-runtime and hidden legacy paths when they stop paying for themselves

## Common Runtime Commands

| Purpose | Command |
| --- | --- |
| Start JC01 policy runtime | `sudo -E ./script/start_jc01_policy.sh --mode-id <N>` |
| Start Unitree G1 policy runtime | `sudo -E ./script/start_unitree_g1_policy.sh --mode-id <N>` |
| Start solver directly | `./script/start_rl_solver.sh --rl-cfg <rl_cfg.yaml> --mode-id <N>` |
| Start JC01 driver | `sudo ./script/start_driver_jc01.sh` |
| Check Unitree G1 lowstate | `source ~/unitree_ros2/setup.sh && ros2 topic echo lowstate --once` |
| Start MuJoCo Python frontend | `ros2 run mujoco_sim2sim mujoco_sim_viewer_frontend.py --ros-args -p model_path:="${MUJOCO_MODEL_PATH}" -p enable_viewer:=true -p viewer_fps:=500.0` |
| Start MuJoCo fused backend (optional) | `./script/sim2sim_runtime.sh --model-path "${MUJOCO_MODEL_PATH}" --mode-id <N>` |
| Start policy | `./script/publish_mode_control.sh start --mode-id <N>` |
| Switch mode only | `./script/publish_mode_control.sh switch --mode-id <N>` |
| Stop policy | `./script/publish_mode_control.sh stop` |

## Documentation

- Runtime/controller docs:
  [src/omnimorph_rl_controller/rl_master/docs/README.md](./src/omnimorph_rl_controller/rl_master/docs/README.md)
- Sim2sim docs:
  [src/omnimorph_sim2sim/mujoco_sim2sim/docs/README.md](./src/omnimorph_sim2sim/mujoco_sim2sim/docs/README.md)
- Script usage:
  [script/README.md](./script/README.md)

## License

This project is licensed under the MIT License.
See the [LICENSE](./LICENSE) file for the full text.
