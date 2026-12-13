# OmniMorph Runtime

<p align="center">
  <img src="./assets/readme/OmniMorph Runtime.png" alt="OmniMorph Runtime illustration" width="100%" />
</p>

<p align="center">
  <strong>面向人形、四足与轮足机器人的统一强化学习（含感知）策略部署运行时</strong>
</p>

<p align="center">
  <img alt="C++17 Core" src="https://img.shields.io/badge/Core-Pure%20C%2B%2B17%20(Zero%20ROS)-1F6FEB?style=flat-square" />
  <img alt="ROS 2 Humble" src="https://img.shields.io/badge/ROS%202-Humble-22314A?style=flat-square" />
  <img alt="ONNX Runtime" src="https://img.shields.io/badge/Inference-ONNX%20%7C%20CUDA%20%7C%20TensorRT-EA7A33?style=flat-square" />
  <img alt="MuJoCo" src="https://img.shields.io/badge/Sim2Sim-MuJoCo-4B9ECF?style=flat-square" />
  <img alt="License MIT" src="https://img.shields.io/badge/License-MIT-4FAF7A?style=flat-square" />
</p>

**OmniMorph Runtime** 提供一套统一、可插拔、真机安全优先的部署核心，帮助机器人团队把训练好的强化学习 / 模仿学习 / 感知驱动策略，以最小改动一致地部署到不同形态的真机与 MuJoCo 仿真环境中。

---

## 核心特性

* **纯 C++17 核心引擎（零 ROS 强依赖）**：核心库 `libomnimorph_core.so` 零 `rclcpp`/`rmw` 依赖，可直接嵌入任意纯 C++ SDK、`ros2_control` 插件或边缘控制器；ROS 2 仅作为薄传输外壳 `librl_master_runtime.so` 存在。
* **形态无关与插件化扩展**：动态自由度 `IRobotHal`（无固定 30 轴上限）配合 `HalRegistry`、`KinematicsAdapterRegistry`、`ObservationTermRegistry`，新增四足/人形/轮足机器人或自定义观测项**无需修改核心源码**。
* **真机安全闸门与异步双环**：内置独立 `SafetySupervisor`（姿态倾角熔断、NaN/Inf 锁存、IMU/电机/策略 Watchdog、限幅与默认 **Passive Damping 软阻尼急停**）及 `AsyncPolicyExecutor`（500Hz 控制环与 20~100Hz 视觉/策略推理线程解耦）。
* **统一 C++ 感知流水线**：`DepthHistoryPipeline` 在 Sim2Sim 与 Sim2Real 间共享同一份零分配 C++ 预处理算子（裁剪、缩放、高斯模糊、归一化、带硬件时间戳的环形历史栈），消除视觉 Sim2Real 漂移。
* **边缘平台防死机低负载编译**：提供 `script/build_edge.sh`，严格限核限内存（单核完整 `-O2` 编译峰值内存 < 900MB，CPU 严控 100%），支持按需关闭 Pinocchio/Sim2Sim，防止 Jetson/ARM64 机载端编译死机。
* **100% 兼容存量 ONNX 策略**：同时支持全新的自描述 **Policy Bundle（`policy_bundle.yaml`）** 与既有全部存量 `.onnx` 策略（AMP、BeyondMimic、GMT、OpenTrack、SONIC、Instinct Parkour、OmniXtreme）。

---

## 系统架构总览

```mermaid
flowchart TB
    subgraph Shell["外围适配与工具层"]
        ROS2["ROS 2 外壳 (rl_master_runtime / RL_solver)"]
        SIM["MuJoCo Sim2Sim (mujoco_sim2sim)"]
        CLI["独立纯 C++ 应用 (omnimorph_standalone_demo)"]
    end

    subgraph Core["omnimorph_core (纯 C++17 · 零 ROS 依赖)"]
        SM["DeployStateMachine\n(Init / Zeroing / Hold / Running / EStop)"]
        SAFE["SafetySupervisor\n(软阻尼急停 / 倾角熔断 / NaN / Watchdog / 限幅)"]
        ASYNC["AsyncPolicyExecutor\n(500Hz 实时环 ↔ 异步推理线程)"]
        PERC["DepthHistoryPipeline & TimestampedFeatureChannel"]
        BUNDLE["PolicyBundle / Sim2realCfg & OnnxPolicyRunner"]
    end

    subgraph Plugins["动态插件注册层"]
        HAL["HalRegistry\n(Mock / JC01 SHM / Unitree G1 / 自定义 HAL)"]
        KIN["KinematicsAdapterRegistry\n(Identity / JC01 闭链 / 自定义运动学)"]
        OBS["ObservationTermRegistry\n(内置算子 + 外部注册观测项)"]
    end

    Shell --> Core
    Core --> Plugins
```

---

## 5 分钟快速上手

### 1. 编译项目

**边缘计算平台（Jetson Orin / ARM64 / 小内存主机，推荐防死机编译）：**

```bash
# 仅编译真机运行核心（SharedMemory + rl_master），默认关闭 Pinocchio，严格限核限内存，保持 -O2 性能
./script/build_edge.sh --edge-only

# 如板端内存极紧，可叠加 systemd 硬限额（CPU <= 60%, 内存 <= 3GB）
./script/build_edge.sh --edge-only --jobs 1 --cpu-quota 60% --mem-max 3G
```

**开发工作站（全量编译，含 Pinocchio、MuJoCo Sim2Sim 与单元测试）：**

```bash
./script/build_edge.sh --full --with-pinocchio --with-tests --jobs 4
```

### 2. 运行单元测试与零 ROS 独立演示

```bash
source install/setup.bash

# 运行全部 C++ 单元测试（安全闸门、动态 HAL、异步推理、感知流水线、PolicyBundle）
colcon test --packages-select rl_master joint_motor_test --event-handlers console_direct+
colcon test-result --verbose

# 运行纯 C++ 零 ROS 端到端演示（12-DoF 四足 Mock HAL + 深度流水线 + 异步推理 + 倾倒软阻尼保护）
./install/rl_master/lib/rl_master/omnimorph_standalone_demo
```

### 3. Docker 一键复现环境

```bash
docker compose -f docker/docker-compose.yml build
docker compose -f docker/docker-compose.yml run --rm omnimorph-runtime
```

---

## 存量 ONNX 策略与资产管理

为保证 Git 仓库轻量快速，大型 `.onnx` 权重文件不再直接提交进 Git，而是通过 SHA256 清单统一追踪：

* 清单位置：`src/omnimorph_rl_controller/rl_master/policies/MANIFEST.yaml`
* **所有原有 `.onnx` 策略与 YAML 配置（`rl_cfg_jc01.yaml`、`rl_cfg_unitree_g1.yaml`、`config/profiles/*.yaml`）均保持 100% 兼容，无需重新训练或改动原有权重。**

查看或从本地/内网镜像拉取所需权重：

```bash
# 查看清单状态
python3 script/fetch_assets.py --list

# 从本地目录或 HTTP 镜像拉取并校验 SHA256
python3 script/fetch_assets.py --mirror /path/to/checkpoint_mirror
# 或仅拉取单个策略
python3 script/fetch_assets.py --mirror /path/to/checkpoint_mirror --only Jingchu01-AMP-Flat_model_18500.onnx
```

---

## 真机与 Sim2Sim 常用命令

### 一次性免 `sudo` 实时权限配置（强烈推荐）

无需再对每个终端执行 `sudo -E`，只需在宿主机运行一次即可配置 `SCHED_FIFO`、`mlockall` 及串口/相机/手柄权限：

```bash
sudo ./script/setup_rt_permissions.sh "$USER"
# 重新登录后验证：ulimit -r -l
```

### 基础环境变量

ROS 2 / DDS 通信默认禁止使用 `ROS_DOMAIN_ID=0`（防止局域网多机冲突）；Unitree G1 官方栈默认域 `0` 请使用 `script/unitree_g1_env.sh`。

```bash
export OMNIMORPH_RUNTIME_ROOT=/abs/path/to/omnimorph_runtime
export ROS_DOMAIN_ID=73
export ROBOT_ASSETS_DIR=/abs/path/to/robot_assets
export MUJOCO_MODEL_PATH="${ROBOT_ASSETS_DIR}/scene.xml"
source ./script/dev_env.sh
```

### 常用运行指令速查

| 用途 | 命令 |
| :--- | :--- |
| 启动 JC01 真机策略运行时 | `./script/start_jc01_policy.sh --mode-id <N>` |
| 启动 Unitree G1 真机策略运行时 | `source ./script/unitree_g1_env.sh && ./script/start_unitree_g1_policy.sh --mode-id <N>` |
| 直接启动 `RL_solver` | `./script/start_rl_solver.sh --rl-cfg <rl_cfg.yaml> --mode-id <N>` |
| 启动 MuJoCo Sim2Sim（含渲染） | `./script/sim2sim_runtime.sh --model-path "${MUJOCO_MODEL_PATH}" --mode-id <N>` |
| 启动策略（进入 RUNNING） | `./script/publish_mode_control.sh start --mode-id <N>` |
| 切换待机模式 | `./script/publish_mode_control.sh switch --mode-id <N>` |
| 停止策略（回到 HOLD） | `./script/publish_mode_control.sh stop` |
| 校验 / 打包 Policy Bundle | `python3 tools/export_policy_bundle.py validate <bundle_dir>` |

---

## 文档导航中心

### 核心标准指南（推荐从这里开始）

| 文档 | 适合读者 | 核心内容 |
| :--- | :--- | :--- |
| [系统架构说明](./docs/architecture.md) | 架构师 / 二次开发者 | `omnimorph_core` 分层、4 大插件注册表、双环线程模型与代码目录导图 |
| [30 分钟接入一台新机器人](./docs/add_new_robot.md) | 机器人硬件/控制工程师 | 接入人形/四足/轮足/`ros2_control` 的完整步骤与现成模板 |
| [策略部署与兼容指南](./docs/policy_deployment_guide.md) | 算法 / RL 工程师 | 自描述 Policy Bundle 打包规范 + 存量 ONNX 策略无缝部署指南 |
| [统一感知流水线指南](./docs/perception_pipeline.md) | 感知 / Parkour / VLA 工程师 | C++ `DepthHistoryPipeline`、硬件时间戳对齐与 Sim2Real 零漂移接入 |
| [真机安全、实时性与边缘编译指南](./docs/safety_and_realtime.md) | 真机调试 / 嵌入式工程师 | `SafetySupervisor` 软阻尼急停、Watchdog、免 `sudo` 权限与低负载编译 |

### 既有包级深入文档

* `rl_master` 运行时深度文档索引：[src/omnimorph_rl_controller/rl_master/docs/README.md](./src/omnimorph_rl_controller/rl_master/docs/README.md)
* `mujoco_sim2sim` 仿真文档索引：[src/omnimorph_sim2sim/mujoco_sim2sim/docs/README.md](./src/omnimorph_sim2sim/mujoco_sim2sim/docs/README.md)
* 运维脚本与工具说明：[script/README.md](./script/README.md)
* 开源机器人与插件模板：[templates/](./templates)

---

## License

本项目基于 [MIT License](./LICENSE) 开源。
