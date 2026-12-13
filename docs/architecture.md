# OmniMorph Runtime 系统架构说明

本文档介绍 OmniMorph Runtime 的整体分层设计、模块职责与插件扩展点，帮助开发者快速定位代码并安全地进行二次开发。

## 1. 分层设计原则

OmniMorph Runtime 严格遵循**“内核纯净、插件扩展、外壳可替换”**三层架构：

1. **纯 C++17 核心库 `omnimorph_core`（`libomnimorph_core.so`）**
   * **零 ROS 2 依赖**：不链接 `rclcpp`、`rmw`、`rosidl` 或任何 ROS 消息库（由 CI 与 `ldd` 自动校验）。
   * **可选 Pinocchio**：通过 PIMPL 隐藏 Pinocchio 头文件；在边缘端传入 `-DRL_MASTER_ENABLE_PINOCCHIO=OFF` 时可完全免编译 Pinocchio/Boost 模板。
   * 包含全部核心运行时：状态机、安全闸门、异步推理执行器、策略运行器、观测构建器、统一深度感知流水线、PolicyBundle 加载器与 MCAP 录包器。

2. **动态插件扩展层（无需修改核心代码）**
   * **`HalRegistry`**（`include/rl_master/hal/robot_hal.h`）：动态注册硬件抽象层 `IRobotHal`，摆脱固定 30 槽位共享内存限制，原生支持任意自由度机器人。
   * **`KinematicsAdapterRegistry`**（`include/rl_master/kinematics/robot_kinematics_adapter.h`）：动态注册直驱或闭链/并联关节运动学映射器（如 JC01 并联踝/膝）。
   * **`ObservationTermRegistry`**（`include/rl_master/observation_term_registry.h`）：动态注册自定义观测算子（如四足足端接触、触觉、定制估计器）。
   * **`extensions/` 目录**：将特定样机或论文实验逻辑隔离于主控逻辑之外（如 `extensions/jc01_mass_com_workflow.cpp`、`extensions/sonic_policy_extension.cpp`）。

3. **外围传输与仿真壳层（可按需替换）**
   * **`rl_master_runtime` + `RL_solver`**：基于 ROS 2 的真机部署壳层（订阅遥操作/IMU/外部感知，桥接底层驱动）。
   * **`mujoco_sim2sim`**：基于 MuJoCo 的 Sim2Sim 仿真壳层，直接复用同一套控制器核心。
   * **`omnimorph_standalone_demo`**：零 ROS 独立 C++ 可执行示例，演示纯 C++ 嵌入式集成方式。

---

## 2. 控制与推理双环线程模型

```mermaid
sequenceDiagram
    participant HAL as RobotHAL (500-1000Hz)
    participant RT as RT 控制线程
    participant SAFE as SafetySupervisor
    participant ASYNC as AsyncPolicyExecutor 推理线程
    participant PERC as DepthHistoryPipeline

    PERC->>PERC: 异步接收深度帧 + 硬件时间戳预处理
    loop 每 2ms (500Hz 硬实时节拍)
        HAL->>RT: readState() 关节与 IMU 状态
        RT->>ASYNC: submitState() 非阻塞覆写最新状态
        ASYNC-->>RT: latestAction() O(1) 读取最新动作包
        RT->>SAFE: supervise() 倾角/NaN/Watchdog/限幅审查
        alt 安全通过
            SAFE->>HAL: writeCommand() 下发 MIT PD / 力矩
        else 触发任意保护或急停
            SAFE->>HAL: 覆写为 PASSIVE_DAMPING (kp=0, kd>0, tau=0)
        end
    end
```

---

## 3. 核心目录结构导图

```text
omnimorph_runtime/
├── docs/                                # 标准化架构、接入、部署、感知与安全指南
├── schemas/                             # 正式 JSON Schema（policy_bundle.schema.json）
├── templates/                           # 四足 Go2、自定义 HAL 插件与 ros2_control 模板
├── tools/                               # Policy Bundle 打包与校验 CLI（export_policy_bundle.py）
├── docker/                              # 跨架构（amd64/arm64）Dockerfile 与 Compose
├── script/                              # 边缘防死机编译、免 sudo 权限配置与运行脚本
└── src/
    ├── omnimorph_sharedmemory/          # 传统共享内存基础库（JC01 兼容）
    ├── omnimorph_hardware/              # 硬件驱动与桥接包（Yesense IMU / Unitree G1）
    ├── omnimorph_sim2sim/mujoco_sim2sim/# MuJoCo Sim2Sim 仿真桥与可视化前端
    └── omnimorph_rl_controller/
        ├── joint_motor_test/            # 单关节/轨迹验收测试工具
        └── rl_master/                   # 核心运行时包
            ├── RL_controller.cpp        # 主控生命周期与步进（已精简至 ~1150 行）
            ├── rl_controller_helpers.cpp# 内部数学与映射辅助函数
            ├── rl_controller_profiles.cpp# 模式/策略组加载与状态估计
            ├── rl_controller_features.cpp# 参考动作与特征上下文构造
            ├── rl_cfg.cpp               # 统一配置解析与运行期路径发现
            ├── policy_bundle.cpp        # 自描述 Policy Bundle 加载器
            ├── observation_term_registry.cpp # 插件化观测算子注册表
            ├── hal/                     # 动态自由度 RobotHAL 与 LoopbackMockHal
            ├── perception/              # 统一 C++ 深度预处理与时间戳通道
            ├── runtime/                 # SafetySupervisor、AsyncPolicyExecutor、RT 工具
            ├── extensions/              # 样机/论文专属扩展（JC01 质心辨识 / SONIC）
            ├── examples/                # 纯 C++ 零 ROS 独立示例
            └── test/                    # GTest 自动化测试集
```
