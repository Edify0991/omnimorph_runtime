# 30 分钟接入一台新机器人

本指南面向希望将 **自定义人形、四足（如 Unitree Go2 / ANYmal）、轮足或 `ros2_control` 机器人** 接入 OmniMorph Runtime 的工程师。整个过程**无需修改 `omnimorph_core` 核心源码**。

---

## 第一步：实现硬件抽象层（`IRobotHal`）

拷贝模板 [`templates/custom_hal_plugin/my_robot_hal.cpp`](../templates/custom_hal_plugin/my_robot_hal.cpp)，继承 `rl_master::hal::IRobotHal` 并实现 4 个核心方法：

1. `connect()` / `disconnect()`：打开与关闭底层通信（CAN / EtherCAT / UDP / 厂商 SDK）；`disconnect()` 中务必先调用 `enterPassiveDamping()`。
2. `readState(RobotHardwareState *out)`：读取任意数量的关节状态（`q, dq, tau, temperature_c, fault_flags`）和带硬件时间戳的 IMU 四元数（`[x, y, z, w]`）。
3. `writeCommand(const RobotHardwareCommand &cmd)`：区分 `kMitPd`、`kPosition`、`kTorque`、`kPassiveDamping`、`kDisabled` 模式并下发底层。
4. 使用宏一键自注册：

```cpp
OMNIMORPH_REGISTER_HAL("my_robot_hal", [](size_t dof) {
    return std::make_unique<MyRobotHal>(dof);
});
```

> 如果你的机器人已经基于 `ros2_control`，直接参考 [`templates/ros2_control_bridge/README.md`](../templates/ros2_control_bridge/README.md) 在 `ControllerInterface::update()` 中嵌入 `omnimorph_core`，免去额外 DDS 转发。

---

## 第二步：确认运动学适配器（可选）

* **直驱串联关节**（如 Unitree G1/Go2、绝大多数四足）：无需写任何代码，配置 `kinematics_adapter: identity` 即可。
* **闭链/并联关节**（如并联踝关节、丝杠膝关节）：继承 `rl_master::kinematics::RobotKinematicsAdapter`，并通过 `OMNIMORPH_REGISTER_KINEMATICS_ADAPTER("my_parallel_kin", ...)` 注册。

---

## 第三步：编写机器人配置或 Policy Bundle

* **四足参考模板**：[`templates/quadruped_unitree_go2/rl_cfg_unitree_go2.yaml`](../templates/quadruped_unitree_go2/rl_cfg_unitree_go2.yaml) 与 [`templates/quadruped_unitree_go2/policy_bundle.yaml`](../templates/quadruped_unitree_go2/policy_bundle.yaml)。
* `joint_groups` 现已支持**任意形态命名分组**（例如四足的 `fl_leg` / `fr_leg` / `rl_leg` / `rr_leg`，轮足的 `wheels`，带手人形的 `left_hand` / `right_hand`），会自动解析到 `JointGroupsConfig::named_groups`。
* 务必显式配置 `safety:` 区块：

```yaml
safety:
  estop_mode: passive_damping     # 强烈推荐：急停/异常时输出 kp=0, kd>0 软阻尼卸力
  estop_damping_kd: 2.5
  estop_on_nan_command: true
  enable_tilt_cutoff: true        # 真机建议开启；后空翻等特技策略可按需关闭
  max_tilt_rad: 1.2
  enable_imu_watchdog: true
  imu_timeout_s: 0.25
  enable_motor_watchdog: true
  motor_feedback_timeout_s: 0.10
```

---

## 第四步：如策略含专属观测项，注册自定义 `ObservationTerm`

如果策略需要新的传感器或特征（例如足端接触概率、轮速、触觉），无需改动 `observation_builder.cpp`，直接注册算子即可：

```cpp
#include "rl_master/observation_term_registry.h"

rl_master::ObservationTermDescriptor desc;
desc.default_dim = 4;
desc.gather = [](const ObservationTermConfig &, const RobotState &, const Cmd &,
                 const std::vector<float> &, double, const Sim2realCfg &,
                 const std::vector<int> &, const std::vector<int> &,
                 const ObservationFeatureContext &ctx, std::vector<float> *out) {
    // 从 ctx.named_features 读取并写入 out
};
rl_master::ObservationTermRegistry::instance().registerTerm("foot_contacts", desc);
```

---

## 第五步：上真机前的 5 项安全验收清单

1. **离线干跑**：先使用内置 `mock` HAL 或 `omnimorph_standalone_demo` 跑通数据流，确认观测维度与动作维度完全一致。
2. **MuJoCo Sim2Sim 验证**：核对关节正方向、默认站姿、PD 增益与动作顺序（Isaac Lab / mjlab 与真机常不同）。
3. **吊装空载测试**：悬空机器人，验证 `Zeroing → Hold → Running → E-Stop` 全状态转换。
4. **故障注入验证**：人为触发急停或倾斜机器人超过 `max_tilt_rad`，确认所有电机立刻进入**软阻尼（`kp=0, kd>0, tau=0`）**而非刚性锁死或跳变到 `0 rad`。
5. **录包回放**：检查生成的 MCAP 日志中的关节跟踪曲线与控制环耗时（无连续 Overrun）。
