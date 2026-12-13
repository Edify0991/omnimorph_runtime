# 真机安全机制、实时性与边缘低负载编译指南

将神经网络策略部署到真实双足或四足硬件上时，**软件安全护栏**与**计算平台稳定性**决定系统能否被团队放心采用。

---

## 1. 安全护栏（`SafetySupervisor` 与 `RobotSolver`）

OmniMorph Runtime 在策略输出与电机执行器之间设立不可绕过的安全检查，核心机制如下：

| 保护机制 | 触发条件 | 默认动作 |
| :--- | :--- | :--- |
| **Passive Damping 软阻尼急停** | E-Stop、未捕获异常、程序退出 | 下发 `kp=0, kd=estop_damping_kd, tau=0`（而非危险的刚性位置锁死） |
| **NaN / Inf 数值拦截** | 策略输出或传感器状态中出现任意 `NaN`/`Inf` | **立刻锁存 E-Stop 并切入软阻尼**（严禁静默将目标位置置 `0 rad` 导致关节猛砸） |
| **姿态倾角摔倒熔断** | 基座倾角（无万向锁四元数解算）超过 `max_tilt_rad` | 立刻锁存 E-Stop 并切入软阻尼，防止倒地后满力矩抽搐 |
| **三通道 Watchdog** | IMU 超时 / 电机反馈超时 / 策略指令超时 | 超时即锁存 E-Stop 并切入软阻尼 |
| **执行器限幅与变化率钳位** | 目标位置/力矩/单步位置跳变 `max_delta_q_per_step` 超限 | 安全钳位并记录统计计数 |

> **Unitree G1 特别说明**：底层 `unitree_g1_sdk2_motor_io.cpp` 与 `unitree_g1_motor_io.cpp` 已修复历史增益回退隐患——当主动下发纯软阻尼（`kp == 0 && kd > 0`）时，底层会严格保留 `kp = 0`，不再被默认增益覆盖回 `100`。

---

## 2. 硬实时控制循环与免 `sudo` 配置

1. **周期 Overrun 防追帧风暴**：`RobotSolver::run()` 使用 `advancePeriodicDeadlineNs()` 推进绝对唤醒时间。当某帧偶发超时时，系统会跳过错过的节拍并从 `now + period` 重新对齐，杜绝连续无休眠高频连发命令。
2. **避免全链路 `sudo -E`**：运行一次宿主机配置脚本即可赋予普通用户 `SCHED_FIFO`、`mlockall` 及串口/相机/手柄设备权限：

```bash
sudo ./script/setup_rt_permissions.sh "$USER"
# 重新登录后检查：ulimit -r -l
```

---

## 3. 边缘计算平台防死机低负载编译指南

在 Jetson Orin / NX / Xavier 或小内存 ARM64 机载工控机上，传统 `colcon build` 容易因为并发拉起过多 `g++` 进程导致 CPU 占满与内存溢出死机。

OmniMorph Runtime 已完成底层编译瘦身（拆分 3,227 行 `rl_cfg.h`、拆解 4,248 行 `RL_controller.cpp` 为 6 个轻量编译单元、PIMPL 隔离 Pinocchio 模板头），并提供了专用的 **`script/build_edge.sh`**：

| 场景 | 推荐命令 | 说明 |
| :--- | :--- | :--- |
| **机载端（4GB~8GB 内存，最稳妥）** | `./script/build_edge.sh --edge-only --jobs 1` | 仅编译 `SharedMemory` + `rl_master`，关闭 Pinocchio，峰值内存 < 900MB，单核 100% 且 `nice -n 15` |
| **机载端（叠加硬资源封顶）** | `./script/build_edge.sh --edge-only --jobs 1 --cpu-quota 60% --mem-max 3G` | 通过 `systemd-run` 从内核 cgroup 层面强限制 CPU 与内存上限 |
| **机载端需要 Unitree SDK2** | `UNITREE_SDK2_ROOT=/path/to/sdk2 ./script/build_edge.sh --edge-only --with-unitree-sdk2 --jobs 1` | 自动匹配 `aarch64` / `x86_64` 库目录 |
| **机载端需要 Pinocchio 运动学特征** | `./script/build_edge.sh --edge-only --with-pinocchio --jobs 1` | 按需开启 Pinocchio，保留 `-O2` 优化与 GCC 内存上限参数 |
| **开发工作站全量编译 + 测试** | `./script/build_edge.sh --full --with-pinocchio --with-tests --jobs 4` | 完整构建含 Sim2Sim 与全部 GTest 单元测试 |

> 安装 `ccache`（`sudo apt install ccache`）后，CMake 会自动启用编译缓存，二次增量编译通常仅需数秒。
