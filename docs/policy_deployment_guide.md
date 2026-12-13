# 策略部署与存量 ONNX 兼容指南

OmniMorph Runtime 同时支持 **两种策略部署方式**：
1. **方式 A（新策略推荐）**：自描述 **Policy Bundle**（一个目录包含 `policy_bundle.yaml` + `policy.onnx`，单一事实来源，受 JSON Schema 约束）；
2. **方式 B（存量策略 100% 兼容）**：既有全部 `.onnx` 策略与 `rl_cfg_*.yaml` + `config/profiles/*.yaml` + `observation_manifest_*.yaml` 体系继续无缝运行，**原有模型无需任何重训或重导出**。

---

## 方式 A：使用自描述 Policy Bundle（推荐）

### 1. 一键打包训练导出的 ONNX

无论策略来自 Isaac Lab、mjlab 还是 legged_gym，只需执行：

```bash
python3 tools/export_policy_bundle.py export \
  --onnx /path/to/exported/policy.onnx \
  --output ./my_bundles/go2_walk_v1 \
  --robot-id unitree_go2 \
  --morphology quadruped \
  --joints FL_hip,FL_thigh,FL_calf,FR_hip,FR_thigh,FR_calf,RL_hip,RL_thigh,RL_calf,RR_hip,RR_thigh,RR_calf \
  --control-hz 50 --solver-hz 500 --kp 25 --kd 0.5 --action-scale 0.25
```

该工具会自动复制 ONNX、计算 SHA256、生成符合 [`schemas/policy_bundle.schema.json`](../schemas/policy_bundle.schema.json) 的 `policy_bundle.yaml` 并完成结构校验。

### 2. 校验已有 Bundle

```bash
python3 tools/export_policy_bundle.py validate templates/quadruped_unitree_go2/policy_bundle.yaml
```

### 3. 在 C++ 中加载并与现有运行时无缝衔接

```cpp
#include "rl_master/policy_bundle.h"

const auto bundle = rl_master::PolicyBundle::loadFromPath("./my_bundles/go2_walk_v1");
ObservationBuilder obs_builder(bundle.toObservationManifest());

Sim2realCfg cfg;
bundle.applyToSim2realCfg(&cfg); // 直接对接 OnnxPolicyRunner / RL_controller
```

---

## 方式 B：部署全部存量 ONNX 策略（100% 向后兼容）

本框架保留了完整的既有策略适配能力，所有已验证过的存量策略均可正常部署：

| 策略家族 | 典型配置 | 备注 |
| :--- | :--- | :--- |
| **AMP（mjlab / TienKungLab）** | `config/profiles/amp_mjlab_jc01_walkrun_full_body.yaml` | 支持历史帧堆叠与可选相机特征 |
| **BeyondMimic（JC01 / Unitree G1）** | `config/profiles/beyondmimic_*` | 支持有/无状态估计及 Pinocchio 局部特征 |
| **GMT（Unitree G1）** | `config/profiles/gmt_g1_general_tracker.yaml` | 600D 未来参考动作 + 20 帧历史 |
| **OpenTrack（Unitree G1）** | `config/profiles/opentrack_g1_generalist_tracker.yaml` | 全身动作跟踪 + 专属观测项 |
| **SONIC（Unitree G1）** | `config/profiles/sonic_g1_release.yaml` | Encoder + Decoder 双 ONNX 分离架构 |
| **Instinct Parkour（JC01 含深度视觉）** | `docs/instinct_parkour_deployment.md` | 深度编码器 + 8 帧深度历史 + 本体策略 |

### 存量权重拉取与完整性校验

大型 `.onnx` 文件已通过 `src/omnimorph_rl_controller/rl_master/policies/MANIFEST.yaml` 管理，避免污染 Git 体积。在部署机上执行一次拉取即可恢复原有权重路径：

```bash
# 从内网存储或本地目录恢复并做 SHA256 校验
python3 script/fetch_assets.py --mirror /path/to/your_onnx_backup

# 也可以将 OMNIMORPH_LEGACY_POLICIES_DIR 指向存量目录，运行内置 ONNX 推理兼容测试：
OMNIMORPH_LEGACY_POLICIES_DIR=/path/to/your_onnx_backup \
  colcon test --packages-select rl_master --event-handlers console_direct+
```

### 推理后端切换（CPU / CUDA / TensorRT）

在配置中通过 `onnx_execution_providers` 指定推理后端优先级，例如：
* 边缘纯 CPU：`["cpu"]`
* Jetson / GPU：`["tensorrt", "cuda", "cpu"]`（自动回退，且支持 TensorRT FP16 与 Engine 缓存目录）
