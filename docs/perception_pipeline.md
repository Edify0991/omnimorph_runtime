# 统一感知流水线指南

对于含视觉/深度感知的强化学习策略（如 Parkour、复杂地形跨越、视觉导航、VLA），最常见的 Sim2Real 失效原因之一是**仿真与真机的图像预处理逻辑不一致**（裁剪边界、模糊核、截断范围、归一化方式或历史帧步长存在细微偏差）。

OmniMorph Runtime 在 `omnimorph_core` 中提供了一套**零 ROS 依赖、零热路径堆分配的统一 C++ 感知管线**，确保仿真与真机跑在同一份数学实现上。

---

## 1. 核心组件

* **`rl_master::perception::DepthHistoryPipeline`**（`include/rl_master/perception/depth_pipeline.h`）
  * 输入支持：`float32` 深度图（米，MuJoCo 渲染输出）与 `uint16_t` 原始深度图（如 RealSense Z16 毫米格式，自动按 `u16_depth_scale` 换算）。
  * 内置一致预处理链：**边界裁剪（Crop） → 无效值/NaN 修复与深度截断 → 双线性缩放（Resize） → 可分离 3×3 高斯模糊 → `[0, 1]` 归一化 → 固定步长环形历史帧堆叠（Oldest → Newest）**。
  * **零热路径堆分配**：构造时一次性预分配全部工作缓冲与历史环形队列；`copyStackedTensor()` 复用调用方预留内存。
  * **硬件时间戳监控**：记录每帧传感器的 `hardware_stamp_ns`，通过 `isStale(now_ns)` 精准判定相机掉帧或卡死。

* **`rl_master::perception::TimestampedFeatureChannel`**
  * 线程安全的带硬件时间戳特征通道，用于将视觉编码器潜向量、高程图（Elevation Map）或 RGB/VLA 特征异步安全地传递给策略线程。

---

## 2. 使用示例（Sim2Sim 与 Sim2Real 共用同一段预处理）

```cpp
#include "rl_master/perception/depth_pipeline.h"

rl_master::perception::DepthPreprocessConfig cfg;
cfg.src_width = 128;  cfg.src_height = 72;
cfg.crop_top = 36;    cfg.crop_left = 32;  cfg.crop_right = 32;
cfg.out_width = 64;   cfg.out_height = 36;
cfg.enable_gaussian_blur = true;
cfg.gaussian_sigma = 1.0f;
cfg.depth_min_m = 0.0f;
cfg.depth_max_m = 2.5f;
cfg.history_length = 8;
cfg.frame_stride = 5;
cfg.staleness_timeout_s = 0.3;

rl_master::perception::DepthHistoryPipeline pipeline(cfg);

// 真机 RealSense Z16 回调或 MuJoCo 渲染回调中推入一帧：
rl_master::perception::DepthFrameView frame;
frame.data_raw_u16 = realsense_z16_ptr;  // 或 frame.data_meters = mujoco_depth_ptr;
frame.u16_depth_scale = 0.001f;
frame.width = 128;
frame.height = 72;
frame.hardware_stamp_ns = capture_monotonic_ns;
pipeline.pushFrame(frame);

// 策略推理线程零分配读取 [8, 36, 64] = 18432 维历史张量：
std::vector<float> depth_tensor(pipeline.stackedTensorElements());
if (!pipeline.isStale(now_ns) && pipeline.copyStackedTensor(&depth_tensor)) {
    // 喂给深度编码器 ONNX 或 ExternalObservationProvider
}
```

---

## 3. 架构最佳实践

1. **严禁在 500Hz 控制线程内做图像预处理或视觉编码器推理**：请将相机读取、深度编码器与策略推理放入 `AsyncPolicyExecutor` 或独立感知线程中。
2. **真机相机栈参考**：若使用现有 RealSense ROS 2 桥接脚本，请参见 `src/omnimorph_rl_controller/rl_master/docs/realsense_camera_pipeline.md`。
