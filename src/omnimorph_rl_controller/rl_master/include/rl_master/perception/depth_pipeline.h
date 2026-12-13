#ifndef RL_MASTER_PERCEPTION_DEPTH_PIPELINE_H
#define RL_MASTER_PERCEPTION_DEPTH_PIPELINE_H

#include <cstddef>
#include <cstdint>
#include <mutex>
#include <string>
#include <vector>

namespace rl_master::perception
{

struct DepthPreprocessConfig
{
    int src_width = 128;
    int src_height = 72;

    // Pixel crop applied on source image before resize
    int crop_top = 0;
    int crop_bottom = 0;
    int crop_left = 0;
    int crop_right = 0;

    // Target resolution after crop (<= 0 keeps cropped size)
    int out_width = 64;
    int out_height = 36;

    // Optional separable 3x3 Gaussian blur (matches Instinct Parkour camera_refine sigma=1.0)
    bool enable_gaussian_blur = true;
    float gaussian_sigma = 1.0f;

    // Depth range clipping (meters) & normalization to [0, 1]
    float depth_min_m = 0.0f;
    float depth_max_m = 2.5f;
    bool normalize_to_unit = true;
    bool replace_invalid_with_max = true;

    // Temporal ring-buffer stacking (oldest -> newest)
    int history_length = 8;
    int frame_stride = 1;

    // Maximum permitted hardware timestamp age in seconds (<= 0 disables)
    double staleness_timeout_s = 0.5;
};

struct DepthFrameView
{
    const float *data_meters = nullptr;      // Optional float32 depth in meters (row-major H*W)
    const uint16_t *data_raw_u16 = nullptr;  // Optional uint16 depth (e.g. RealSense Z16 mm)
    float u16_depth_scale = 0.001f;          // Meters per uint16 unit (default 1mm = 0.001m)
    int width = 0;
    int height = 0;
    uint64_t hardware_stamp_ns = 0;          // Sensor capture timestamp (monotonic ns)
};

// Unified, pure-C++ depth preprocessing + temporal history pipeline shared identically
// between MuJoCo Sim2Sim and RealSense/hardware Sim2Real to prevent visual Sim2Real gap.
// All internal scratch and history buffers are preallocated on construction (zero hot-path allocs).
class DepthHistoryPipeline
{
public:
    explicit DepthHistoryPipeline(DepthPreprocessConfig config);

    const DepthPreprocessConfig &config() const { return config_; }
    size_t singleFrameElements() const { return static_cast<size_t>(out_w_ * out_h_); }
    size_t stackedTensorElements() const { return singleFrameElements() * static_cast<size_t>(config_.history_length); }

    void reset();

    // Processes one raw depth frame (float32 meters or uint16 raw) into the temporal ring buffer.
    // Returns false if dimensions or pointers are invalid.
    bool pushFrame(const DepthFrameView &frame);

    // Copies the stacked [history_length, out_h, out_w] tensor (oldest -> newest) into *out_tensor.
    // If out_tensor already has capacity >= stackedTensorElements(), performs zero heap allocation.
    bool copyStackedTensor(std::vector<float> *out_tensor) const;

    bool hasFrames() const { return total_frames_pushed_ > 0; }
    uint64_t totalFramesPushed() const { return total_frames_pushed_; }
    uint64_t latestHardwareStampNs() const { return latest_hardware_stamp_ns_; }
    bool isStale(uint64_t now_ns) const;

private:
    void preprocessInto(const DepthFrameView &frame, std::vector<float> *dst);

    DepthPreprocessConfig config_;
    int crop_w_ = 0;
    int crop_h_ = 0;
    int out_w_ = 0;
    int out_h_ = 0;
    size_t ring_capacity_ = 0;

    // Preallocated scratch buffers (zero heap allocation in pushFrame)
    std::vector<float> scratch_cropped_;
    std::vector<float> scratch_resized_;
    std::vector<float> scratch_blur_tmp_;
    std::vector<float> scratch_processed_;

    // Ring buffer of processed frames
    std::vector<std::vector<float>> history_ring_;
    size_t write_head_ = 0;
    uint64_t total_frames_pushed_ = 0;
    uint64_t latest_hardware_stamp_ns_ = 0;
    mutable std::mutex mutex_;
};

// Thread-safe hardware-timestamped perception feature channel (e.g. depth latent,
// elevation map, RGB embedding) for asynchronous perception -> policy handoff.
class TimestampedFeatureChannel
{
public:
    struct Snapshot
    {
        std::vector<float> values;
        uint64_t hardware_stamp_ns = 0;
        uint64_t seq = 0;
        bool valid = false;
    };

    explicit TimestampedFeatureChannel(size_t expected_dim = 0);

    void publish(const std::vector<float> &values, uint64_t hardware_stamp_ns);
    bool readLatest(Snapshot *out_snapshot) const;
    bool isFresh(uint64_t now_ns, double timeout_s) const;
    size_t expectedDim() const { return expected_dim_; }

private:
    size_t expected_dim_ = 0;
    mutable std::mutex mutex_;
    Snapshot latest_;
};

} // namespace rl_master::perception

#endif // RL_MASTER_PERCEPTION_DEPTH_PIPELINE_H
