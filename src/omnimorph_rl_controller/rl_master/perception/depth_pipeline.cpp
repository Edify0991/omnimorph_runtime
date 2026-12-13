#include "rl_master/perception/depth_pipeline.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace rl_master::perception
{

DepthHistoryPipeline::DepthHistoryPipeline(DepthPreprocessConfig config)
    : config_(config)
{
    if (config_.src_width <= 0 || config_.src_height <= 0)
    {
        throw std::invalid_argument("DepthHistoryPipeline: src_width and src_height must be > 0");
    }
    crop_w_ = config_.src_width - config_.crop_left - config_.crop_right;
    crop_h_ = config_.src_height - config_.crop_top - config_.crop_bottom;
    if (crop_w_ <= 0 || crop_h_ <= 0)
    {
        throw std::invalid_argument("DepthHistoryPipeline: crop margins exceed source image dimensions");
    }
    out_w_ = config_.out_width > 0 ? config_.out_width : crop_w_;
    out_h_ = config_.out_height > 0 ? config_.out_height : crop_h_;
    if (config_.history_length <= 0)
    {
        config_.history_length = 1;
    }
    if (config_.frame_stride <= 0)
    {
        config_.frame_stride = 1;
    }

    // Ring needs enough slots to index (history_length - 1) * frame_stride frames back
    ring_capacity_ = static_cast<size_t>((config_.history_length - 1) * config_.frame_stride + 1);
    scratch_cropped_.resize(static_cast<size_t>(crop_w_ * crop_h_), 0.0f);
    scratch_resized_.resize(static_cast<size_t>(out_w_ * out_h_), 0.0f);
    scratch_blur_tmp_.resize(static_cast<size_t>(out_w_ * out_h_), 0.0f);
    scratch_processed_.resize(static_cast<size_t>(out_w_ * out_h_), 0.0f);

    history_ring_.resize(ring_capacity_);
    for (auto &slot : history_ring_)
    {
        slot.assign(static_cast<size_t>(out_w_ * out_h_), 0.0f);
    }
}

void DepthHistoryPipeline::reset()
{
    std::lock_guard<std::mutex> lock(mutex_);
    for (auto &slot : history_ring_)
    {
        std::fill(slot.begin(), slot.end(), 0.0f);
    }
    write_head_ = 0;
    total_frames_pushed_ = 0;
    latest_hardware_stamp_ns_ = 0;
}

void DepthHistoryPipeline::preprocessInto(const DepthFrameView &frame, std::vector<float> *dst)
{
    const float d_min = config_.depth_min_m;
    const float d_max = std::max(config_.depth_max_m, d_min + 1e-6f);
    const float inv_range = 1.0f / (d_max - d_min);

    auto readMeter = [&](int y, int x) -> float {
        const size_t idx = static_cast<size_t>(y * frame.width + x);
        float val = 0.0f;
        if (frame.data_meters)
        {
            val = frame.data_meters[idx];
        }
        else
        {
            const uint16_t raw = frame.data_raw_u16[idx];
            val = (raw == 0) ? 0.0f : static_cast<float>(raw) * frame.u16_depth_scale;
        }
        if (!std::isfinite(val) || val <= 0.0f)
        {
            return config_.replace_invalid_with_max ? d_max : d_min;
        }
        return std::clamp(val, d_min, d_max);
    };

    // 1. Crop + sanitize/clip in meters
    for (int y = 0; y < crop_h_; ++y)
    {
        const int sy = y + config_.crop_top;
        for (int x = 0; x < crop_w_; ++x)
        {
            const int sx = x + config_.crop_left;
            scratch_cropped_[static_cast<size_t>(y * crop_w_ + x)] = readMeter(sy, sx);
        }
    }

    // 2. Bilinear resize (or direct copy if dimensions match)
    if (out_w_ == crop_w_ && out_h_ == crop_h_)
    {
        std::copy(scratch_cropped_.begin(), scratch_cropped_.end(), scratch_resized_.begin());
    }
    else
    {
        const float scale_x = static_cast<float>(crop_w_) / static_cast<float>(out_w_);
        const float scale_y = static_cast<float>(crop_h_) / static_cast<float>(out_h_);
        for (int y = 0; y < out_h_; ++y)
        {
            const float fy = std::clamp((static_cast<float>(y) + 0.5f) * scale_y - 0.5f, 0.0f, static_cast<float>(crop_h_ - 1));
            const int y0 = static_cast<int>(std::floor(fy));
            const int y1 = std::min(y0 + 1, crop_h_ - 1);
            const float wy = fy - static_cast<float>(y0);

            for (int x = 0; x < out_w_; ++x)
            {
                const float fx = std::clamp((static_cast<float>(x) + 0.5f) * scale_x - 0.5f, 0.0f, static_cast<float>(crop_w_ - 1));
                const int x0 = static_cast<int>(std::floor(fx));
                const int x1 = std::min(x0 + 1, crop_w_ - 1);
                const float wx = fx - static_cast<float>(x0);

                const float v00 = scratch_cropped_[static_cast<size_t>(y0 * crop_w_ + x0)];
                const float v01 = scratch_cropped_[static_cast<size_t>(y0 * crop_w_ + x1)];
                const float v10 = scratch_cropped_[static_cast<size_t>(y1 * crop_w_ + x0)];
                const float v11 = scratch_cropped_[static_cast<size_t>(y1 * crop_w_ + x1)];

                const float top = v00 + (v01 - v00) * wx;
                const float bot = v10 + (v11 - v10) * wx;
                scratch_resized_[static_cast<size_t>(y * out_w_ + x)] = top + (bot - top) * wy;
            }
        }
    }

    // 3. Optional separable 3x3 Gaussian blur
    const std::vector<float> *src_for_norm = &scratch_resized_;
    if (config_.enable_gaussian_blur && config_.gaussian_sigma > 0.0f && out_w_ >= 3 && out_h_ >= 3)
    {
        const float s2 = 2.0f * config_.gaussian_sigma * config_.gaussian_sigma;
        const float w_center = 1.0f;
        const float w_side = std::exp(-1.0f / s2);
        const float inv_sum = 1.0f / (w_center + 2.0f * w_side);
        const float k0 = w_side * inv_sum;
        const float k1 = w_center * inv_sum;

        // Horizontal pass
        for (int y = 0; y < out_h_; ++y)
        {
            const int row = y * out_w_;
            for (int x = 0; x < out_w_; ++x)
            {
                const int xl = std::max(0, x - 1);
                const int xr = std::min(out_w_ - 1, x + 1);
                scratch_blur_tmp_[static_cast<size_t>(row + x)] =
                    k0 * scratch_resized_[static_cast<size_t>(row + xl)] +
                    k1 * scratch_resized_[static_cast<size_t>(row + x)] +
                    k0 * scratch_resized_[static_cast<size_t>(row + xr)];
            }
        }
        // Vertical pass
        for (int y = 0; y < out_h_; ++y)
        {
            const int yt = std::max(0, y - 1) * out_w_;
            const int yc = y * out_w_;
            const int yb = std::min(out_h_ - 1, y + 1) * out_w_;
            for (int x = 0; x < out_w_; ++x)
            {
                scratch_processed_[static_cast<size_t>(yc + x)] =
                    k0 * scratch_blur_tmp_[static_cast<size_t>(yt + x)] +
                    k1 * scratch_blur_tmp_[static_cast<size_t>(yc + x)] +
                    k0 * scratch_blur_tmp_[static_cast<size_t>(yb + x)];
            }
        }
        src_for_norm = &scratch_processed_;
    }

    // 4. Clip & optional [0, 1] normalization into destination slot
    dst->resize(static_cast<size_t>(out_w_ * out_h_));
    for (size_t i = 0; i < dst->size(); ++i)
    {
        const float clamped = std::clamp((*src_for_norm)[i], d_min, d_max);
        (*dst)[i] = config_.normalize_to_unit ? ((clamped - d_min) * inv_range) : clamped;
    }
}

bool DepthHistoryPipeline::pushFrame(const DepthFrameView &frame)
{
    if ((!frame.data_meters && !frame.data_raw_u16) ||
        frame.width != config_.src_width ||
        frame.height != config_.src_height)
    {
        return false;
    }

    std::lock_guard<std::mutex> lock(mutex_);
    if (total_frames_pushed_ == 0)
    {
        // Prefill entire history ring with first valid frame so initial steps have clean observations
        preprocessInto(frame, &history_ring_[0]);
        for (size_t i = 1; i < ring_capacity_; ++i)
        {
            std::copy(history_ring_[0].begin(), history_ring_[0].end(), history_ring_[i].begin());
        }
        write_head_ = 0;
    }
    else
    {
        write_head_ = (write_head_ + 1) % ring_capacity_;
        preprocessInto(frame, &history_ring_[write_head_]);
    }
    ++total_frames_pushed_;
    latest_hardware_stamp_ns_ = frame.hardware_stamp_ns;
    return true;
}

bool DepthHistoryPipeline::copyStackedTensor(std::vector<float> *out_tensor) const
{
    if (!out_tensor)
    {
        return false;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    const size_t frame_n = singleFrameElements();
    const size_t total_n = stackedTensorElements();
    out_tensor->resize(total_n);

    if (total_frames_pushed_ == 0)
    {
        std::fill(out_tensor->begin(), out_tensor->end(), 0.0f);
        return false;
    }

    // Emit frames from oldest to newest with configured frame_stride
    for (int h = 0; h < config_.history_length; ++h)
    {
        const size_t steps_back = static_cast<size_t>((config_.history_length - 1 - h) * config_.frame_stride);
        const size_t ring_idx = (write_head_ + ring_capacity_ - (steps_back % ring_capacity_)) % ring_capacity_;
        std::copy(
            history_ring_[ring_idx].begin(),
            history_ring_[ring_idx].end(),
            out_tensor->begin() + static_cast<std::ptrdiff_t>(static_cast<size_t>(h) * frame_n));
    }
    return true;
}

bool DepthHistoryPipeline::isStale(uint64_t now_ns) const
{
    if (config_.staleness_timeout_s <= 0.0)
    {
        return false;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    if (total_frames_pushed_ == 0 || latest_hardware_stamp_ns_ == 0 || now_ns < latest_hardware_stamp_ns_)
    {
        return total_frames_pushed_ == 0;
    }
    const double age_s = static_cast<double>(now_ns - latest_hardware_stamp_ns_) * 1.0e-9;
    return age_s > config_.staleness_timeout_s;
}

TimestampedFeatureChannel::TimestampedFeatureChannel(size_t expected_dim)
    : expected_dim_(expected_dim)
{
    if (expected_dim_ > 0)
    {
        latest_.values.reserve(expected_dim_);
    }
}

void TimestampedFeatureChannel::publish(const std::vector<float> &values, uint64_t hardware_stamp_ns)
{
    if (expected_dim_ > 0 && values.size() != expected_dim_)
    {
        throw std::invalid_argument("TimestampedFeatureChannel::publish dimension mismatch");
    }
    std::lock_guard<std::mutex> lock(mutex_);
    latest_.values = values;
    latest_.hardware_stamp_ns = hardware_stamp_ns;
    ++latest_.seq;
    latest_.valid = true;
}

bool TimestampedFeatureChannel::readLatest(Snapshot *out_snapshot) const
{
    if (!out_snapshot)
    {
        return false;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    if (!latest_.valid)
    {
        return false;
    }
    *out_snapshot = latest_;
    return true;
}

bool TimestampedFeatureChannel::isFresh(uint64_t now_ns, double timeout_s) const
{
    std::lock_guard<std::mutex> lock(mutex_);
    if (!latest_.valid)
    {
        return false;
    }
    if (timeout_s <= 0.0)
    {
        return true;
    }
    if (now_ns < latest_.hardware_stamp_ns)
    {
        return true;
    }
    const double age_s = static_cast<double>(now_ns - latest_.hardware_stamp_ns) * 1.0e-9;
    return age_s <= timeout_s;
}

} // namespace rl_master::perception
