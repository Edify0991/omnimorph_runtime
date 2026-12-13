#include <gtest/gtest.h>

#include <cstdint>
#include <vector>

#include "rl_master/perception/depth_pipeline.h"

namespace
{

TEST(DepthHistoryPipelineTest, MatchesParkourCropNormalizeHistoryStrideAndZeroAlloc)
{
    rl_master::perception::DepthPreprocessConfig cfg;
    cfg.src_width = 128;
    cfg.src_height = 72;
    cfg.crop_top = 36;
    cfg.crop_bottom = 0;
    cfg.crop_left = 32;
    cfg.crop_right = 32;
    cfg.out_width = 64;
    cfg.out_height = 36;
    cfg.enable_gaussian_blur = true;
    cfg.gaussian_sigma = 1.0f;
    cfg.depth_min_m = 0.0f;
    cfg.depth_max_m = 2.5f;
    cfg.normalize_to_unit = true;
    cfg.history_length = 8;
    cfg.frame_stride = 2;
    cfg.staleness_timeout_s = 0.25;

    rl_master::perception::DepthHistoryPipeline pipe(cfg);
    EXPECT_EQ(pipe.singleFrameElements(), 36u * 64u);
    EXPECT_EQ(pipe.stackedTensorElements(), 8u * 36u * 64u); // 18432 floats

    // Push constant-depth frames (0.5m, 1.0m, ..., 2.5m) with hardware timestamps
    std::vector<float> raw_f32(128 * 72, 0.5f);
    for (int step = 0; step < 16; ++step)
    {
        const float depth_m = 0.25f + 0.1f * static_cast<float>(step);
        std::fill(raw_f32.begin(), raw_f32.end(), depth_m);
        rl_master::perception::DepthFrameView view;
        view.data_meters = raw_f32.data();
        view.width = 128;
        view.height = 72;
        view.hardware_stamp_ns = static_cast<uint64_t>(1'000'000'000ULL + step * 33'000'000ULL);
        EXPECT_TRUE(pipe.pushFrame(view));
    }

    // Verify zero heap reallocation when output tensor is preallocated
    std::vector<float> stacked;
    stacked.reserve(pipe.stackedTensorElements());
    const float *orig_ptr = stacked.data();
    EXPECT_TRUE(pipe.copyStackedTensor(&stacked));
    EXPECT_EQ(stacked.data(), orig_ptr);
    ASSERT_EQ(stacked.size(), 18432u);

    // Newest frame (step=15 -> 1.75m -> 1.75/2.5 = 0.70) must be at the LAST history slot
    const size_t newest_offset = 7u * 36u * 64u;
    EXPECT_NEAR(stacked[newest_offset + 100], 1.75f / 2.5f, 1e-3f);
    // Oldest frame (15 - 7*2 = step 1 -> 0.35m -> 0.35/2.5 = 0.14) must be at slot 0
    EXPECT_NEAR(stacked[100], 0.35f / 2.5f, 1e-3f);

    // Hardware timestamp staleness check
    const uint64_t latest_ts = pipe.latestHardwareStampNs();
    EXPECT_FALSE(pipe.isStale(latest_ts + 100'000'000ULL)); // 0.1s < 0.25s
    EXPECT_TRUE(pipe.isStale(latest_ts + 300'000'000ULL));  // 0.3s > 0.25s

    // Also verify uint16 RealSense Z16 (millimeter) path
    std::vector<uint16_t> raw_u16(128 * 72, 1250); // 1.25m -> 0.5 normalized
    rl_master::perception::DepthFrameView u16_view;
    u16_view.data_raw_u16 = raw_u16.data();
    u16_view.u16_depth_scale = 0.001f;
    u16_view.width = 128;
    u16_view.height = 72;
    u16_view.hardware_stamp_ns = latest_ts + 33'000'000ULL;
    EXPECT_TRUE(pipe.pushFrame(u16_view));
    EXPECT_TRUE(pipe.copyStackedTensor(&stacked));
    EXPECT_NEAR(stacked[newest_offset + 100], 0.5f, 1e-3f);
}

TEST(TimestampedFeatureChannelTest, TracksHardwareStampFreshness)
{
    rl_master::perception::TimestampedFeatureChannel chan(4);
    rl_master::perception::TimestampedFeatureChannel::Snapshot snap;
    EXPECT_FALSE(chan.readLatest(&snap));

    chan.publish({1.0f, 2.0f, 3.0f, 4.0f}, 5'000'000'000ULL);
    EXPECT_TRUE(chan.readLatest(&snap));
    EXPECT_EQ(snap.seq, 1u);
    EXPECT_EQ(snap.values.size(), 4u);
    EXPECT_TRUE(chan.isFresh(5'100'000'000ULL, 0.2));
    EXPECT_FALSE(chan.isFresh(5'300'000'000ULL, 0.2));
}

} // namespace
