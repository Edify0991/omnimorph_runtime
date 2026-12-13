#include <gtest/gtest.h>

#include <cstdint>
#include <vector>

#include "rl_master/perception/depth_pipeline.h"
#include "rl_master/policy_bundle.h"
#include "rl_master/onnx_policy_runner.h"
#include <onnxruntime_cxx_api.h>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>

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


TEST(PolicyBundleTest, LoadsSelfDescribingQuadrupedBundleAndAppliesToSim2realCfg)
{
    const auto tmp_dir = std::filesystem::temp_directory_path() / "omnimorph_test_quad_bundle";
    std::filesystem::create_directories(tmp_dir);
    const auto yaml_path = tmp_dir / "policy_bundle.yaml";
    {
        std::ofstream ofs(yaml_path);
        ofs << R"(
schema_version: 1
name: unitree_go2_walk_v1
policy_family: locomotion
robot:
  id: unitree_go2
  morphology: quadruped
  joint_names:
    - FL_hip
    - FL_thigh
    - FL_calf
    - FR_hip
    - FR_thigh
    - FR_calf
    - RL_hip
    - RL_thigh
    - RL_calf
    - RR_hip
    - RR_thigh
    - RR_calf
  default_joint_pos: [0.0, 0.8, -1.5, 0.0, 0.8, -1.5, 0.0, 0.8, -1.5, 0.0, 0.8, -1.5]
  kp: [25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25]
  kd: [0.5, 0.5, 0.5, 0.5, 0.5, 0.5, 0.5, 0.5, 0.5, 0.5, 0.5, 0.5]
  torque_limits: [23.7, 23.7, 35.5, 23.7, 23.7, 35.5, 23.7, 23.7, 35.5, 23.7, 23.7, 35.5]
model:
  policy_onnx: policy.onnx
  obs_input_name: obs
  action_output_name: actions
runtime:
  control_hz: 50
  solver_hz: 500
  obs_history_length: 1
  action_scale: 0.25
observation_terms:
  - name: base_ang_vel
    count: 3
  - name: projected_gravity
    count: 3
  - name: command
    count: 3
  - name: joint_pos
    count: 12
  - name: joint_vel
    count: 12
  - name: last_action
    count: 12
safety:
  estop_mode: passive_damping
  estop_damping_kd: 2.5
  enable_tilt_cutoff: true
  max_tilt_rad: 1.2
)";
    }

    const auto bundle = rl_master::PolicyBundle::loadFromPath(tmp_dir);
    EXPECT_EQ(bundle.name, "unitree_go2_walk_v1");
    EXPECT_EQ(bundle.morphology, "quadruped");
    EXPECT_EQ(bundle.joint_names.size(), 12u);

    const auto manifest = bundle.toObservationManifest();
    ObservationBuilder builder(manifest);
    EXPECT_EQ(builder.expectedDim(), 45u); // 3+3+3+12+12+12

    Sim2realCfg cfg;
    bundle.applyToSim2realCfg(&cfg);
    EXPECT_EQ(cfg.robot_id, "unitree_go2");
    EXPECT_EQ(cfg.robot_morphology, "quadruped");
    EXPECT_EQ(cfg.action_dim, 12);
    EXPECT_EQ(cfg.safety.estop_mode, "passive_damping");
    EXPECT_FLOAT_EQ(cfg.safety.estop_damping_kd, 2.5f);
    EXPECT_TRUE(cfg.safety.enable_tilt_cutoff);

    std::filesystem::remove_all(tmp_dir);
}

TEST(LegacyOnnxCompatibilityTest, ExistingPoliciesLoadAndInferCleanlyWhenMirrorPresent)
{
    // If OMNIMORPH_LEGACY_POLICIES_DIR is set (pointing to existing checkpoints),
    // verify real legacy ONNX policies (AMP / GMT / BeyondMimic / OpenTrack) load and run cleanly!
    const char *dir_env = std::getenv("OMNIMORPH_LEGACY_POLICIES_DIR");
    if (!dir_env || dir_env[0] == '\0')
    {
        GTEST_SKIP() << "OMNIMORPH_LEGACY_POLICIES_DIR not set; skipping live ONNX checkpoint smoke test.";
    }

    const std::filesystem::path pol_dir(dir_env);
    struct Case { const char *file; int obs_dim; int obs_stack_n; int action_dim; };
    const std::vector<Case> cases = {
        {"Jingchu01-AMP-Flat_model_18500.onnx", 93, 4, 28},
        {"policy_0520_1.onnx", 93, 10, 28},
    };

    Ort::Env env(ORT_LOGGING_LEVEL_WARNING, "legacy_onnx_compat_test");
    int tested = 0;
    for (const auto &c : cases)
    {
        const auto onnx_path = pol_dir / c.file;
        if (!std::filesystem::exists(onnx_path))
        {
            continue;
        }
        Sim2realCfg cfg;
        cfg.policy_path = onnx_path.string();
        cfg.policy_name = c.file;
        cfg.obs_dim = c.obs_dim;
        cfg.obs_stack_N = c.obs_stack_n;
        cfg.action_dim = c.action_dim;
        cfg.enable_metadata_check = false;

        OnnxPolicyRunner runner(env, onnx_path.string(), cfg, c.file);
        runner.init();
        std::vector<float> obs_frame(static_cast<size_t>(c.obs_dim), 0.0f);
        std::vector<float> stacked_obs(static_cast<size_t>(c.obs_dim * c.obs_stack_n), 0.0f);
        std::vector<float> last_act(static_cast<size_t>(c.action_dim), 0.0f);
        auto res = runner.forward(stacked_obs, obs_frame, last_act, {}, true);
        ASSERT_EQ(res.action.size(), static_cast<size_t>(c.action_dim));
        for (float v : res.action)
        {
            EXPECT_TRUE(std::isfinite(v)) << "Non-finite action from legacy policy " << c.file;
        }
        ++tested;
    }
    EXPECT_GT(tested, 0) << "Expected at least one legacy ONNX checkpoint in " << pol_dir;
}

} // namespace
