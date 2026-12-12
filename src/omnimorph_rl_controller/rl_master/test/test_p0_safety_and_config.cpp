#include <gtest/gtest.h>

#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <limits>
#include <string>
#include <vector>

#include "rl_master/command_runtime_mode.h"
#include "rl_master/deploy_state_machine.h"
#include "rl_master/rl_cfg.h"
#include "rl_master/rl_protocol.h"
#include "rl_master/runtime/safety_utils.h"

namespace
{

TEST(SafetyUtilsTest, DetectsNonFiniteCommands)
{
    rl_master::RobotCommandData cmd;
    cmd.open_rl = rl_master::kOpenRlPolicyEnabled;
    cmd.joint_target_q = {0.1f, -0.2f, 0.3f};
    cmd.joint_target_dq = {0.0f, 0.0f, 0.0f};
    cmd.joint_target_tau = {1.0f, -1.0f, 0.5f};
    EXPECT_FALSE(rl_master::runtime::hasNonFiniteCommand(cmd));

    cmd.joint_target_q[1] = std::numeric_limits<float>::quiet_NaN();
    EXPECT_TRUE(rl_master::runtime::hasNonFiniteCommand(cmd));

    cmd.joint_target_q[1] = 0.0f;
    cmd.joint_target_tau[2] = std::numeric_limits<float>::infinity();
    EXPECT_TRUE(rl_master::runtime::hasNonFiniteCommand(cmd));

    cmd.joint_target_tau[2] = 0.0f;
    cmd.open_rl = -std::numeric_limits<float>::infinity();
    EXPECT_TRUE(rl_master::runtime::hasNonFiniteCommand(cmd));
}

TEST(SafetyUtilsTest, TiltAngleFromQuaternionIsExactAndYawInvariant)
{
    constexpr float kPi = 3.14159265358979323846f;
    // Upright identity [x, y, z, w]
    EXPECT_NEAR(rl_master::runtime::computeTiltAngleRadFromQuatXyzw(std::array<float, 4>{0.0f, 0.0f, 0.0f, 1.0f}), 0.0f, 1e-5f);

    // Pure 90 deg yaw around Z -> 0 deg tilt
    const float s45 = std::sin(kPi / 4.0f);
    const float c45 = std::cos(kPi / 4.0f);
    EXPECT_NEAR(rl_master::runtime::computeTiltAngleRadFromQuatXyzw(std::array<float, 4>{0.0f, 0.0f, s45, c45}), 0.0f, 1e-5f);

    // 90 deg roll around X -> pi/2 tilt
    EXPECT_NEAR(rl_master::runtime::computeTiltAngleRadFromQuatXyzw(std::array<float, 4>{s45, 0.0f, 0.0f, c45}), kPi / 2.0f, 1e-4f);

    // 180 deg inverted around Y -> pi tilt
    EXPECT_NEAR(rl_master::runtime::computeTiltAngleRadFromQuatXyzw(std::array<float, 4>{0.0f, 1.0f, 0.0f, 0.0f}), kPi, 1e-4f);
}

TEST(SafetyUtilsTest, WatchdogChecksTimeoutSafely)
{
    EXPECT_FALSE(rl_master::runtime::isWatchdogExpired(10.0, 9.95, 0.1));
    EXPECT_TRUE(rl_master::runtime::isWatchdogExpired(10.0, 9.80, 0.1));
    EXPECT_FALSE(rl_master::runtime::isWatchdogExpired(10.0, 0.0, 0.1));   // uninitialized
    EXPECT_FALSE(rl_master::runtime::isWatchdogExpired(10.0, 1.0, 0.0));   // disabled
}

TEST(SafetyUtilsTest, PeriodicDeadlineSkipsMissedPeriodsWithoutCatchUpBurst)
{
    constexpr long kPeriodNs = 2'000'000L; // 2ms (500Hz)
    struct timespec next{10, 0};
    struct timespec now_on_time{10, 500'000L}; // 0.5ms into tick

    EXPECT_EQ(rl_master::runtime::advancePeriodicDeadlineNs(&next, now_on_time, kPeriodNs), 0);
    EXPECT_EQ(next.tv_sec, 10);
    EXPECT_EQ(next.tv_nsec, 2'000'000L);

    // Simulate a 50ms stall (25 missed periods)
    struct timespec now_overrun{10, 52'500'000L};
    const int skipped = rl_master::runtime::advancePeriodicDeadlineNs(&next, now_overrun, kPeriodNs);
    EXPECT_GT(skipped, 20);
    // Next deadline must be strictly in the future (now + period), preventing zero-sleep burst
    EXPECT_EQ(next.tv_sec, 10);
    EXPECT_EQ(next.tv_nsec, 54'500'000L);
}

TEST(SafetyUtilsTest, UnitreeGainPreservesIntentionalPassiveDamping)
{
    // Intentional passive damping: kp == 0, kd == 3.0 -> MUST NOT clobber kp with default 100.0
    EXPECT_FLOAT_EQ(rl_master::runtime::resolveUnitreePdGain(0.0f, 3.0f, true, 100.0f), 0.0f);
    EXPECT_FLOAT_EQ(rl_master::runtime::resolveUnitreePdGain(0.0f, 3.0f, false, 1.0f), 3.0f);

    // Normal PD control
    EXPECT_FLOAT_EQ(rl_master::runtime::resolveUnitreePdGain(80.0f, 2.5f, true, 100.0f), 80.0f);
    EXPECT_FLOAT_EQ(rl_master::runtime::resolveUnitreePdGain(80.0f, 2.5f, false, 1.0f), 2.5f);

    // Uninitialized (0, 0) falls back to safe defaults
    EXPECT_FLOAT_EQ(rl_master::runtime::resolveUnitreePdGain(0.0f, 0.0f, true, 100.0f), 100.0f);
    EXPECT_FLOAT_EQ(rl_master::runtime::resolveUnitreePdGain(0.0f, 0.0f, false, 1.0f), 1.0f);
}

TEST(CommandRuntimeModeTest, DistinguishesEstopFromHold)
{
    const auto estop_dec = rl_master::resolveCommandRuntimeMode(true, rl_master::kOpenRlEstop);
    EXPECT_EQ(estop_dec.mode, rl_master::CommandRuntimeMode::kEstop);
    EXPECT_FALSE(estop_dec.open_rl_active);
    EXPECT_STREQ(rl_master::commandRuntimeModeName(estop_dec.mode), "estop");

    const auto hold_dec = rl_master::resolveCommandRuntimeMode(true, rl_master::kOpenRlDisabled);
    EXPECT_EQ(hold_dec.mode, rl_master::CommandRuntimeMode::kHold);
    EXPECT_FALSE(hold_dec.open_rl_active);
}

TEST(DeployStateMachineTest, EstopLatchesAndBlocksRestart)
{
    rl_master::DeployStateMachine sm;
    Sim2realCfg cfg;
    cfg.zeroing_duration_s = 0.05;
    cfg.startup_completion_action = "running";
    sm.configure(cfg);
    sm.initialize({0.0f, 0.0f}, {0.0f, 0.0f}, 0);

    // Complete startup zeroing, then enter RUNNING
    sm.update(rl_master::kCtrlWordStartPolicy, 0.0, {0.0f, 0.0f}, {0.0f, 0.0f});
    sm.update(rl_master::kCtrlWordStartPolicy, 0.1, {0.0f, 0.0f}, {0.0f, 0.0f});
    auto out_start = sm.update(rl_master::kCtrlWordStartPolicy, 0.2, {0.0f, 0.0f}, {0.0f, 0.0f});
    EXPECT_EQ(out_start.state, rl_master::DeployLifecycleState::kRunning);
    EXPECT_TRUE(out_start.enable_policy);

    auto out_estop = sm.update(rl_master::kCtrlWordEstop, 1.1, {0.1f, -0.1f}, {0.0f, 0.0f});
    EXPECT_EQ(out_estop.state, rl_master::DeployLifecycleState::kEstop);
    EXPECT_FALSE(out_estop.enable_policy);

    // Subsequent start command must remain latched in ESTOP
    auto out_retry = sm.update(rl_master::kCtrlWordStartPolicy, 1.2, {0.1f, -0.1f}, {0.0f, 0.0f});
    EXPECT_EQ(out_retry.state, rl_master::DeployLifecycleState::kEstop);
    EXPECT_FALSE(out_retry.enable_policy);
}

TEST(ConfigRuntimeTest, SafetyDefaultsAndRootDirEnvResolution)
{
    Sim2realCfg cfg;
    EXPECT_EQ(cfg.safety.estop_mode, "passive_damping");
    EXPECT_TRUE(cfg.safety.estop_on_nan_command);
    EXPECT_GT(cfg.safety.estop_damping_kd, 0.0f);

    const auto tmp_dir = std::filesystem::temp_directory_path();
    ::setenv("OMNIMORPH_RL_MASTER_ROOT", tmp_dir.c_str(), 1);
    const auto resolved = resolveDefaultRlMasterRootDir();
    EXPECT_EQ(std::filesystem::weakly_canonical(resolved), std::filesystem::weakly_canonical(tmp_dir));
    ::unsetenv("OMNIMORPH_RL_MASTER_ROOT");
}

} // namespace
