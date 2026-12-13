#include <gtest/gtest.h>

#include <memory>
#include <string>
#include <vector>

#include "rl_master/hal/robot_hal.h"
#include "rl_master/kinematics/robot_kinematics_adapter.h"
#include "rl_master/runtime/async_policy_executor.h"
#include "rl_master/runtime/safety_supervisor.h"
#include "rl_master/observation_term_registry.h"
#include <chrono>
#include <cmath>
#include <limits>
#include <thread>

namespace
{

TEST(RobotHalTest, SupportsArbitraryMorphologiesBeyond30DoF)
{
    auto quad_hal = rl_master::hal::HalRegistry::instance().create("mock", 12);
    ASSERT_NE(quad_hal, nullptr);
    EXPECT_EQ(quad_hal->actuatorCount(), 12u);
    quad_hal->connect();

    rl_master::hal::RobotHardwareState state;
    EXPECT_TRUE(quad_hal->readState(&state));
    EXPECT_EQ(state.actuators.size(), 12u);

    // 45-DoF humanoid with dexterous hands (exceeds legacy 30-slot JC01 SHM limit)
    auto dex_hal = rl_master::hal::HalRegistry::instance().create("mock", 45);
    ASSERT_NE(dex_hal, nullptr);
    EXPECT_EQ(dex_hal->actuatorCount(), 45u);
    dex_hal->connect();
    EXPECT_TRUE(dex_hal->readState(&state));
    EXPECT_EQ(state.actuators.size(), 45u);

    EXPECT_TRUE(dex_hal->enterPassiveDamping(4.5f));
    auto *mock_ptr = dynamic_cast<rl_master::hal::LoopbackMockHal *>(dex_hal.get());
    ASSERT_NE(mock_ptr, nullptr);
    EXPECT_EQ(mock_ptr->lastWrittenCommand().actuators.size(), 45u);
    for (const auto &ac : mock_ptr->lastWrittenCommand().actuators)
    {
        EXPECT_EQ(ac.mode, rl_master::hal::ActuatorMode::kPassiveDamping);
        EXPECT_FLOAT_EQ(ac.kp, 0.0f);
        EXPECT_FLOAT_EQ(ac.kd, 4.5f);
        EXPECT_FLOAT_EQ(ac.tau_ff, 0.0f);
    }
}

TEST(RobotHalTest, SupportsDynamicExternalPluginRegistration)
{
    class CustomQuadrupedHal final : public rl_master::hal::IRobotHal
    {
    public:
        explicit CustomQuadrupedHal(size_t n) : n_(n) {}
        std::string halId() const override { return "unitree_go2_custom"; }
        size_t actuatorCount() const override { return n_; }
        void connect() override {}
        bool readState(rl_master::hal::RobotHardwareState *out) override
        {
            out->actuators.assign(n_, rl_master::hal::ActuatorState{});
            return true;
        }
        bool writeCommand(const rl_master::hal::RobotHardwareCommand &cmd) override
        {
            return cmd.actuators.size() == n_;
        }
    private:
        size_t n_;
    };

    auto &reg = rl_master::hal::HalRegistry::instance();
    reg.registerHal("unitree_go2_custom", [](size_t n) {
        return std::make_unique<CustomQuadrupedHal>(n == 0 ? 12 : n);
    });
    EXPECT_TRUE(reg.hasHal("UNITREE_GO2_CUSTOM"));
    auto hal = reg.create("unitree_go2_custom", 12);
    ASSERT_NE(hal, nullptr);
    EXPECT_EQ(hal->halId(), "unitree_go2_custom");
    EXPECT_EQ(hal->actuatorCount(), 12u);
}

TEST(KinematicsRegistryTest, SupportsDynamicAdapterRegistration)
{
    class WheelLegKinematics final : public rl_master::kinematics::RobotKinematicsAdapter
    {
    public:
        std::string adapterId() const override { return "wheel_leg_v1"; }
        void configure(const std::vector<std::string> &, const std::vector<std::string> &, const JointGroupsConfig &) override {}
        std::vector<JointData> motorToJoint(const std::vector<JointData> &, const std::vector<JointData> &d) override { return d; }
        std::vector<JointData> jointToMotor(const std::vector<JointData> &, const std::vector<JointData> &, const std::vector<JointData> &d) override { return d; }
    };

    auto &reg = rl_master::kinematics::KinematicsAdapterRegistry::instance();
    reg.registerAdapter("wheel_leg_v1", []() { return std::make_unique<WheelLegKinematics>(); });
    EXPECT_TRUE(reg.hasAdapter("wheel_leg_v1"));
    auto adapter = rl_master::kinematics::createRobotKinematicsAdapter("WHEEL_LEG_V1");
    ASSERT_NE(adapter, nullptr);
    EXPECT_EQ(adapter->adapterId(), "wheel_leg_v1");
}


TEST(SafetySupervisorTest, EnforcesLimitsAndLatchesPassiveDampingOnFaults)
{
    rl_master::runtime::SafetySupervisorConfig cfg;
    cfg.estop_mode = "passive_damping";
    cfg.default_damping_kd = 4.0f;
    cfg.enable_tilt_cutoff = true;
    cfg.max_tilt_rad = 1.0f;
    cfg.imu_timeout_s = 0.2;
    cfg.motor_feedback_timeout_s = 0.1;
    cfg.joint_pos_min = {-1.0f, -1.0f};
    cfg.joint_pos_max = {1.0f, 1.0f};
    cfg.joint_tau_max = {20.0f, 20.0f};
    cfg.max_delta_q_per_step = 0.25f;

    rl_master::runtime::SafetySupervisor sup(cfg);

    rl_master::hal::RobotHardwareState state;
    state.actuators.resize(2);
    state.actuators[0].q = 0.0f; state.actuators[0].valid = true;
    state.actuators[1].q = 0.0f; state.actuators[1].valid = true;
    state.imu.valid = true;
    state.imu.quat_xyzw = {0.0f, 0.0f, 0.0f, 1.0f};

    // Normal command exceeding slew-rate and torque limits -> safely clamped
    rl_master::hal::RobotHardwareCommand cmd;
    cmd.actuators.resize(2);
    cmd.actuators[0] = {0.8f, 0.0f, 50.0f, 2.0f, 35.0f, rl_master::hal::ActuatorMode::kMitPd};
    cmd.actuators[1] = {-2.5f, 0.0f, 50.0f, 2.0f, -5.0f, rl_master::hal::ActuatorMode::kMitPd};

    auto v1 = sup.supervise(10.0, state, 9.95, 9.98, 9.98, &cmd);
    EXPECT_TRUE(v1.safe);
    EXPECT_FALSE(v1.latched_estop);
    EXPECT_EQ(v1.clamped_joint_count, 2u);
    EXPECT_NEAR(cmd.actuators[0].q, 0.25f, 1e-5f);     // slew-rate clamped from 0.0 -> 0.25
    EXPECT_FLOAT_EQ(cmd.actuators[0].tau_ff, 20.0f);   // torque clamped
    EXPECT_NEAR(cmd.actuators[1].q, -0.25f, 1e-5f);    // pos + slew-rate clamped

    // NaN in command -> latches E-Stop and forces passive damping (kp=0, kd=4.0, tau=0)
    cmd.actuators[0].q = std::numeric_limits<float>::quiet_NaN();
    auto v2 = sup.supervise(10.01, state, 9.99, 10.0, 10.0, &cmd);
    EXPECT_FALSE(v2.safe);
    EXPECT_TRUE(v2.latched_estop);
    EXPECT_EQ(v2.code, rl_master::runtime::SafetyViolationCode::kNonFiniteCommand);
    for (const auto &ac : cmd.actuators)
    {
        EXPECT_EQ(ac.mode, rl_master::hal::ActuatorMode::kPassiveDamping);
        EXPECT_FLOAT_EQ(ac.kp, 0.0f);
        EXPECT_FLOAT_EQ(ac.kd, 4.0f);
        EXPECT_FLOAT_EQ(ac.tau_ff, 0.0f);
    }

    // Reset latch and verify IMU watchdog triggers E-Stop
    sup.resetLatch();
    cmd.actuators[0] = {0.0f, 0.0f, 50.0f, 2.0f, 0.0f, rl_master::hal::ActuatorMode::kMitPd};
    cmd.actuators[1] = {0.0f, 0.0f, 50.0f, 2.0f, 0.0f, rl_master::hal::ActuatorMode::kMitPd};
    auto v3 = sup.supervise(10.5, state, 10.0, 10.48, 10.48, &cmd); // IMU age=0.5s > 0.2s
    EXPECT_FALSE(v3.safe);
    EXPECT_EQ(v3.code, rl_master::runtime::SafetyViolationCode::kImuWatchdogTimeout);

    // Reset latch and verify 90-degree tilt triggers E-Stop
    sup.resetLatch();
    const float s45 = std::sin(3.14159265f / 4.0f);
    state.imu.quat_xyzw = {s45, 0.0f, 0.0f, s45}; // 90 deg roll > 1.0 rad
    cmd.actuators[0] = {0.0f, 0.0f, 50.0f, 2.0f, 0.0f, rl_master::hal::ActuatorMode::kMitPd};
    cmd.actuators[1] = {0.0f, 0.0f, 50.0f, 2.0f, 0.0f, rl_master::hal::ActuatorMode::kMitPd};
    auto v4 = sup.supervise(10.6, state, 10.58, 10.59, 10.59, &cmd);
    EXPECT_FALSE(v4.safe);
    EXPECT_EQ(v4.code, rl_master::runtime::SafetyViolationCode::kTiltExceeded);
}

TEST(AsyncPolicyExecutorTest, DecouplesSlowInferenceFromFastRealTimeLoop)
{
    // Simulate a heavy 25ms vision/VLA policy worker
    rl_master::runtime::AsyncPolicyExecutor executor([](const rl_master::runtime::AsyncStateSnapshot &s) {
        std::this_thread::sleep_for(std::chrono::milliseconds(25));
        if (!s.observation.empty() && s.observation[0] < -900.0f)
        {
            throw std::runtime_error("simulated policy runtime failure");
        }
        return std::vector<float>{static_cast<float>(s.seq), 2.0f};
    });

    executor.start();
    double max_rt_tick_ms = 0.0;
    rl_master::runtime::AsyncActionPacket pkt;

    // Simulate 15 fast 2ms (500Hz) RT control loop iterations
    for (uint64_t tick = 1; tick <= 15; ++tick)
    {
        const auto t0 = std::chrono::steady_clock::now();
        executor.submitState({tick, static_cast<double>(tick) * 0.002, {1.0f, 2.0f}});
        executor.latestAction(&pkt);
        const auto t1 = std::chrono::steady_clock::now();
        max_rt_tick_ms = std::max(max_rt_tick_ms, std::chrono::duration<double, std::milli>(t1 - t0).count());
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }

    // RT handoff must NEVER block on the 25ms inference worker
    EXPECT_LT(max_rt_tick_ms, 2.0);
    // Allow final inference to finish
    std::this_thread::sleep_for(std::chrono::milliseconds(40));
    EXPECT_TRUE(executor.latestAction(&pkt));
    EXPECT_TRUE(pkt.valid);
    EXPECT_FALSE(pkt.fault);
    EXPECT_GE(executor.completedInferences(), 1u);
    EXPECT_GE(executor.overwrittenSnapshots(), 1u);

    // Worker exception must be isolated into packet.fault without crashing RT thread
    executor.submitState({99, 1.0, {-999.0f}});
    std::this_thread::sleep_for(std::chrono::milliseconds(45));
    EXPECT_TRUE(executor.latestAction(&pkt));
    EXPECT_TRUE(pkt.fault);
    EXPECT_NE(pkt.error_message.find("simulated policy runtime failure"), std::string::npos);

    executor.stop();
}


TEST(ObservationTermRegistryTest, ResolvesCustomRegisteredTermsAndSupportsZeroAllocBuildInto)
{
    rl_master::ObservationTermDescriptor desc;
    desc.default_dim = 4;
    desc.supports_count = true;
    desc.gather = [](const ObservationTermConfig &term,
                     const RobotState &,
                     const Cmd &,
                     const std::vector<float> &,
                     double phase_t,
                     const Sim2realCfg &,
                     const std::vector<int> &,
                     const std::vector<int> &,
                     const ObservationFeatureContext &,
                     std::vector<float> *out) {
        const int n = term.count > 0 ? term.count : 4;
        for (int i = 0; i < n; ++i)
        {
            out->push_back(static_cast<float>(phase_t) + static_cast<float>(i));
        }
    };
    rl_master::ObservationTermRegistry::instance().registerTerm("quadruped_foot_contacts", desc);
    EXPECT_TRUE(rl_master::ObservationTermRegistry::instance().hasTerm("quadruped_foot_contacts"));

    ObservationTermConfig t1;
    t1.name = "base_ang_vel";
    t1.count = 3;
    ObservationTermConfig t2;
    t2.name = "quadruped_foot_contacts";
    t2.count = 4;

    ObservationManifest manifest({t1, t2});
    ObservationBuilder builder(manifest);
    EXPECT_EQ(builder.expectedDim(), 7u);

    RobotState robot;
    robot.base_ang_vel = {1.0f, 2.0f, 3.0f};
    Cmd cmd{};
    Sim2realCfg cfg;
    cfg.scales.ang_vel = 0.5f;
    cfg.clip_observations = 100.0f;

    std::vector<float> buffer;
    buffer.reserve(16);
    const float *initial_data_ptr = buffer.data();

    builder.buildInto(robot, cmd, {}, 10.0, cfg, {}, {}, {}, &buffer);
    EXPECT_EQ(buffer.data(), initial_data_ptr); // Zero heap reallocation
    ASSERT_EQ(buffer.size(), 7u);
    EXPECT_FLOAT_EQ(buffer[0], 0.5f);
    EXPECT_FLOAT_EQ(buffer[1], 1.0f);
    EXPECT_FLOAT_EQ(buffer[2], 1.5f);
    EXPECT_FLOAT_EQ(buffer[3], 10.0f);
    EXPECT_FLOAT_EQ(buffer[6], 13.0f);
}

} // namespace
