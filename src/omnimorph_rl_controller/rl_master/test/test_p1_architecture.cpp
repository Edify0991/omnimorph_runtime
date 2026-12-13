#include <gtest/gtest.h>

#include <memory>
#include <string>
#include <vector>

#include "rl_master/hal/robot_hal.h"
#include "rl_master/kinematics/robot_kinematics_adapter.h"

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

} // namespace
