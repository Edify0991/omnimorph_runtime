// Minimal External RobotHAL Plugin Template (Zero changes to omnimorph_core!)
// Compile this file into your own robot bridge library and link `rl_master::omnimorph_core`.

#include <chrono>
#include <memory>
#include <string>

#include "rl_master/hal/robot_hal.h"

namespace my_robot
{

class MyRobotHal final : public rl_master::hal::IRobotHal
{
public:
    explicit MyRobotHal(size_t dof) : dof_(dof == 0 ? 12 : dof) {}

    std::string halId() const override { return "my_robot_hal"; }
    size_t actuatorCount() const override { return dof_; }

    void connect() override
    {
        // TODO: Open CAN / EtherCAT / UDP / vendor SDK channel here.
        connected_ = true;
    }

    void disconnect() override
    {
        // TODO: Ensure hardware enters passive damping before closing transport.
        enterPassiveDamping(3.0f);
        connected_ = false;
    }

    bool readState(rl_master::hal::RobotHardwareState *out_state) override
    {
        if (!connected_ || !out_state) return false;
        out_state->stamp_ns = static_cast<uint64_t>(
            std::chrono::duration_cast<std::chrono::nanoseconds>(
                std::chrono::steady_clock::now().time_since_epoch())
                .count());
        out_state->actuators.resize(dof_);
        for (size_t i = 0; i < dof_; ++i)
        {
            // TODO: Populate q, dq, tau, temperature_c, fault_flags from your hardware SDK.
            out_state->actuators[i].valid = true;
        }
        // TODO: Populate out_state->imu with hardware capture timestamp and orientation [x,y,z,w].
        out_state->imu.valid = true;
        return true;
    }

    bool writeCommand(const rl_master::hal::RobotHardwareCommand &command) override
    {
        if (!connected_ || command.actuators.size() != dof_) return false;
        for (size_t i = 0; i < dof_; ++i)
        {
            const auto &c = command.actuators[i];
            if (c.mode == rl_master::hal::ActuatorMode::kPassiveDamping)
            {
                // TODO: Send pure damping (kp=0, kd=c.kd, tau=0) to motor i.
            }
            else if (c.mode == rl_master::hal::ActuatorMode::kDisabled)
            {
                // TODO: Disable motor i.
            }
            else
            {
                // TODO: Send MIT PD command (c.q, c.dq, c.kp, c.kd, c.tau_ff) to motor i.
            }
        }
        return true;
    }

private:
    size_t dof_ = 12;
    bool connected_ = false;
};

// Self-registers "my_robot_hal" into HalRegistry automatically on library load.
OMNIMORPH_REGISTER_HAL("my_robot_hal", [](size_t dof) {
    return std::make_unique<MyRobotHal>(dof);
});

} // namespace my_robot
