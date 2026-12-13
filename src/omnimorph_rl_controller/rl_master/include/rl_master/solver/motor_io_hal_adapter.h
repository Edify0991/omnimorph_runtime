#ifndef RL_MASTER_SOLVER_MOTOR_IO_HAL_ADAPTER_H
#define RL_MASTER_SOLVER_MOTOR_IO_HAL_ADAPTER_H

#include <algorithm>
#include <array>
#include <chrono>
#include <memory>
#include <stdexcept>
#include <string>

#include "rl_master/hal/robot_hal.h"
#include "rl_master/solver/motor_io_backend.h"

namespace rl_master::solver
{

// Bridges legacy fixed-slot MotorIoBackend implementations (JC01 SHM, Unitree G1 SDK2/ROS2)
// into the morphology-agnostic dynamic-DOF IRobotHal contract.
class MotorIoHalAdapter final : public rl_master::hal::IRobotHal
{
public:
    MotorIoHalAdapter(std::unique_ptr<MotorIoBackend> backend, size_t actuator_count)
        : backend_(std::move(backend)),
          actuator_count_(actuator_count)
    {
        if (!backend_)
        {
            throw std::invalid_argument("MotorIoHalAdapter requires non-null MotorIoBackend");
        }
        if (actuator_count_ > kMotorShmSlotCount)
        {
            throw std::runtime_error(
                "Legacy MotorIoBackend '" + backend_->backendId() +
                "' supports at most " + std::to_string(kMotorShmSlotCount) +
                " actuators; requested " + std::to_string(actuator_count_) +
                ". Implement a native IRobotHal plugin for >30 DoF robots.");
        }
    }

    std::string halId() const override { return backend_->backendId(); }
    size_t actuatorCount() const override { return actuator_count_; }
    void connect() override { backend_->connect(); }

    bool readState(rl_master::hal::RobotHardwareState *out_state) override
    {
        if (!out_state)
        {
            return false;
        }
        std::array<MotorHandle, kMotorShmSlotCount> fb{};
        backend_->readFeedback(&fb);
        out_state->stamp_ns = static_cast<uint64_t>(
            std::chrono::duration_cast<std::chrono::nanoseconds>(
                std::chrono::steady_clock::now().time_since_epoch())
                .count());
        out_state->actuators.resize(actuator_count_);
        for (size_t i = 0; i < actuator_count_; ++i)
        {
            out_state->actuators[i].q = fb[i].io.feedback.feedback_pos;
            out_state->actuators[i].dq = fb[i].io.feedback.feedback_speed;
            out_state->actuators[i].tau = fb[i].io.feedback.feedback_torque;
            out_state->actuators[i].valid = true;
        }
        return true;
    }

    bool writeCommand(const rl_master::hal::RobotHardwareCommand &command) override
    {
        if (command.actuators.size() != actuator_count_)
        {
            return false;
        }
        std::array<MotorHandle, kMotorShmSlotCount> target{};
        for (size_t i = 0; i < actuator_count_; ++i)
        {
            const auto &c = command.actuators[i];
            JointData jd{};
            jd.q = c.q;
            jd.dq = c.dq;
            jd.tau = c.tau_ff;
            jd.kp = c.kp;
            jd.kd = c.kd;
            switch (c.mode)
            {
            case rl_master::hal::ActuatorMode::kDisabled:
                jd.mode = static_cast<MotorRunMode>(0);
                break;
            case rl_master::hal::ActuatorMode::kPosition:
                jd.mode = RUN_MODE_CSP;
                break;
            case rl_master::hal::ActuatorMode::kTorque:
                jd.mode = RUN_MODE_CST;
                break;
            case rl_master::hal::ActuatorMode::kPassiveDamping:
                jd.mode = RUN_MODE_R1;
                jd.kp = 0.0f;
                jd.tau = 0.0f;
                jd.dq = 0.0f;
                break;
            case rl_master::hal::ActuatorMode::kVelocity:
            case rl_master::hal::ActuatorMode::kMitPd:
            default:
                jd.mode = RUN_MODE_R1;
                break;
            }
            target[i].run_mode = static_cast<uint8_t>(jd.mode);
            target[i].io.target.target_pos = jd.q;
            target[i].io.target.target_speed = jd.dq;
            target[i].io.target.target_torque = jd.tau;
            backend_->writePdGains(i, &target[i], jd);
        }
        backend_->writeTarget(target);
        return true;
    }

private:
    std::unique_ptr<MotorIoBackend> backend_;
    size_t actuator_count_ = 0;
};

} // namespace rl_master::solver

#endif // RL_MASTER_SOLVER_MOTOR_IO_HAL_ADAPTER_H
