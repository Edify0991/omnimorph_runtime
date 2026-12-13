#include "rl_master/runtime/safety_supervisor.h"

#include <algorithm>
#include <cmath>
#include <sstream>

#include "rl_master/runtime/safety_utils.h"

namespace rl_master::runtime
{

const char *safetyViolationName(SafetyViolationCode code)
{
    switch (code)
    {
    case SafetyViolationCode::kNone: return "NONE";
    case SafetyViolationCode::kExternalEstop: return "EXTERNAL_ESTOP";
    case SafetyViolationCode::kNonFiniteState: return "NON_FINITE_STATE";
    case SafetyViolationCode::kNonFiniteCommand: return "NON_FINITE_COMMAND";
    case SafetyViolationCode::kTiltExceeded: return "TILT_EXCEEDED";
    case SafetyViolationCode::kImuWatchdogTimeout: return "IMU_WATCHDOG_TIMEOUT";
    case SafetyViolationCode::kMotorFeedbackTimeout: return "MOTOR_FEEDBACK_TIMEOUT";
    case SafetyViolationCode::kPolicyTimeout: return "POLICY_TIMEOUT";
    case SafetyViolationCode::kHardwareFault: return "HARDWARE_FAULT";
    default: return "UNKNOWN";
    }
}

SafetySupervisor::SafetySupervisor(SafetySupervisorConfig config)
    : config_(std::move(config))
{
}

void SafetySupervisor::configure(const SafetySupervisorConfig &config)
{
    config_ = config;
}

void SafetySupervisor::triggerEstop(const std::string &reason)
{
    latchViolation(SafetyViolationCode::kExternalEstop, reason.empty() ? "external E-Stop triggered" : reason);
}

void SafetySupervisor::resetLatch()
{
    latched_estop_ = false;
    last_code_ = SafetyViolationCode::kNone;
    last_reason_.clear();
    prev_safe_target_q_.clear();
}

void SafetySupervisor::latchViolation(SafetyViolationCode code, const std::string &reason)
{
    if (!latched_estop_)
    {
        latched_estop_ = true;
        last_code_ = code;
        last_reason_ = reason;
    }
}

void SafetySupervisor::rewriteSafeFallback(
    const hal::RobotHardwareState &state,
    hal::RobotHardwareCommand *cmd) const
{
    if (!cmd)
    {
        return;
    }
    const size_t n = !cmd->actuators.empty() ? cmd->actuators.size() : state.actuators.size();
    cmd->actuators.resize(n);

    const bool disable_mode = (config_.estop_mode == "disable");
    const bool hold_mode = (config_.estop_mode == "hold_pose");
    const float default_kd = (std::isfinite(config_.default_damping_kd) && config_.default_damping_kd >= 0.0f)
                                 ? config_.default_damping_kd
                                 : 3.0f;

    for (size_t i = 0; i < n; ++i)
    {
        auto &ac = cmd->actuators[i];
        const float safe_q =
            (i < state.actuators.size() && std::isfinite(state.actuators[i].q))
                ? state.actuators[i].q
                : 0.0f;
        float kd = default_kd;
        if (i < config_.per_joint_damping_kd.size() &&
            std::isfinite(config_.per_joint_damping_kd[i]) &&
            config_.per_joint_damping_kd[i] >= 0.0f)
        {
            kd = config_.per_joint_damping_kd[i];
        }

        ac.q = safe_q;
        ac.dq = 0.0f;
        ac.tau_ff = 0.0f;
        if (disable_mode)
        {
            ac.kp = 0.0f;
            ac.kd = 0.0f;
            ac.mode = hal::ActuatorMode::kDisabled;
        }
        else if (hold_mode)
        {
            ac.kp = (std::isfinite(ac.kp) && ac.kp > 0.0f) ? ac.kp : 0.0f;
            ac.kd = kd;
            ac.mode = hal::ActuatorMode::kPosition;
        }
        else
        {
            // Default: passive damping (kp=0, kd=safe_kd, tau=0)
            ac.kp = 0.0f;
            ac.kd = kd;
            ac.mode = hal::ActuatorMode::kPassiveDamping;
        }
    }
}

SafetyVerdict SafetySupervisor::supervise(
    double now_s,
    const hal::RobotHardwareState &state,
    double last_imu_s,
    double last_motor_s,
    double last_policy_s,
    hal::RobotHardwareCommand *cmd)
{
    SafetyVerdict verdict;

    if (!cmd)
    {
        latchViolation(SafetyViolationCode::kNonFiniteCommand, "null hardware command pointer");
        verdict.safe = false;
        verdict.latched_estop = true;
        verdict.code = last_code_;
        verdict.reason = last_reason_;
        return verdict;
    }

    // 1. Hardware fault flags & non-finite sensor feedback checks
    if (!latched_estop_)
    {
        for (size_t i = 0; i < state.actuators.size(); ++i)
        {
            const auto &a = state.actuators[i];
            if (a.fault_flags != 0)
            {
                latchViolation(
                    SafetyViolationCode::kHardwareFault,
                    "actuator " + std::to_string(i) + " reported fault_flags=" + std::to_string(a.fault_flags));
                break;
            }
            if (config_.estop_on_nan &&
                (!std::isfinite(a.q) || !std::isfinite(a.dq) || !std::isfinite(a.tau)))
            {
                latchViolation(
                    SafetyViolationCode::kNonFiniteState,
                    "actuator " + std::to_string(i) + " feedback contains NaN/Inf");
                break;
            }
        }
    }

    // 2. Watchdog checks
    if (!latched_estop_ && isWatchdogExpired(now_s, last_motor_s, config_.motor_feedback_timeout_s))
    {
        latchViolation(SafetyViolationCode::kMotorFeedbackTimeout, "motor feedback watchdog timeout");
    }
    if (!latched_estop_ && isWatchdogExpired(now_s, last_imu_s, config_.imu_timeout_s))
    {
        latchViolation(SafetyViolationCode::kImuWatchdogTimeout, "IMU watchdog timeout");
    }
    if (!latched_estop_ && isWatchdogExpired(now_s, last_policy_s, config_.policy_command_timeout_s))
    {
        latchViolation(SafetyViolationCode::kPolicyTimeout, "policy command watchdog timeout");
    }

    // 3. Attitude / tilt cutoff check
    if (!latched_estop_ && config_.enable_tilt_cutoff && config_.max_tilt_rad > 0.0f && state.imu.valid)
    {
        const float tilt = computeTiltAngleRadFromQuatXyzw(state.imu.quat_xyzw);
        if (tilt > config_.max_tilt_rad)
        {
            std::ostringstream oss;
            oss << "base tilt " << tilt << " rad exceeded max_tilt_rad " << config_.max_tilt_rad;
            latchViolation(SafetyViolationCode::kTiltExceeded, oss.str());
        }
    }

    // 4. Non-finite command check
    if (!latched_estop_ && config_.estop_on_nan)
    {
        for (size_t i = 0; i < cmd->actuators.size(); ++i)
        {
            const auto &c = cmd->actuators[i];
            if (!std::isfinite(c.q) || !std::isfinite(c.dq) ||
                !std::isfinite(c.kp) || !std::isfinite(c.kd) || !std::isfinite(c.tau_ff))
            {
                latchViolation(
                    SafetyViolationCode::kNonFiniteCommand,
                    "command for actuator " + std::to_string(i) + " contains NaN/Inf");
                break;
            }
        }
    }

    // 5. If latched in E-Stop, rewrite command to safe passive damping / disable
    if (latched_estop_)
    {
        rewriteSafeFallback(state, cmd);
        verdict.safe = false;
        verdict.latched_estop = true;
        verdict.code = last_code_;
        verdict.reason = last_reason_;
        return verdict;
    }

    // 6. Safe path: enforce soft position limits, slew rate, and torque limits
    const size_t n = cmd->actuators.size();
    if (prev_safe_target_q_.size() != n)
    {
        prev_safe_target_q_.resize(n);
        for (size_t i = 0; i < n; ++i)
        {
            prev_safe_target_q_[i] =
                (i < state.actuators.size() && std::isfinite(state.actuators[i].q))
                    ? state.actuators[i].q
                    : cmd->actuators[i].q;
        }
    }

    for (size_t i = 0; i < n; ++i)
    {
        auto &c = cmd->actuators[i];
        bool clamped = false;

        if (i < config_.joint_pos_min.size() && i < config_.joint_pos_max.size() &&
            config_.joint_pos_min[i] <= config_.joint_pos_max[i])
        {
            const float bounded = std::clamp(c.q, config_.joint_pos_min[i], config_.joint_pos_max[i]);
            if (bounded != c.q)
            {
                c.q = bounded;
                clamped = true;
            }
        }

        if (config_.max_delta_q_per_step > 0.0f &&
            (c.mode == hal::ActuatorMode::kPosition || c.mode == hal::ActuatorMode::kMitPd))
        {
            const float delta = c.q - prev_safe_target_q_[i];
            const float limited = std::clamp(delta, -config_.max_delta_q_per_step, config_.max_delta_q_per_step);
            if (limited != delta)
            {
                c.q = prev_safe_target_q_[i] + limited;
                clamped = true;
            }
        }
        prev_safe_target_q_[i] = c.q;

        if (i < config_.joint_tau_max.size() && config_.joint_tau_max[i] > 0.0f)
        {
            const float lim = std::abs(config_.joint_tau_max[i]);
            const float bounded = std::clamp(c.tau_ff, -lim, lim);
            if (bounded != c.tau_ff)
            {
                c.tau_ff = bounded;
                clamped = true;
            }
        }

        if (clamped)
        {
            ++verdict.clamped_joint_count;
        }
    }

    verdict.safe = true;
    verdict.latched_estop = false;
    verdict.code = SafetyViolationCode::kNone;
    return verdict;
}

} // namespace rl_master::runtime
