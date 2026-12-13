#ifndef RL_MASTER_RUNTIME_SAFETY_SUPERVISOR_H
#define RL_MASTER_RUNTIME_SAFETY_SUPERVISOR_H

#include <cstdint>
#include <string>
#include <vector>

#include "rl_master/hal/robot_hal.h"

namespace rl_master::runtime
{

enum class SafetyViolationCode : uint8_t
{
    kNone = 0,
    kExternalEstop = 1,
    kNonFiniteState = 2,
    kNonFiniteCommand = 3,
    kTiltExceeded = 4,
    kImuWatchdogTimeout = 5,
    kMotorFeedbackTimeout = 6,
    kPolicyTimeout = 7,
    kHardwareFault = 8
};

const char *safetyViolationName(SafetyViolationCode code);

struct SafetySupervisorConfig
{
    // "passive_damping" (default safe), "disable", or "hold_pose"
    std::string estop_mode = "passive_damping";
    float default_damping_kd = 3.0f;
    std::vector<float> per_joint_damping_kd;

    bool estop_on_nan = true;
    bool enable_tilt_cutoff = true;
    float max_tilt_rad = 1.25f;

    // Watchdog timeouts in seconds (<= 0 disables that watchdog channel)
    double imu_timeout_s = 0.25;
    double motor_feedback_timeout_s = 0.10;
    double policy_command_timeout_s = 0.0;

    // Optional per-joint limits (empty disables that limit)
    std::vector<float> joint_pos_min;
    std::vector<float> joint_pos_max;
    std::vector<float> joint_tau_max;
    // Max change in commanded position per control tick (rad); <= 0 disables
    float max_delta_q_per_step = 0.0f;
};

struct SafetyVerdict
{
    bool safe = true;
    bool latched_estop = false;
    SafetyViolationCode code = SafetyViolationCode::kNone;
    std::string reason;
    uint64_t clamped_joint_count = 0;
};

// Unbypassable safety gate positioned between controller/policy outputs and RobotHAL.
class SafetySupervisor
{
public:
    explicit SafetySupervisor(SafetySupervisorConfig config = {});

    void configure(const SafetySupervisorConfig &config);
    const SafetySupervisorConfig &config() const { return config_; }

    void triggerEstop(const std::string &reason);
    void resetLatch();
    bool isLatchedEstop() const { return latched_estop_; }
    SafetyViolationCode lastViolationCode() const { return last_code_; }
    const std::string &lastViolationReason() const { return last_reason_; }

    // Supervises state + command and sanitizes/overrides *cmd in-place if unsafe.
    SafetyVerdict supervise(
        double now_s,
        const hal::RobotHardwareState &state,
        double last_imu_s,
        double last_motor_s,
        double last_policy_s,
        hal::RobotHardwareCommand *cmd);

private:
    void latchViolation(SafetyViolationCode code, const std::string &reason);
    void rewriteSafeFallback(const hal::RobotHardwareState &state, hal::RobotHardwareCommand *cmd) const;

    SafetySupervisorConfig config_;
    bool latched_estop_ = false;
    SafetyViolationCode last_code_ = SafetyViolationCode::kNone;
    std::string last_reason_;
    std::vector<float> prev_safe_target_q_;
};

} // namespace rl_master::runtime

#endif // RL_MASTER_RUNTIME_SAFETY_SUPERVISOR_H
