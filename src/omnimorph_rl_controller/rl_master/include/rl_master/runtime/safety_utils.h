#ifndef RL_MASTER_RUNTIME_SAFETY_UTILS_H
#define RL_MASTER_RUNTIME_SAFETY_UTILS_H

#include <algorithm>
#include <array>
#include <cmath>
#include <ctime>
#include <vector>

#include "rl_master/robot_types.h"

namespace rl_master::runtime
{

inline bool allFinite(const std::vector<float> &values)
{
    return std::all_of(values.begin(), values.end(), [](float v) { return std::isfinite(v); });
}

inline bool hasNonFiniteCommand(const rl_master::RobotCommandData &cmd)
{
    return !std::isfinite(cmd.open_rl) ||
           !allFinite(cmd.joint_target_q) ||
           !allFinite(cmd.joint_target_dq) ||
           !allFinite(cmd.joint_target_tau);
}

// Gimbal-lock-free body tilt angle (radians) between robot base +Z and world +Z.
// Quaternion layout: [x, y, z, w]. Returns 0.0f if quaternion is degenerate.
inline float computeTiltAngleRadFromQuatXyzw(const std::array<float, 4> &q_xyzw)
{
    const double x = static_cast<double>(q_xyzw[0]);
    const double y = static_cast<double>(q_xyzw[1]);
    const double z = static_cast<double>(q_xyzw[2]);
    const double w = static_cast<double>(q_xyzw[3]);
    const double norm_sq = x * x + y * y + z * z + w * w;
    if (!std::isfinite(norm_sq) || norm_sq < 1.0e-12)
    {
        return 0.0f;
    }
    const double inv_norm_sq = 1.0 / norm_sq;
    // R(2,2) = 1 - 2*(x^2 + y^2) / ||q||^2
    const double cos_tilt = std::clamp(1.0 - 2.0 * (x * x + y * y) * inv_norm_sq, -1.0, 1.0);
    return static_cast<float>(std::acos(cos_tilt));
}

inline float computeTiltAngleRadFromQuatXyzw(const std::vector<float> &q_xyzw)
{
    if (q_xyzw.size() < 4)
    {
        return 0.0f;
    }
    return computeTiltAngleRadFromQuatXyzw(std::array<float, 4>{q_xyzw[0], q_xyzw[1], q_xyzw[2], q_xyzw[3]});
}

inline bool isWatchdogExpired(double now_s, double last_sample_s, double timeout_s)
{
    if (timeout_s <= 0.0 || last_sample_s <= 0.0)
    {
        return false;
    }
    const double age = now_s - last_sample_s;
    return !std::isfinite(age) || age > timeout_s;
}

// Advances periodic absolute deadline by `period_ns`.
// If `now` has already passed `next + period_ns` (loop overrun), skips missed
// intervals and resets `next = now + period_ns` to prevent a zero-sleep catch-up burst.
// Returns the number of skipped periods (0 if on schedule).
inline int advancePeriodicDeadlineNs(
    struct timespec *next,
    const struct timespec &now,
    long period_ns)
{
    if (!next || period_ns <= 0)
    {
        return 0;
    }
    auto toNs = [](const struct timespec &ts) -> int64_t {
        return static_cast<int64_t>(ts.tv_sec) * 1'000'000'000LL + static_cast<int64_t>(ts.tv_nsec);
    };
    auto fromNs = [](int64_t total_ns) -> struct timespec {
        struct timespec out{};
        out.tv_sec = static_cast<time_t>(total_ns / 1'000'000'000LL);
        out.tv_nsec = static_cast<long>(total_ns % 1'000'000'000LL);
        if (out.tv_nsec < 0)
        {
            out.tv_nsec += 1'000'000'000L;
            out.tv_sec -= 1;
        }
        return out;
    };

    const int64_t next_ns = toNs(*next) + static_cast<int64_t>(period_ns);
    const int64_t now_ns = toNs(now);
    if (next_ns <= now_ns)
    {
        const int64_t behind_ns = now_ns - next_ns;
        const int skipped = static_cast<int>(behind_ns / period_ns) + 1;
        *next = fromNs(now_ns + static_cast<int64_t>(period_ns));
        return skipped;
    }
    *next = fromNs(next_ns);
    return 0;
}

// Resolves Unitree PD gains without clobbering intentional pure passive damping (kp == 0, kd > 0).
inline float resolveUnitreePdGain(
    float commanded_kp,
    float commanded_kd,
    bool is_kp,
    float default_gain)
{
    const bool intentional_passive_damping =
        std::isfinite(commanded_kp) && std::isfinite(commanded_kd) &&
        commanded_kp == 0.0f && commanded_kd > 0.0f;
    if (is_kp)
    {
        if (intentional_passive_damping)
        {
            return 0.0f;
        }
        return commanded_kp > 0.0f ? commanded_kp : default_gain;
    }
    return commanded_kd > 0.0f ? commanded_kd : default_gain;
}

} // namespace rl_master::runtime

#endif // RL_MASTER_RUNTIME_SAFETY_UTILS_H
