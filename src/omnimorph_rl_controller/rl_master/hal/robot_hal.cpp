#include "rl_master/hal/robot_hal.h"

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <sstream>
#include <stdexcept>

namespace rl_master::hal
{
namespace
{
uint64_t steadyNowNs()
{
    return static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now().time_since_epoch())
            .count());
}
} // namespace

bool IRobotHal::enterPassiveDamping(
    float default_kd,
    const std::vector<float> *per_actuator_kd)
{
    const size_t n = actuatorCount();
    RobotHardwareCommand cmd;
    cmd.stamp_ns = steadyNowNs();
    cmd.actuators.resize(n);
    const float safe_default_kd = (std::isfinite(default_kd) && default_kd >= 0.0f) ? default_kd : 3.0f;
    for (size_t i = 0; i < n; ++i)
    {
        float kd = safe_default_kd;
        if (per_actuator_kd && i < per_actuator_kd->size() &&
            std::isfinite((*per_actuator_kd)[i]) && (*per_actuator_kd)[i] >= 0.0f)
        {
            kd = (*per_actuator_kd)[i];
        }
        cmd.actuators[i].q = 0.0f;
        cmd.actuators[i].dq = 0.0f;
        cmd.actuators[i].kp = 0.0f;
        cmd.actuators[i].kd = kd;
        cmd.actuators[i].tau_ff = 0.0f;
        cmd.actuators[i].mode = ActuatorMode::kPassiveDamping;
    }
    return writeCommand(cmd);
}

std::string HalRegistry::normalizeId(std::string id)
{
    std::transform(
        id.begin(),
        id.end(),
        id.begin(),
        [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return id;
}

HalRegistry::HalRegistry()
{
    auto mock_factory = [](size_t n) -> std::unique_ptr<IRobotHal> {
        return std::make_unique<LoopbackMockHal>(n == 0 ? 12 : n);
    };
    factories_["mock"] = mock_factory;
    factories_["loopback"] = mock_factory;
}

HalRegistry &HalRegistry::instance()
{
    static HalRegistry reg;
    return reg;
}

void HalRegistry::registerHal(const std::string &hal_id, Factory factory)
{
    const std::string key = normalizeId(hal_id);
    if (key.empty() || !factory)
    {
        throw std::invalid_argument("HalRegistry::registerHal requires non-empty id and valid factory");
    }
    std::lock_guard<std::mutex> lock(mutex_);
    factories_[key] = std::move(factory);
}

bool HalRegistry::hasHal(const std::string &hal_id) const
{
    std::lock_guard<std::mutex> lock(mutex_);
    return factories_.find(normalizeId(hal_id)) != factories_.end();
}

std::unique_ptr<IRobotHal> HalRegistry::create(const std::string &hal_id, size_t actuator_count) const
{
    const std::string key = normalizeId(hal_id);
    Factory factory;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        const auto it = factories_.find(key);
        if (it != factories_.end())
        {
            factory = it->second;
        }
    }
    if (!factory)
    {
        std::ostringstream oss;
        oss << "Unsupported RobotHAL '" << hal_id << "'. Registered HALs:";
        for (const auto &name : registeredIds())
        {
            oss << " " << name;
        }
        throw std::runtime_error(oss.str());
    }
    return factory(actuator_count);
}

std::vector<std::string> HalRegistry::registeredIds() const
{
    std::lock_guard<std::mutex> lock(mutex_);
    std::vector<std::string> ids;
    ids.reserve(factories_.size());
    for (const auto &kv : factories_)
    {
        ids.push_back(kv.first);
    }
    std::sort(ids.begin(), ids.end());
    return ids;
}

LoopbackMockHal::LoopbackMockHal(size_t actuator_count)
    : actuator_count_(actuator_count)
{
    state_.actuators.resize(actuator_count_);
    for (auto &a : state_.actuators)
    {
        a.valid = true;
    }
    state_.imu.valid = true;
    last_command_.actuators.resize(actuator_count_);
}

bool LoopbackMockHal::readState(RobotHardwareState *out_state)
{
    if (!out_state || !connected_)
    {
        return false;
    }
    state_.stamp_ns = steadyNowNs();
    state_.imu.stamp_ns = state_.stamp_ns;
    *out_state = state_;
    return true;
}

bool LoopbackMockHal::writeCommand(const RobotHardwareCommand &command)
{
    if (!connected_ || command.actuators.size() != actuator_count_)
    {
        return false;
    }
    last_command_ = command;
    ++write_count_;
    // Simple loopback update for position/MIT commands in dry-run tests
    for (size_t i = 0; i < actuator_count_; ++i)
    {
        const auto &c = command.actuators[i];
        if (c.mode == ActuatorMode::kPosition || c.mode == ActuatorMode::kMitPd)
        {
            state_.actuators[i].q = c.q;
            state_.actuators[i].dq = c.dq;
            state_.actuators[i].tau = c.tau_ff;
        }
        else if (c.mode == ActuatorMode::kPassiveDamping || c.mode == ActuatorMode::kDisabled)
        {
            state_.actuators[i].dq = 0.0f;
            state_.actuators[i].tau = 0.0f;
        }
    }
    return true;
}

void LoopbackMockHal::setSimulatedState(const RobotHardwareState &state)
{
    state_ = state;
    actuator_count_ = state_.actuators.size();
}

} // namespace rl_master::hal
