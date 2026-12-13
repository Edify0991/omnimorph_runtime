#ifndef RL_MASTER_HAL_ROBOT_HAL_H
#define RL_MASTER_HAL_ROBOT_HAL_H

#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>

namespace rl_master::hal
{

enum class ActuatorMode : uint8_t
{
    kDisabled = 0,
    kPosition = 1,
    kVelocity = 2,
    kTorque = 3,
    kMitPd = 4,
    kPassiveDamping = 5
};

struct ActuatorState
{
    float q = 0.0f;
    float dq = 0.0f;
    float tau = 0.0f;
    float temperature_c = 0.0f;
    uint32_t fault_flags = 0;
    bool valid = false;
};

struct ActuatorCommand
{
    float q = 0.0f;
    float dq = 0.0f;
    float kp = 0.0f;
    float kd = 0.0f;
    float tau_ff = 0.0f;
    ActuatorMode mode = ActuatorMode::kDisabled;
};

struct ImuState
{
    uint64_t stamp_ns = 0;
    std::array<float, 3> linear_acc{0.0f, 0.0f, 0.0f};
    std::array<float, 3> angular_vel{0.0f, 0.0f, 0.0f};
    std::array<float, 4> quat_xyzw{0.0f, 0.0f, 0.0f, 1.0f};
    std::array<float, 3> rpy{0.0f, 0.0f, 0.0f};
    bool valid = false;
};

// Dynamic-DOF, morphology-agnostic hardware state/command contracts.
// Supports arbitrary actuator counts (e.g. 12-DoF quadruped, 16-DoF wheel-legged,
// 29-DoF humanoid, 45+ DoF humanoid with dexterous hands) without fixed slot limits.
struct RobotHardwareState
{
    uint64_t stamp_ns = 0;
    std::vector<ActuatorState> actuators;
    ImuState imu;
};

struct RobotHardwareCommand
{
    uint64_t stamp_ns = 0;
    std::vector<ActuatorCommand> actuators;
};

class IRobotHal
{
public:
    virtual ~IRobotHal() = default;

    virtual std::string halId() const = 0;
    virtual size_t actuatorCount() const = 0;

    virtual void connect() = 0;
    virtual void disconnect() {}

    virtual bool readState(RobotHardwareState *out_state) = 0;
    virtual bool writeCommand(const RobotHardwareCommand &command) = 0;

    // Safe hardware-level passive damping helper (kp=0, tau_ff=0, dq=0, kd>0).
    virtual bool enterPassiveDamping(
        float default_kd = 3.0f,
        const std::vector<float> *per_actuator_kd = nullptr);
};

// Dynamic plugin registry for hardware backends. External packages can register
// custom robot HALs without modifying omnimorph_core.
class HalRegistry
{
public:
    using Factory = std::function<std::unique_ptr<IRobotHal>(size_t actuator_count)>;

    static HalRegistry &instance();

    void registerHal(const std::string &hal_id, Factory factory);
    bool hasHal(const std::string &hal_id) const;
    std::unique_ptr<IRobotHal> create(const std::string &hal_id, size_t actuator_count = 0) const;
    std::vector<std::string> registeredIds() const;

private:
    HalRegistry();
    static std::string normalizeId(std::string id);

    mutable std::mutex mutex_;
    std::unordered_map<std::string, Factory> factories_;
};

struct HalRegistrar
{
    HalRegistrar(const std::string &hal_id, HalRegistry::Factory factory)
    {
        HalRegistry::instance().registerHal(hal_id, std::move(factory));
    }
};

// Built-in loopback mock HAL for headless CI, unit tests, and dry-run bringup.
class LoopbackMockHal final : public IRobotHal
{
public:
    explicit LoopbackMockHal(size_t actuator_count = 12);

    std::string halId() const override { return "mock"; }
    size_t actuatorCount() const override { return actuator_count_; }

    void connect() override { connected_ = true; }
    void disconnect() override { connected_ = false; }
    bool isConnected() const { return connected_; }

    bool readState(RobotHardwareState *out_state) override;
    bool writeCommand(const RobotHardwareCommand &command) override;

    void setSimulatedState(const RobotHardwareState &state);
    const RobotHardwareCommand &lastWrittenCommand() const { return last_command_; }
    uint64_t writeCount() const { return write_count_; }

private:
    size_t actuator_count_ = 0;
    bool connected_ = false;
    uint64_t write_count_ = 0;
    RobotHardwareState state_;
    RobotHardwareCommand last_command_;
};

} // namespace rl_master::hal

#define OMNIMORPH_HAL_CONCAT_IMPL(a, b) a##b
#define OMNIMORPH_HAL_CONCAT(a, b) OMNIMORPH_HAL_CONCAT_IMPL(a, b)
#define OMNIMORPH_REGISTER_HAL(hal_id_str, factory_expr) \
    static ::rl_master::hal::HalRegistrar OMNIMORPH_HAL_CONCAT(_omnimorph_hal_reg_, __LINE__)( \
        (hal_id_str), (factory_expr))

#endif // RL_MASTER_HAL_ROBOT_HAL_H
