#ifndef RL_MASTER_KINEMATICS_ROBOT_KINEMATICS_ADAPTER_H
#define RL_MASTER_KINEMATICS_ROBOT_KINEMATICS_ADAPTER_H

#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>

#include "rl_master/kinematics/joint_data.h"
#include "rl_master/rl_cfg.h"

namespace rl_master::kinematics
{

class RobotKinematicsAdapter
{
public:
    virtual ~RobotKinematicsAdapter() = default;

    virtual std::string adapterId() const = 0;

    virtual void configure(
        const std::vector<std::string> &global_joint_order,
        const std::vector<std::string> &global_motor_order,
        const JointGroupsConfig &joint_groups) = 0;

    virtual std::vector<JointData> motorToJoint(
        const std::vector<JointData> &motor_state,
        const std::vector<JointData> &direct_joint_state) = 0;

    virtual std::vector<JointData> jointToMotor(
        const std::vector<JointData> &joint_state,
        const std::vector<JointData> &joint_cmd,
        const std::vector<JointData> &direct_motor_cmd) = 0;
};

class KinematicsAdapterRegistry
{
public:
    using Factory = std::function<std::unique_ptr<RobotKinematicsAdapter>()>;

    static KinematicsAdapterRegistry &instance();

    void registerAdapter(const std::string &adapter_id, Factory factory);
    bool hasAdapter(const std::string &adapter_id) const;
    std::unique_ptr<RobotKinematicsAdapter> create(const std::string &adapter_id) const;
    std::vector<std::string> registeredIds() const;

private:
    KinematicsAdapterRegistry();
    static std::string normalizeId(std::string id);

    mutable std::mutex mutex_;
    std::unordered_map<std::string, Factory> factories_;
};

struct KinematicsAdapterRegistrar
{
    KinematicsAdapterRegistrar(const std::string &adapter_id, KinematicsAdapterRegistry::Factory factory)
    {
        KinematicsAdapterRegistry::instance().registerAdapter(adapter_id, std::move(factory));
    }
};

std::unique_ptr<RobotKinematicsAdapter> createRobotKinematicsAdapter(
    const std::string &adapter_id);

} // namespace rl_master::kinematics

#define OMNIMORPH_KIN_CONCAT_IMPL(a, b) a##b
#define OMNIMORPH_KIN_CONCAT(a, b) OMNIMORPH_KIN_CONCAT_IMPL(a, b)
#define OMNIMORPH_REGISTER_KINEMATICS_ADAPTER(adapter_id_str, factory_expr) \
    static ::rl_master::kinematics::KinematicsAdapterRegistrar OMNIMORPH_KIN_CONCAT(_omnimorph_kin_reg_, __LINE__)( \
        (adapter_id_str), (factory_expr))

#endif // RL_MASTER_KINEMATICS_ROBOT_KINEMATICS_ADAPTER_H
