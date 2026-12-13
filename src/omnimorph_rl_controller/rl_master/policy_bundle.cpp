#include "rl_master/policy_bundle.h"

#include <stdexcept>
#include <yaml-cpp/yaml.h>

namespace rl_master
{
namespace
{
std::filesystem::path resolveBundleRelative(
    const std::filesystem::path &base_dir,
    const std::string &raw)
{
    if (raw.empty())
    {
        return {};
    }
    const std::filesystem::path p(raw);
    return p.is_absolute() ? p : (base_dir / p).lexically_normal();
}

std::vector<float> readFloatSeq(const YAML::Node &node, const char *key)
{
    std::vector<float> out;
    if (!node || !node[key])
    {
        return out;
    }
    const YAML::Node seq = node[key];
    if (!seq.IsSequence())
    {
        throw std::runtime_error(std::string("policy_bundle field must be a sequence: ") + key);
    }
    out.reserve(seq.size());
    for (const auto &v : seq)
    {
        out.push_back(v.as<float>());
    }
    return out;
}

std::vector<std::string> readStringSeq(const YAML::Node &node, const char *key)
{
    std::vector<std::string> out;
    if (!node || !node[key])
    {
        return out;
    }
    const YAML::Node seq = node[key];
    if (!seq.IsSequence())
    {
        throw std::runtime_error(std::string("policy_bundle field must be a sequence: ") + key);
    }
    out.reserve(seq.size());
    for (const auto &v : seq)
    {
        out.push_back(v.as<std::string>());
    }
    return out;
}
} // namespace

PolicyBundle PolicyBundle::loadFromPath(const std::filesystem::path &bundle_or_yaml_path)
{
    std::filesystem::path yaml_path = bundle_or_yaml_path;
    if (std::filesystem::is_directory(yaml_path))
    {
        yaml_path /= "policy_bundle.yaml";
    }
    if (!std::filesystem::exists(yaml_path))
    {
        throw std::runtime_error("PolicyBundle manifest not found: " + yaml_path.string());
    }

    const YAML::Node root = YAML::LoadFile(yaml_path.string());
    if (!root || !root.IsMap())
    {
        throw std::runtime_error("PolicyBundle YAML must be a map: " + yaml_path.string());
    }

    PolicyBundle b;
    b.bundle_dir = std::filesystem::absolute(yaml_path).parent_path();
    b.schema_version = yamlReadOr<int>(root, "schema_version", 1);
    if (b.schema_version != 1)
    {
        throw std::runtime_error("Unsupported policy_bundle schema_version: " + std::to_string(b.schema_version));
    }
    b.name = yamlReadOr<std::string>(root, "name", b.bundle_dir.filename().string());
    b.policy_family = yamlReadOr<std::string>(root, "policy_family", "locomotion");

    const YAML::Node robot = root["robot"];
    if (!robot || !robot.IsMap())
    {
        throw std::runtime_error("PolicyBundle requires a 'robot' section");
    }
    b.robot_id = yamlReadOr<std::string>(robot, "id", "");
    b.morphology = yamlReadOr<std::string>(robot, "morphology", "humanoid");
    b.joint_names = readStringSeq(robot, "joint_names");
    if (b.joint_names.empty())
    {
        throw std::runtime_error("PolicyBundle robot.joint_names must not be empty");
    }
    b.default_joint_pos = readFloatSeq(robot, "default_joint_pos");
    b.kp = readFloatSeq(robot, "kp");
    b.kd = readFloatSeq(robot, "kd");
    b.torque_limits = readFloatSeq(robot, "torque_limits");

    auto checkJointLen = [&](const std::vector<float> &v, const char *label) {
        if (!v.empty() && v.size() != b.joint_names.size())
        {
            throw std::runtime_error(
                std::string("PolicyBundle robot.") + label + " length (" + std::to_string(v.size()) +
                ") does not match joint_names (" + std::to_string(b.joint_names.size()) + ")");
        }
    };
    checkJointLen(b.default_joint_pos, "default_joint_pos");
    checkJointLen(b.kp, "kp");
    checkJointLen(b.kd, "kd");
    checkJointLen(b.torque_limits, "torque_limits");

    const YAML::Node model = root["model"];
    if (!model || !model.IsMap())
    {
        throw std::runtime_error("PolicyBundle requires a 'model' section");
    }
    b.policy_onnx_path = resolveBundleRelative(b.bundle_dir, yamlReadOr<std::string>(model, "policy_onnx", ""));
    b.encoder_onnx_path = resolveBundleRelative(b.bundle_dir, yamlReadOr<std::string>(model, "encoder_onnx", ""));
    b.reference_motion_path = resolveBundleRelative(b.bundle_dir, yamlReadOr<std::string>(model, "reference_motion", ""));
    b.policy_sha256 = yamlReadOr<std::string>(model, "sha256", "");
    b.obs_input_name = yamlReadOr<std::string>(model, "obs_input_name", "obs");
    b.action_output_name = yamlReadOr<std::string>(model, "action_output_name", "actions");

    const YAML::Node runtime = root["runtime"];
    if (runtime && runtime.IsMap())
    {
        b.control_hz = yamlReadOr<double>(runtime, "control_hz", b.control_hz);
        b.solver_hz = yamlReadOr<double>(runtime, "solver_hz", b.solver_hz);
        b.obs_history_length = yamlReadOr<int>(runtime, "obs_history_length", b.obs_history_length);
        b.obs_stack_layout = yamlReadOr<std::string>(runtime, "obs_stack_layout", b.obs_stack_layout);
        b.action_scale = yamlReadOr<float>(runtime, "action_scale", b.action_scale);
        b.clip_observations = yamlReadOr<float>(runtime, "clip_observations", b.clip_observations);
        b.clip_actions = yamlReadOr<float>(runtime, "clip_actions", b.clip_actions);
    }

    const YAML::Node obs = root["observation_terms"];
    if (obs && obs.IsSequence())
    {
        for (const auto &tn : obs)
        {
            ObservationTermConfig term;
            term.name = yamlReadOr<std::string>(tn, "name", "");
            term.enabled = yamlReadOr<bool>(tn, "enabled", true);
            term.count = yamlReadOr<int>(tn, "count", 0);
            term.source = yamlReadOr<std::string>(tn, "source", "");
            term.components = readStringSeq(tn, "components");
            term.values = readFloatSeq(tn, "values");
            b.observation_terms.push_back(std::move(term));
        }
    }

    const YAML::Node safety_node = root["safety"];
    if (safety_node && safety_node.IsMap())
    {
        b.safety.estop_mode = yamlReadOr<std::string>(safety_node, "estop_mode", b.safety.estop_mode);
        b.safety.estop_damping_kd = yamlReadOr<float>(safety_node, "estop_damping_kd", b.safety.estop_damping_kd);
        b.safety.estop_on_nan_command = yamlReadOr<bool>(safety_node, "estop_on_nan_command", b.safety.estop_on_nan_command);
        b.safety.enable_tilt_cutoff = yamlReadOr<bool>(safety_node, "enable_tilt_cutoff", b.safety.enable_tilt_cutoff);
        b.safety.max_tilt_rad = yamlReadOr<float>(safety_node, "max_tilt_rad", b.safety.max_tilt_rad);
        b.safety.enable_imu_watchdog = yamlReadOr<bool>(safety_node, "enable_imu_watchdog", b.safety.enable_imu_watchdog);
        b.safety.imu_timeout_s = yamlReadOr<double>(safety_node, "imu_timeout_s", b.safety.imu_timeout_s);
        b.safety.enable_motor_watchdog = yamlReadOr<bool>(safety_node, "enable_motor_watchdog", b.safety.enable_motor_watchdog);
        b.safety.motor_feedback_timeout_s = yamlReadOr<double>(safety_node, "motor_feedback_timeout_s", b.safety.motor_feedback_timeout_s);
    }

    return b;
}

ObservationManifest PolicyBundle::toObservationManifest() const
{
    return ObservationManifest(observation_terms);
}

void PolicyBundle::applyToSim2realCfg(Sim2realCfg *cfg) const
{
    if (!cfg)
    {
        throw std::invalid_argument("PolicyBundle::applyToSim2realCfg requires non-null cfg");
    }
    cfg->policy_name = name;
    cfg->policy_family = policy_family;
    cfg->robot_id = robot_id;
    cfg->robot_morphology = morphology;
    cfg->policy_path = policy_onnx_path.string();
    cfg->obs_input_name = obs_input_name;
    cfg->action_output_name = action_output_name;
    cfg->RL_control_f = static_cast<int>(control_hz);
    cfg->solver_control_hz = static_cast<int>(solver_hz);
    cfg->obs_stack_N = obs_history_length;
    cfg->observation_stack_layout = obs_stack_layout;
    cfg->action_scale = action_scale;
    cfg->clip_observations = clip_observations;
    cfg->clip_actions = clip_actions;
    cfg->action_dim = static_cast<int>(joint_names.size());
    cfg->motor_N = static_cast<int>(joint_names.size());
    cfg->action_joint_order = joint_names;
    cfg->obs_joint_order = joint_names;
    cfg->kps = kp;
    cfg->kds = kd;
    cfg->tau_limit = torque_limits;
    cfg->safety = safety;

    cfg->robotCfg.default_joint_angles.clear();
    cfg->robotCfg.zero_joint_angles.clear();
    for (size_t i = 0; i < joint_names.size(); ++i)
    {
        const float def_q = i < default_joint_pos.size() ? default_joint_pos[i] : 0.0f;
        cfg->robotCfg.default_joint_angles.emplace_back(joint_names[i], def_q);
        cfg->robotCfg.zero_joint_angles.emplace_back(joint_names[i], def_q);
        if (i < kp.size()) cfg->named_kps[joint_names[i]] = kp[i];
        if (i < kd.size()) cfg->named_kds[joint_names[i]] = kd[i];
        if (i < torque_limits.size())
        {
            cfg->named_tau_limit[joint_names[i]] = torque_limits[i];
            cfg->robotCfg.motor_torque_limit[joint_names[i]] = torque_limits[i];
        }
    }
}

} // namespace rl_master
