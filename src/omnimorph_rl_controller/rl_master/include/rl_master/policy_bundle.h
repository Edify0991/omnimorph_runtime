#ifndef RL_MASTER_POLICY_BUNDLE_H
#define RL_MASTER_POLICY_BUNDLE_H

#include <filesystem>
#include <string>
#include <vector>

#include "rl_master/observation_builder.h"
#include "rl_master/rl_cfg.h"

namespace rl_master
{

// Self-describing Policy Bundle manifest (Single Source of Truth).
// A bundle directory contains `policy_bundle.yaml` alongside its ONNX weights
// and optional reference motion, allowing zero-manual-config deployment while
// remaining 100% compatible with existing legacy Sim2realCfg/ONNX deployments.
struct PolicyBundle
{
    int schema_version = 1;
    std::string name;
    std::string policy_family = "locomotion";
    std::string robot_id;
    std::string morphology = "humanoid"; // humanoid / quadruped / wheel_legged / custom

    std::filesystem::path bundle_dir;
    std::filesystem::path policy_onnx_path;
    std::filesystem::path encoder_onnx_path;
    std::filesystem::path reference_motion_path;
    std::string policy_sha256;

    double control_hz = 50.0;
    double solver_hz = 500.0;
    int obs_history_length = 1;
    std::string obs_stack_layout = "frame_major"; // frame_major / term_major
    float action_scale = 0.25f;
    float clip_observations = 100.0f;
    float clip_actions = 100.0f;

    std::string obs_input_name = "obs";
    std::string action_output_name = "actions";

    std::vector<std::string> joint_names;
    std::vector<float> default_joint_pos;
    std::vector<float> kp;
    std::vector<float> kd;
    std::vector<float> torque_limits;

    std::vector<ObservationTermConfig> observation_terms;
    SafetyConfig safety;

    static PolicyBundle loadFromPath(const std::filesystem::path &bundle_or_yaml_path);
    ObservationManifest toObservationManifest() const;

    // Applies this bundle's contract onto a Sim2realCfg instance for seamless
    // execution inside the existing OnnxPolicyRunner / RL_controller stack.
    void applyToSim2realCfg(Sim2realCfg *cfg) const;
};

} // namespace rl_master

#endif // RL_MASTER_POLICY_BUNDLE_H
