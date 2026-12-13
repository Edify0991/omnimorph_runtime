#ifndef RL_CFG_H
#define RL_CFG_H

#include <cctype>
#include <cstdint>
#include <cstdlib>
#include <ctime>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <algorithm>
#include <map>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unordered_set>
#include <utility>
#include <vector>

#include <yaml-cpp/yaml.h>
#include "rl_master/runtime/realtime_utils.h"

template <typename T>
inline T yamlReadOr(const YAML::Node &node, const char *key, const T &default_value)
{
    if (!node || !node[key])
    {
        return default_value;
    }
    return node[key].as<T>();
}

std::map<std::string, std::string> yamlReadStringMapOr(
    const YAML::Node &node,
    const char *key);
std::map<std::string, float> yamlReadFloatMapOr(
    const YAML::Node &node,
    const char *key);
std::string getCurrentTime();
rl_master::runtime::RealtimeConfig parseRealtimeConfigNode(
    const YAML::Node &node,
    const rl_master::runtime::RealtimeConfig &defaults = {});

struct DeployModeProfileSpec
{
    int mode_id = 0;
    std::string config_section;
    std::string tag;
};

struct JointGroupsConfig
{
    std::vector<std::string> leg;
    std::vector<std::string> arm;
    std::vector<std::string> waist;
    // Morphology-agnostic arbitrary joint groups (e.g. fl_leg/fr_leg/rl_leg/rr_leg, wheels, hands, head).
    std::map<std::string, std::vector<std::string>> named_groups;
};

struct RootConfigDocument
{
    std::filesystem::path root_path;
    std::filesystem::path root_dir;
    YAML::Node root;
};

struct ProfileConfigDocument
{
    RootConfigDocument root_doc;
    std::filesystem::path profile_path;
    YAML::Node profile_root;
    YAML::Node section;
};



std::filesystem::path resolveDefaultRlMasterRootDir();
std::string resolveDefaultRlCfgPath();
std::string resolveDefaultObsManifestPath();

#ifndef RL_CFG_PATH
#define RL_CFG_PATH (resolveDefaultRlCfgPath())
#endif
#ifndef OBS_MANIFEST_PATH
#define OBS_MANIFEST_PATH (resolveDefaultObsManifestPath())
#endif

RootConfigDocument loadRootConfigDocument(const std::string &yaml_file);
bool containsPathVariablePlaceholder(const std::string &raw);
std::vector<std::string> collectPathVariablePlaceholders(const std::string &raw);
std::string expandPathVariables(
    const std::string &raw,
    const std::map<std::string, std::string> &variables,
    bool strict = true);
std::filesystem::path resolveConfiguredOmnimorphRootDir(
    const YAML::Node &root,
    const std::filesystem::path &cfg_parent_dir);
std::filesystem::path resolveConfiguredHumanoidRlRootDir(
    const YAML::Node &root,
    const std::filesystem::path &cfg_parent_dir);
std::map<std::string, std::string> loadPathVariablesFromRootDocument(
    const RootConfigDocument &root_doc);
std::map<std::string, std::string> loadConfigFileMapFromRoot(const YAML::Node &root);
std::filesystem::path resolveConfigSectionPath(
    const RootConfigDocument &root_doc,
    const std::string &config_section);
ProfileConfigDocument loadProfileConfigDocument(
    const std::string &yaml_file,
    const std::string &config_section);
bool loadProcessRealtimeConfigFromYAML(
    const std::string &yaml_file,
    const std::string &process_name,
    rl_master::runtime::RealtimeConfig *out,
    const std::string &group_name = "runtime_process");
std::vector<DeployModeProfileSpec> loadDeployModeProfilesFromYAML(
    const std::string &yaml_file);
std::vector<std::string> loadRobotGlobalJointOrderFromYAML(
    const std::string &yaml_file);
std::vector<std::string> loadRobotGlobalMotorOrderFromYAML(
    const std::string &yaml_file);
std::vector<std::string> loadJointGroupNamesFromRoot(
    const YAML::Node &joint_groups,
    const char *group_name,
    bool required);
JointGroupsConfig loadJointGroupsFromYAML(
    const std::string &yaml_file);
std::string loadRobotKinematicsAdapterFromYAML(
    const std::string &yaml_file);
std::string resolveDeployConfigSectionForModeFromYAML(
    const std::string &yaml_file,
    int mode_id);
int readDeployModeIdFromEnv(
    const char *env_key,
    int fallback_mode_id);


struct ExternalObservationSpec
{
    std::string name;
    int dim = 0;
    bool required = false;
    std::string topic;
    std::string message_type = "float32_multi_array";
};

struct OnnxInputSpec
{
    std::string name;
    std::string source = "stacked_observation"; // stacked_observation / observation / last_action / time_step / feature / feature_concat / constant / random_normal
    std::string feature_name;
    std::vector<std::string> feature_names;
    std::vector<int64_t> shape;
    std::vector<float> constant;
};

// Instinct Lab parkour exports the visual policy as two ONNX graphs.  The
// depth encoder consumes a depth-history tensor and its latent is concatenated
// with the term-major proprioception history before invoking the actor.
// Keeping this contract in the profile makes the same runner usable in
// MuJoCo sim2sim and on the robot (where depth_history is supplied by the
// camera pipeline through ExternalObservationProvider).
struct InstinctParkourAdapterCfg
{
    std::string depth_encoder_file;
    std::string depth_encoder_path;
    std::string depth_input_name = "input";
    std::string depth_output_name = "output";
    std::string depth_feature_name = "depth_history";
    std::string proprioception_feature_name = "instinct_proprioception";
    std::string depth_latent_feature_name = "instinct_depth_latent";
    std::vector<int64_t> depth_input_shape;
};

struct ComputedFeaturePartCfg
{
    std::string source;
    std::string feature_name;
    std::string policy_node = "main";
    std::string output_name = "action";
    int dim = 0;
    int body_quat_index = 0;
    std::vector<int> indices;
    std::string source_order;
    std::string target_order;
};

struct ComputedFeatureCfg
{
    std::string name;
    std::string op = "concat";
    std::vector<ComputedFeaturePartCfg> parts;
};

struct SourceContractImuInput
{
    std::string source_type = "sensor_msgs_imu"; // sensor_msgs_imu / unitree_hg_lowstate / unitree_hg_imu_state / unitree_sdk2_lowstate / unitree_sdk2_imu_state
    std::string topic = "/imu/yesense";
    bool follow_unitree_transport = false;
    std::string payload = "euler_compat"; // euler_compat / quaternion
    std::vector<std::string> euler_order{"roll", "pitch", "yaw"};
    std::string euler_unit = "rad";       // rad / deg
    std::string quat_order = "xyzw";      // xyzw / wxyz
    std::vector<std::string> ang_vel_order{"x", "y", "z"};
    std::vector<float> frame_alignment_rpy{0.0f, 0.0f, 0.0f};
};

struct SourceContractSimBase
{
    std::string quat_source_order = "wxyz"; // MuJoCo free-joint qpos order
    std::string velocity_source = "freejoint_qvel"; // freejoint_qvel / body_object_velocity_local / body_object_velocity_root_local / body_cvel
};

struct GaitConfig
{
    float gait_air_ratio_l = 0.0f;
    float gait_air_ratio_r = 0.0f;
    float gait_phase_offset_l = 0.0f;
    float gait_phase_offset_r = 0.0f;
    float foot_height = 0.0f;
    double gait_cycle = 1.0;
};

struct SourceContractBaseVelocityEstimator
{
    bool enabled = false;
    bool use_imu_prediction = true;
    std::string imu_accel_frame = "body"; // body / world
    bool imu_accel_includes_gravity = true;
    float gravity_mps2 = 9.80665f;
    bool use_input_velocity_measurement = true;
    float input_velocity_measurement_noise = 0.02f;
    bool use_odom_velocity_measurement = false;
    std::string odom_topic = "/glim/odom";
    std::string odom_velocity_frame = "world"; // world / body
    float odom_velocity_measurement_noise = 0.02f;
    bool zero_velocity_update = true;
    float zero_velocity_measurement_noise = 0.01f;
    float stationary_joint_velocity_threshold = 0.03f;
    float stationary_ang_vel_threshold = 0.12f;
    float stationary_accel_norm_tolerance = 0.5f;
    float initial_variance = 0.25f;
    float process_noise = 0.05f;
    float accel_noise = 0.2f;
    float min_dt = 1.0e-4f;
    float max_dt = 0.05f;
    bool reset_on_mode_switch = true;
};

struct SourceContractReferenceFile
{
    std::string reference_motion_key = "reference_motion";
    std::string reference_joint_pos_key = "joint_pos";
    std::string reference_joint_vel_key = "joint_vel";
    std::string reference_body_pos_w_key = "body_pos_w";
    std::string reference_body_quat_w_key = "body_quat_w";
    std::string body_quat_order = "wxyz";
    std::string body_quat_representation = "quat";
    std::string body_quat_frame = "world";
};

struct SourceContractPolicyExtraOutputs
{
    std::string reference_motion_key = "reference_motion";
    std::string reference_joint_pos_key = "joint_pos";
    std::string reference_joint_vel_key = "joint_vel";
    std::string reference_joint_order_metadata_key = "command_joint_names";
    bool preserve_reference_joint_order = false;
    std::string reference_body_pos_w_key = "body_pos_w";
    std::string reference_body_quat_w_key = "body_quat_w";
    std::string reference_body_lin_vel_w_key = "body_lin_vel_w";
    std::string reference_body_ang_vel_w_key = "body_ang_vel_w";
    std::string body_quat_order = "wxyz";
    std::string body_quat_representation = "quat";
    std::string body_quat_frame = "world";
};

struct SourceContractUnitreeSdk2
{
    int domain_id = 0;
    std::string network_interface;
    std::string lowcmd_topic = "rt/lowcmd";
    std::string lowstate_topic = "rt/lowstate";
    std::string imu_topic = "rt/secondary_imu";
    int queue_len = 1;
    int writer_period_us = 2000;
    int mode_pr = 0;
    float lowstate_timeout_sec = 0.1f;
    float default_lower_kp = 100.0f;
    float default_lower_kd = 1.0f;
    float default_upper_kp = 50.0f;
    float default_upper_kd = 1.0f;
};

struct SourceContractUnitreeRos2
{
    std::string lowcmd_topic = "/lowcmd";
    std::string lowstate_topic = "lowstate";
    std::string imu_topic = "secondary_imu";
    int mode_pr = 0;
    float lowstate_timeout_sec = 0.1f;
    float default_lower_kp = 100.0f;
    float default_lower_kd = 1.0f;
    float default_upper_kp = 50.0f;
    float default_upper_kd = 1.0f;
    int debug_motor_cmd_cycles = 0;
    int debug_motor_cmd_joint_count = 6;
};

struct ObservationCanonicalContract
{
    std::string joint_order = "robot_global_joint_order";
    std::string quat_order = "xyzw";
    std::string quat_representation = "quat";
    std::string body_quat_frame = "world";
    std::string body_orientation_representation = "rot6";
};

struct SourceContract
{
    SourceContractImuInput imu_input;
    SourceContractSimBase sim_base;
    SourceContractBaseVelocityEstimator base_velocity_estimator;
    SourceContractReferenceFile reference_file;
    SourceContractPolicyExtraOutputs policy_extra_outputs;
    SourceContractUnitreeSdk2 unitree_sdk2;
    SourceContractUnitreeRos2 unitree_ros2;
};

struct PolicySubModelCfg
{
    std::string name;
    bool enabled = true;
    float weight = 1.0f;
    int action_dim = -1;

    std::string policy_file;
    std::string policy_path;

    std::string obs_input_name = "obs";
    std::string action_output_name = "actions";
    std::string time_step_input_name = "time_step";
    int64_t time_step_start = 0;
    bool enable_time_step_input = false;
    bool strict_model_io = false;
    std::vector<std::string> extra_output_names;
    std::vector<OnnxInputSpec> onnx_inputs;
    std::vector<int> action_output_indices;
    std::vector<int> primary_action_indices;
    std::string action_output_source_order;
    std::string action_output_target_order;
    std::string primary_action_source_order;
    std::string primary_action_target_order;
    bool enable_metadata_check = false;
    bool metadata_check_strict = true;
    std::vector<std::string> required_metadata_keys;
    std::map<std::string, std::string> expected_metadata;
};

struct RuntimeLogWriterConfig
{
    int queue_capacity = 256;
    int flush_period_ms = 250;
    std::string compression = "none";
    int chunk_size_kb = 1024;
};

struct RuntimeLogTickConfig
{
    bool enabled = true;
    int decimation = 1;
    bool include_observation = true;
    bool include_policy_action = true;
    bool include_motor_io = true;
    bool include_joint_targets = true;
    bool include_external_observations = false;
};

struct RuntimeLogEventsConfig
{
    bool enabled = true;
};

struct RuntimeLogReferenceMotionConfig
{
    bool enabled = false;
};

struct RuntimeLogSourceSamplesConfig
{
    bool enabled = true;
    bool include_base_imu = true;
    // Sim2sim-only base pose/velocity sample. Kept separate from base_imu so
    // existing consumers of runtime/source/base_imu remain schema-compatible.
    bool include_base_state = true;
    // Sim2sim-only MuJoCo site force sensors, configured by the bridge.
    bool include_foot_force_sensors = true;
    bool include_external_observations = false;
};

struct RuntimeLogExportConfig
{
    std::string default_format = "none";
};

struct RuntimeLoggingConfig
{
    bool enabled = false;
    std::string backend = "mcap";
    std::string output_dir;
    std::string session_name_policy = "timestamp_policy";
    std::string custom_session_name;
    RuntimeLogWriterConfig writer;
    RuntimeLogTickConfig tick;
    RuntimeLogEventsConfig events;
    RuntimeLogReferenceMotionConfig reference_motion;
    RuntimeLogSourceSamplesConfig source_samples;
    RuntimeLogExportConfig export_config;
    std::string session_base_path;
    std::string output_file_path;
};


struct SafetyConfig
{
    // Safe fallback behavior on E-Stop or unhandled solver exception:
    // "passive_damping" (recommended: kp=0, kd=estop_damping_kd, tau=0),
    // "hold_pose" (legacy CSP current-pose hold), or "disable" (zero kp/kd/tau).
    std::string estop_mode = "passive_damping";
    float estop_damping_kd = 3.0f;
    std::map<std::string, float> named_estop_damping_kds;
    bool estop_on_nan_command = true;
    bool enable_tilt_cutoff = false;
    float max_tilt_rad = 1.25f;
    bool enable_imu_watchdog = false;
    double imu_timeout_s = 0.25;
    bool enable_motor_watchdog = false;
    double motor_feedback_timeout_s = 0.10;
};

class Sim2realCfg
{
public:
    class SimPaceMotorCfg
    {
    public:
        bool enabled = false;
        int max_delay = 0;
        double delay_step_dt_s = 0.005;
        std::map<std::string, float> armature;
        std::map<std::string, float> frictionloss;
        std::map<std::string, float> encoder_bias;
        std::map<std::string, int> delay;
    };

    class SimDcMotorCfg
    {
    public:
        bool enabled = false;
        float saturation_effort = 0.0f;
        float effort_limit = 0.0f;
        std::map<std::string, float> velocity_limit;
    };

    class TargetQVelocityEnvelopeCfg
    {
    public:
        bool enabled = false;
        float zero_velocity_epsilon = 1.0e-2f;
        std::map<std::string, float> x1;
        std::map<std::string, float> x2;
        std::map<std::string, float> y1;
        std::map<std::string, float> y2;
    };

    class CommandLimitsCfg
    {
    public:
        bool enabled = false;
        float vx_min = 0.0f;
        float vx_max = 0.0f;
        float vy_min = 0.0f;
        float vy_max = 0.0f;
        float dyaw_min = 0.0f;
        float dyaw_max = 0.0f;
    };

    class AutoSwitchOnReferenceEndCfg
    {
    public:
        bool enabled = false;
        int target_mode_id = -1;
        int total_steps = -1;
        std::vector<std::string> metadata_keys = {
            "motion_num_frames",
            "reference_frame_count",
            "reference_frames",
            "motion_frame_count",
            "frame_count",
            "num_frames",
            "sequence_length",
            "total_steps",
        };
    };

    std::string omnimorph_root_dir;
    std::string humanoid_rl_root_dir;
    std::string robot_id;
    std::string robot_morphology;
    std::string robot_vendor;
    std::string robot_kinematics_adapter = "jc01";
    std::string unitree_transport;
    std::string motor_io_backend = "shm";
    std::string external_hardware_bridge;
    std::string policy_name;
    std::string policy_family = "amp"; // amp / beyondmimic / custom
    std::string policy_adapter = "onnx";
    std::string inference_strategy = "sync_step"; // sync_step / chunked_receding
    std::string action_output_layout = "step_flat"; // step_flat / chunk_flat
    int action_chunk_steps = 1;
    int action_chunk_execute_steps = 1;
    int action_chunk_replan_interval = 1;
    int obs_stack_N = 1;
    std::string observation_stack_layout = "frame_major";
    double cycle_time = 1.0;

    std::vector<float> kps;
    std::vector<float> kds;
    std::vector<float> zeroing_kps;
    std::vector<float> zeroing_kds;
    std::vector<float> tau_limit;
    std::map<std::string, float> named_kps;
    std::map<std::string, float> named_kds;
    std::map<std::string, float> named_zeroing_kps;
    std::map<std::string, float> named_zeroing_kds;
    std::map<std::string, float> named_tau_limit;
    std::vector<float> action_scales;
    std::map<std::string, float> named_action_scales;

    float clip_observations = 100.0f;
    float clip_actions = 100.0f;
    float action_scale = 1.0f;
    std::string action_target_anchor = "default_angle"; // default_angle / reference_joint_pos
    std::string action_clip_stage = "raw_action"; // raw_action / target_delta / target_q
    float target_delta_clip = 0.0f;
    float target_q_clip = 0.0f;
    bool clamp_target_q_to_joint_limits = false;
    float target_q_joint_limit_margin = 0.0f;

    std::string policy_path;
    int device_id = 0;

    int obs_dim = 0;
    int action_dim = 0;
    int motor_N = 0;
    int RL_control_f = 100;
    int solver_control_hz = 500;
    std::vector<std::string> action_joint_order;
    std::map<std::string, std::string> installed_joint_run_modes;
    std::vector<std::string> obs_joint_order;
    std::string observation_manifest_file;
    std::string observation_manifest_path;

    int onnx_intra_threads = 1;
    int onnx_inter_threads = 1;
    std::vector<std::string> onnx_execution_providers{"cpu"};
    bool onnx_fail_on_provider_error = false;
    bool onnx_log_inference_timing = true;
    int onnx_cuda_arena_extend_strategy = 1;
    bool onnx_cuda_do_copy_in_default_stream = true;
    bool onnx_tensorrt_fp16_enable = true;
    bool onnx_tensorrt_int8_enable = false;
    bool onnx_tensorrt_engine_cache_enable = true;
    std::string onnx_tensorrt_engine_cache_path = ".ort_trt_cache";
    int64_t onnx_tensorrt_max_workspace_size = 2147483648LL;
    std::string obs_input_name = "obs";
    std::string action_output_name = "actions";
    std::string time_step_input_name = "time_step";
    int64_t time_step_start = 0;
    bool enable_time_step_input = false;
    bool strict_model_io = false;
    bool reset_policy_on_mode_switch = true;
    bool advance_time_step_on_reference_prefetch = false;
    std::vector<std::string> extra_output_names;
    std::vector<OnnxInputSpec> onnx_inputs;
    InstinctParkourAdapterCfg instinct_parkour;
    std::vector<int> action_output_indices;
    std::string action_output_source_order;
    std::string action_output_target_order;
    std::vector<ComputedFeatureCfg> computed_features;
    bool enable_metadata_check = false;
    bool metadata_check_strict = true;
    std::vector<std::string> required_metadata_keys;
    std::map<std::string, std::string> expected_metadata;
    std::vector<PolicySubModelCfg> sub_models;

    bool enable_reference_motion = false;
    int reference_motion_dim = 0;
    std::string reference_motion_file;
    std::string reference_motion_path;
    std::string reference_motion_sampling = "phase"; // phase / step
    std::string reference_motion_source = "auto";    // auto / file / policy_outputs
    int reference_motion_step_offset = 0;
    std::string reference_anchor_body = "base";
    std::string motion_reference_alignment = "current_robot_anchor"; // current_robot_anchor / startup_anchor_pos_yaw
    std::string reference_anchor_current_source = "base_quat";        // base_quat / fk_onnx
    std::string reference_anchor_fk_file;
    std::string reference_anchor_fk_path;
    std::vector<int> reference_anchor_fk_joint_indices;
    std::vector<float> reference_anchor_fk_base_pos{0.0f, 0.0f, 0.0f};
    std::string reference_anchor_fk_joint_angles_input_name = "joint_angles";
    std::string reference_anchor_fk_base_pos_input_name = "base_pos";
    std::string reference_anchor_fk_base_quat_input_name = "base_quat";
    std::string reference_anchor_fk_output_quat_name = "rot";
    std::string reference_anchor_fk_output_quat_order = "wxyz";
    std::vector<std::string> reference_body_names;
    std::vector<std::string> reference_joint_order;
    std::string pinocchio_urdf_file;
    std::string pinocchio_urdf_path;
    std::vector<ExternalObservationSpec> external_observations;
    SourceContract source_contract;
    ObservationCanonicalContract observation_canonical_contract;
    SimPaceMotorCfg sim_pace_motor;
    SimDcMotorCfg sim_dc_motor;
    TargetQVelocityEnvelopeCfg target_q_velocity_envelope;
    CommandLimitsCfg command_limits;
    AutoSwitchOnReferenceEndCfg auto_switch_on_reference_end;
    GaitConfig gait;

    std::string startup_completion_action = "hold";
    bool external_command_only = false;
    int policy_startup_warmup_steps = 0;
    bool prefill_observation_history_on_running_start = false;
    bool seed_running_start_observation_from_reference = false;
    std::string zeroing_run_mode = "csp";
    double zeroing_duration_s = 2.0;
    double zeroing_position_tolerance = 0.05;
    double zeroing_velocity_tolerance = 0.2;

    bool enable_cmd_watchdog = true;
    double cmd_timeout_s = 0.12;
    int loop_overrun_warn_us = 2000;
    bool enable_state_telemetry = true;
    double state_telemetry_hz = 50.0;

    RuntimeLoggingConfig logging;
    std::string data_path;
    std::string control_mode;
    float action_filter = 0.0f;
    rl_master::runtime::RealtimeConfig realtime;

    class RobotCfg
    {
    public:
        std::vector<std::pair<std::string, float>> default_joint_angles;
        std::vector<std::pair<std::string, float>> zero_joint_angles;
        std::map<std::string, std::vector<float>> joint_limit_range;
        std::map<std::string, float> motor_torque_limit;
    };

    class Scales
    {
    public:
        float lin_vel = 1.0f;
        float ang_vel = 1.0f;
        float command_lin_vel = 1.0f;
        float command_ang_vel = 1.0f;
        float dof_pos = 1.0f;
        float dof_vel = 1.0f;
        float quat = 1.0f;
        float height_measurements = 1.0f;
    };

    SafetyConfig safety;
    RobotCfg robotCfg;
    Scales scales;

    bool loadFromYAML(const std::string &yaml_file, const std::string &config_type = "engineai_walk");
    void printConfig() const;
};

#endif // RL_CFG_H
