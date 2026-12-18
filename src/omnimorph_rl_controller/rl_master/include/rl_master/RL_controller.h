#ifndef RL_CONTROLLER_H
#define RL_CONTROLLER_H

#include <onnxruntime_cxx_api.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <deque>
#include <iostream>
#include <limits>
#include <memory>
#include <numeric>
#include <string>
#include <unordered_map>
#include <vector>

#include "cmd.h"
#include "deploy_state_machine.h"
#include "external_observation_provider.h"
#include "iiwbc_inertial_impedance.h"
#include "filters/base_velocity_kalman_filter.h"
#include "logging/runtime_log_types.h"
#include "math_tool.h"
#include "mode_profile_registry.h"
#include "observation_builder.h"
#include "policy_runtime.h"
#include "reference_motion_provider.h"
#include "rl_cfg.h"
#include "robot_types.h"
#include "robot_state.h"

namespace rl_master
{
class PinocchioMotionFeatures;
}

class RL_controller
{
public:
    RL_controller();
    explicit RL_controller(std::shared_ptr<const rl_master::ModeProfileRegistry> mode_registry);
    ~RL_controller();

    static std::unique_ptr<RL_controller> create(std::shared_ptr<const rl_master::ModeProfileRegistry> mode_registry = nullptr);
    void RL_controller_Init(int startup_mode_id = rl_master::kModeCodeMin);
    rl_master::RobotCommandData step(
        const rl_master::RobotStateData &state,
        const rl_master::TeleopCommand &command,
        int mode_command,
        double phase_t);
    void estop();
    std::vector<float> get_robot_observation(double phase_t);
    std::vector<float> run_policy(std::deque<std::vector<float>> *obs_deque = nullptr, bool advance_time_step = true);
    std::deque<std::vector<float>> update_obs_deque(const std::vector<float> &obs);
    std::vector<float> get_joint_target_torque(const std::vector<float> &target_q);
    std::vector<float> get_joint_target_q(const std::vector<float> &action);

    std::chrono::time_point<std::chrono::high_resolution_clock> start_time;
    std::unique_ptr<RobotState> robot;
    const Sim2realCfg &runtimeCfg() const;
    int activeModeId() const;
    const std::string &activeConfigSection() const;
    const rl_master::logging::ControllerLogSnapshot &latestLogSnapshot() const;
    std::vector<std::string> activeResolvedReferenceBodyNames() const;
    std::string activeResolvedReferenceAnchorBody() const;
    std::vector<float> activeZeroPose() const;
    void setExternalObservationFeature(const std::string &name, const std::vector<float> &values);
    void setExternalObservationFeature(const std::string &name, const std::vector<float> &values, double monotonic_time_sec);
    std::vector<rl_master::logging::RuntimeSourceSampleRecord> drainExternalObservationSamplesForLogging();

private:
    struct PolicyRunnerNode
    {
        std::string name;
        float weight = 1.0f;
        std::vector<int> primary_action_indices;
        std::unique_ptr<PolicyAdapter> runner;
    };

    struct PolicyRuntimeGroup
    {
        std::vector<PolicyRunnerNode> runners;
        std::unique_ptr<PolicyInferenceStrategy> strategy;
    };

    struct PolicyRunOutput
    {
        std::vector<float> action;
        std::unordered_map<std::string, std::vector<float>> extra_outputs;
    };

    struct ModeProfileSpec
    {
        int mode_id = rl_master::kModeCodeMin;
        std::string config_section;
        std::string tag;
    };

    struct ReferenceAnchorStartupYawAlignment
    {
        bool initialized = false;
        std::array<float, 4> reference_yaw_transform_xyzw{0.0f, 0.0f, 0.0f, 1.0f};
    };

    struct Jingchu01MassComWorkflowState
    {
        std::deque<std::vector<float>> estimator_history;
        std::deque<std::vector<float>> estimate_window;
        std::vector<float> frozen_estimate;
        std::vector<float> frozen_std;
        size_t valid_estimator_frames = 0;
        bool b3_estimate_loaded = false;
        bool b2_estimate_written = false;
    };

    struct ModeProfile
    {
        int mode_id = rl_master::kModeCodeMin;
        std::string config_section;
        std::string tag;
        Sim2realCfg cfg;
        std::vector<std::string> joint_names;
        std::vector<float> default_angle;
        std::vector<float> zero_pose;
        std::vector<int> action_robot_indices;
        std::vector<int> obs_index_map;
        std::vector<int> reference_index_map;
        ObservationManifest observation_manifest;
        std::unique_ptr<ObservationBuilder> observation_builder;
        PolicyRuntimeGroup policy_group;
        ReferenceMotionProvider reference_motion;
        int resolved_reference_end_total_steps = -1;
        ReferenceFeatureRequirements required_reference_features;
        std::unique_ptr<rl_master::PinocchioMotionFeatures> pinocchio_motion_features;
        std::unique_ptr<Ort::Session> reference_anchor_fk_session;
        std::unordered_map<size_t, ReferenceAnchorStartupYawAlignment> reference_anchor_startup_yaw_alignment;
    };

    const std::vector<int> &currentActionIndexMap() const;
    const std::vector<int> &currentObsIndexMap() const;
    const std::vector<int> &currentReferenceIndexMap() const;
    const Sim2realCfg &activePolicyCfg() const;
    const ObservationBuilder &activeObservationBuilder() const;
    PolicyRuntimeGroup &activePolicyGroup();
    const ReferenceMotionProvider &activeReferenceMotionProvider() const;
    void refreshPolicyMode(int requested_mode, bool sanitize_invalid_mode = true);
    void handlePolicySwitch();
    int sanitizeRuntimeModeCommand(int mode_command);
    bool isKnownMode(int mode_id) const;
    void queueRuntimeWarningEvent(
        const std::string &event_type,
        const std::string &message,
        const std::map<std::string, std::string> &tags = {});
    void configureBaseVelocityEstimator(const SourceContractBaseVelocityEstimator &cfg);
    std::array<float, 3> estimateBaseLinearVelocity(const rl_master::RobotStateData &state);
    void updateStateFromIO(const rl_master::RobotStateData &state);
    void updateCommandFromIO(const rl_master::TeleopCommand &command);
    void initPolicyGroup(const Sim2realCfg &cfg, const std::string &tag, PolicyRuntimeGroup *group);
    void prefetchCurrentPolicyReferenceOutputs(bool advance_time_step);
    void warmStartPolicyState(double phase_t);
    void resetPolicyScheduler();
    PolicyRunOutput runPolicyGroup(
        PolicyRuntimeGroup *group,
        const std::vector<float> &stacked_obs,
        const std::vector<float> &current_observation,
        const ObservationFeatureContext &feature_context,
        bool advance_time_step = true);
    void initReferenceMotionProvider(
        const Sim2realCfg &cfg,
        const ReferenceFeatureRequirements &required_features,
        ReferenceMotionProvider *provider,
        const std::string &tag);
    int resolveReferenceEndAutoSwitchTotalSteps(const ModeProfile &profile) const;
    void scheduleReferenceEndAutoModeSwitch();
    bool applyPendingAutoModeSwitch(double phase_t);
    ObservationFeatureContext buildObservationFeatureContext(const Sim2realCfg &cfg, double phase_t);
    void buildStackedObservation(
        const std::deque<std::vector<float>> &observation_history,
        const char *context);
    void injectSonicReferenceFeatures(
        const Sim2realCfg &cfg,
        ObservationFeatureContext *feature_context) const;
    PolicyRunnerNode *findPolicyRunnerBySuffix(
        PolicyRuntimeGroup *group,
        const std::string &suffix);
    bool runSonicEncoder(
        ObservationFeatureContext *feature_context,
        bool advance_time_step);
    bool isJingchu01B2IdentificationMode() const;
    bool isJingchu01B3EstimatedMode() const;
    std::vector<float> jingchu01ProprioFrameWithoutMassCom(const std::vector<float> &frame) const;
    std::vector<float> jingchu01FlattenEstimatorHistory() const;
    void resetJingchu01MassComWorkflowState();
    void prepareJingchu01MassComWorkflowBeforePolicyRun();
    void updateJingchu01B2StaticEstimateAfterPolicyRun();
    void injectJingchu01B3EstimateIntoStackedObservation();
    void loadJingchu01B3EstimateForMode();
    void writeJingchu01B2EstimateFile(const std::vector<float> &mean, const std::vector<float> &stddev) const;
    std::string jingchu01MassComEstimatePath() const;
    bool canHotSwitch(int from_mode, int to_mode) const;
    const ModeProfile &modeProfileForModeId(int mode_id) const;

    void initModeProfiles();
    std::vector<ModeProfileSpec> loadModeProfileSpecsFromYaml() const;
    size_t profileIndexForMode(int mode_id, bool sanitize_invalid_mode) const;
    ModeProfile &activeModeProfile();
    const ModeProfile &activeModeProfile() const;
    void syncActiveProfileToRobotState();
    Ort::Env onnx_env_;
    std::shared_ptr<const rl_master::ModeProfileRegistry> mode_registry_;
    std::vector<std::string> joint_order_;
    std::vector<ModeProfile> mode_profiles_;
    std::unordered_map<int, size_t> mode_to_profile_index_;
    int default_mode_id_ = rl_master::kModeCodeMin;
    size_t active_profile_index_ = 0;
    int active_mode_id_ = rl_master::kModeCodeMin;
    int last_active_mode_id_ = std::numeric_limits<int>::min();
    int last_rejected_mode_command_ = std::numeric_limits<int>::min();
    int last_rejected_mode_id_ = std::numeric_limits<int>::min();
    uint64_t runtime_warning_seq_counter_ = 0;
    uint64_t pending_runtime_warning_seq_ = 0;
    std::string pending_runtime_warning_type_;
    std::string pending_runtime_warning_message_;
    std::map<std::string, std::string> pending_runtime_warning_tags_;
    rl_master::filters::BaseVelocityKalmanFilter base_velocity_filter_;
    double base_velocity_filter_last_time_sec_ = 0.0;
    bool base_velocity_filter_time_initialized_ = false;

    ExternalObservationProvider external_observation_provider_;
    void ensureIIWbcEngineInitialized(const Sim2realCfg &cfg);
    std::array<float, 3> extractIIWbcBaseLinVelBody(const Sim2realCfg &cfg) const;
    std::unique_ptr<rl_master::IIWbcInertialImpedance> iiwbc_engine_;
    std::string iiwbc_configured_urdf_path_;
    std::vector<float> iiwbc_base_lin_vel_;
    std::vector<float> iiwbc_last_action_;
    std::vector<float> iiwbc_tray_obs_;
    bool iiwbc_running_initialized_ = false;
    rl_master::DeployStateMachine deploy_state_machine_;
    rl_master::DeployLifecycleState last_deploy_state_ = rl_master::DeployLifecycleState::kInitializing;
    bool deploy_state_machine_initialized_ = false;
    size_t policy_step_counter_ = 0;
    bool policy_schedule_initialized_ = false;
    double next_policy_phase_t_ = 0.0;
    double last_policy_sample_time_sec_ = 0.0;
    double last_policy_sample_phase_t_ = 0.0;
    double phase_origin_t_ = 0.0;
    bool phase_origin_initialized_ = false;
    bool phase_reset_pending_ = true;
    bool observation_history_prefill_pending_ = false;
    bool running_start_reference_observation_seed_pending_ = false;
    int pending_auto_mode_switch_target_mode_id_ = -1;
    uint64_t pending_auto_mode_switch_trigger_step_ = 0;
    std::string pending_auto_mode_switch_reason_;

    std::vector<float> action;
    std::vector<float> joint_target_q;
    std::vector<float> joint_target_torque;
    std::unordered_map<std::string, std::vector<float>> prefetched_policy_extra_outputs_;
    std::unordered_map<std::string, std::vector<float>> latest_policy_extra_outputs_;
    ObservationFeatureContext latest_observation_feature_context_;

    std::vector<float> obs;
    std::deque<std::vector<float>> obs_deque;
    std::vector<float> stacked_obs_buffer_;
    Jingchu01MassComWorkflowState jingchu01_mass_com_workflow_;

    Cmd cmd;
    rl_master::logging::ControllerLogSnapshot latest_log_snapshot_;
    uint64_t log_frame_index_ = 0;
};

#endif // RL_CONTROLLER_H
