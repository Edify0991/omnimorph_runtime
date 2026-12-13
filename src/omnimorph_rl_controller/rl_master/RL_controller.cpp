#include "rl_controller_internal.hpp"

using namespace rl_master::controller_internal;


RL_controller::RL_controller()
    : RL_controller(nullptr)
{
}

RL_controller::RL_controller(std::shared_ptr<const rl_master::ModeProfileRegistry> mode_registry)
    : onnx_env_(ORT_LOGGING_LEVEL_WARNING, "RL_controller")
    , mode_registry_(std::move(mode_registry))
{
    robot = RobotState::create();
    if (!robot)
    {
        throw std::runtime_error("Failed to create RobotState object!");
    }
    deploy_state_machine_.setHotSwitchPredicate(
        [this](int from_mode, int to_mode) {
            return this->canHotSwitch(from_mode, to_mode);
        });
}

RL_controller::~RL_controller()
{
}

std::unique_ptr<RL_controller> RL_controller::create(std::shared_ptr<const rl_master::ModeProfileRegistry> mode_registry)
{
    return std::make_unique<RL_controller>(std::move(mode_registry));
}

const std::vector<int> &RL_controller::currentActionIndexMap() const
{
    return activeModeProfile().action_robot_indices;
}

const std::vector<int> &RL_controller::currentObsIndexMap() const
{
    return activeModeProfile().obs_index_map;
}

const std::vector<int> &RL_controller::currentReferenceIndexMap() const
{
    return activeModeProfile().reference_index_map;
}

const Sim2realCfg &RL_controller::activePolicyCfg() const
{
    return activeModeProfile().cfg;
}

const ObservationBuilder &RL_controller::activeObservationBuilder() const
{
    if (!activeModeProfile().observation_builder)
    {
        throw std::runtime_error("Active observation builder is null");
    }
    return *activeModeProfile().observation_builder;
}

RL_controller::PolicyRuntimeGroup &RL_controller::activePolicyGroup()
{
    return activeModeProfile().policy_group;
}

const ReferenceMotionProvider &RL_controller::activeReferenceMotionProvider() const
{
    return activeModeProfile().reference_motion;
}

std::vector<std::string> RL_controller::activeResolvedReferenceBodyNames() const
{
    const Sim2realCfg &cfg = activePolicyCfg();
    return effectiveReferenceBodyNames(cfg, &activeReferenceMotionProvider());
}

std::string RL_controller::activeResolvedReferenceAnchorBody() const
{
    const Sim2realCfg &cfg = activePolicyCfg();
    return effectiveReferenceAnchorBody(cfg, &activeReferenceMotionProvider());
}

std::vector<float> RL_controller::activeZeroPose() const
{
    const auto &profile = activeModeProfile();
    if (!profile.zero_pose.empty())
    {
        return profile.zero_pose;
    }
    return robot->default_angle;
}

void RL_controller::refreshPolicyMode(int requested_mode, bool sanitize_invalid_mode)
{
    if (mode_profiles_.empty())
    {
        throw std::runtime_error("No mode profile is loaded");
    }

    const size_t profile_index = profileIndexForMode(requested_mode, sanitize_invalid_mode);
    active_profile_index_ = profile_index;
    active_mode_id_ = mode_profiles_[profile_index].mode_id;
    syncActiveProfileToRobotState();
}

void RL_controller::handlePolicySwitch()
{
    if (last_active_mode_id_ == active_mode_id_)
    {
        return;
    }

    const auto &cfg = activePolicyCfg();
    if (cfg.obs_dim <= 0 || cfg.obs_stack_N <= 0)
    {
        throw std::runtime_error("Invalid active policy dimensions");
    }

    obs.assign(static_cast<size_t>(cfg.obs_dim), 0.0f);
    obs_deque.clear();
    for (int i = 0; i < cfg.obs_stack_N; ++i)
    {
        obs_deque.push_back(std::vector<float>(static_cast<size_t>(cfg.obs_dim), 0.0f));
    }
    stacked_obs_buffer_.assign(static_cast<size_t>(cfg.obs_dim * cfg.obs_stack_N), 0.0f);
    action.assign(static_cast<size_t>(cfg.action_dim), 0.0f);
    joint_target_q.assign(joint_order_.size(), 0.0f);
    joint_target_torque.assign(joint_order_.size(), 0.0f);
    if (cfg.policy_family == "opentrack_tracker" && robot)
    {
        robot->joint_target_q.assign(joint_order_.size(), 0.0f);
        robot->joint_target_tau.assign(joint_order_.size(), 0.0f);
    }
    observation_history_prefill_pending_ = true;
    prefetched_policy_extra_outputs_.clear();
    latest_policy_extra_outputs_.clear();
    pending_auto_mode_switch_target_mode_id_ = -1;
    pending_auto_mode_switch_trigger_step_ = 0;
    pending_auto_mode_switch_reason_.clear();
    resetPolicyScheduler();
    phase_reset_pending_ = true;
    auto &profile = activeModeProfile();
    if (profile.pinocchio_motion_features)
    {
        profile.pinocchio_motion_features->resetAlignment();
    }
    if (cfg.source_contract.base_velocity_estimator.reset_on_mode_switch)
    {
        base_velocity_filter_.reset();
        base_velocity_filter_time_initialized_ = false;
    }
    resetJingchu01MassComWorkflowState();
    if (isJingchu01B3EstimatedMode())
    {
        loadJingchu01B3EstimateForMode();
    }

    if (cfg.reset_policy_on_mode_switch)
    {
        auto &group = activePolicyGroup();
        if (group.strategy)
        {
            group.strategy->reset();
        }
        for (auto &node : group.runners)
        {
            if (node.runner)
            {
                node.runner->reset();
            }
        }
    }

    deploy_state_machine_.configure(cfg);
    deploy_state_machine_.setZeroPose(activeZeroPose());

    last_active_mode_id_ = active_mode_id_;
    std::cout << "[RL_controller] switch policy to "
              << activeModeProfile().tag
              << ", mode_id=" << active_mode_id_ << std::endl;
}

void RL_controller::queueRuntimeWarningEvent(
    const std::string &event_type,
    const std::string &message,
    const std::map<std::string, std::string> &tags)
{
    pending_runtime_warning_seq_ = ++runtime_warning_seq_counter_;
    pending_runtime_warning_type_ = event_type;
    pending_runtime_warning_message_ = message;
    pending_runtime_warning_tags_ = tags;
}

bool RL_controller::isKnownMode(int mode_id) const
{
    return mode_to_profile_index_.find(mode_id) != mode_to_profile_index_.end();
}

int RL_controller::sanitizeRuntimeModeCommand(int mode_command)
{
    const bool is_start_mode_command =
        mode_command >= rl_master::kCtrlWordStartModeBase &&
        mode_command < (rl_master::kCtrlWordStartModeBase + rl_master::kCtrlWordModeRange);
    const bool is_set_mode_command =
        mode_command >= rl_master::kCtrlWordSetModeBase &&
        mode_command < (rl_master::kCtrlWordSetModeBase + rl_master::kCtrlWordModeRange);

    if (!is_start_mode_command && !is_set_mode_command)
    {
        return mode_command;
    }

    const int requested_mode = is_start_mode_command
                                   ? (mode_command - rl_master::kCtrlWordStartModeBase)
                                   : (mode_command - rl_master::kCtrlWordSetModeBase);
    if (isKnownMode(requested_mode))
    {
        return mode_command;
    }

    if (last_rejected_mode_command_ != mode_command ||
        last_rejected_mode_id_ != requested_mode)
    {
        const std::string warning_message =
            "ignore invalid runtime mode request and keep current active mode";
        std::cerr << "[RL_controller] " << warning_message
                  << ": control_word=" << mode_command
                  << ", requested_mode_id=" << requested_mode
                  << ", keep active_mode_id=" << active_mode_id_
                  << std::endl;
        queueRuntimeWarningEvent(
            "invalid_runtime_mode_request_ignored",
            warning_message,
            {
                {"control_word", std::to_string(mode_command)},
                {"requested_mode_id", std::to_string(requested_mode)},
                {"kept_active_mode_id", std::to_string(active_mode_id_)},
            });
        last_rejected_mode_command_ = mode_command;
        last_rejected_mode_id_ = requested_mode;
    }

    if (is_start_mode_command)
    {
        return rl_master::kCtrlWordStartPolicy;
    }
    return -1;
}

void RL_controller::resetPolicyScheduler()
{
    policy_step_counter_ = 0;
    policy_schedule_initialized_ = false;
    next_policy_phase_t_ = 0.0;
    last_policy_sample_time_sec_ = 0.0;
    last_policy_sample_phase_t_ = 0.0;
}

const Sim2realCfg &RL_controller::runtimeCfg() const
{
    return activeModeProfile().cfg;
}

int RL_controller::activeModeId() const
{
    return active_mode_id_;
}

const std::string &RL_controller::activeConfigSection() const
{
    return activeModeProfile().config_section;
}

const rl_master::logging::ControllerLogSnapshot &RL_controller::latestLogSnapshot() const
{
    return latest_log_snapshot_;
}

void RL_controller::setExternalObservationFeature(const std::string &name, const std::vector<float> &values)
{
    external_observation_provider_.setFeature(name, values);
}

void RL_controller::setExternalObservationFeature(const std::string &name, const std::vector<float> &values, double monotonic_time_sec)
{
    external_observation_provider_.setFeature(name, values, monotonic_time_sec);
}

std::vector<rl_master::logging::RuntimeSourceSampleRecord> RL_controller::drainExternalObservationSamplesForLogging()
{
    std::vector<rl_master::logging::RuntimeSourceSampleRecord> out;
    const auto samples = external_observation_provider_.drainUpdatedSamples(activePolicyCfg().external_observations);
    out.reserve(samples.size());
    for (const auto &sample : samples)
    {
        rl_master::logging::RuntimeSourceSampleRecord record;
        record.monotonic_time_sec = sample.monotonic_time_sec;
        record.topic = "runtime/source/external/" + sample.name;
        record.sample_name = sample.name;
        record.tags["mode_id"] = std::to_string(activeModeId());
        record.tags["config_section"] = activeConfigSection();
        record.tags["update_seq"] = std::to_string(sample.update_seq);
        record.values["value"] = sample.values;
        out.push_back(std::move(record));
    }
    return out;
}

RL_controller::ModeProfile &RL_controller::activeModeProfile()
{
    if (mode_profiles_.empty() || active_profile_index_ >= mode_profiles_.size())
    {
        throw std::runtime_error("Active mode profile index is invalid");
    }
    return mode_profiles_[active_profile_index_];
}

const RL_controller::ModeProfile &RL_controller::activeModeProfile() const
{
    if (mode_profiles_.empty() || active_profile_index_ >= mode_profiles_.size())
    {
        throw std::runtime_error("Active mode profile index is invalid");
    }
    return mode_profiles_[active_profile_index_];
}

void RL_controller::syncActiveProfileToRobotState()
{
    if (!robot)
    {
        return;
    }
    if (mode_profiles_.empty() || active_profile_index_ >= mode_profiles_.size())
    {
        return;
    }
    const auto &profile = mode_profiles_[active_profile_index_];
    robot->joint_names = joint_order_;
    robot->default_angle = profile.default_angle;
}

const RL_controller::ModeProfile &RL_controller::modeProfileForModeId(int mode_id) const
{
    const size_t profile_index = profileIndexForMode(mode_id, false);
    if (profile_index >= mode_profiles_.size())
    {
        throw std::runtime_error("Resolved mode profile index is invalid");
    }
    return mode_profiles_[profile_index];
}

void RL_controller::RL_controller_Init(int startup_mode_id)
{
    cmd.vx = 0.0f;
    cmd.vy = 0.0f;
    cmd.dyaw = 0.0f;

    initModeProfiles();
    robot->initialize_buffers(joint_order_.size(), mode_profiles_.front().default_angle);
    robot->joint_names = joint_order_;

    int initial_mode_id = startup_mode_id;
    if (mode_to_profile_index_.find(initial_mode_id) == mode_to_profile_index_.end())
    {
        throw std::runtime_error(
            "[RL_controller] startup mode_id " + std::to_string(initial_mode_id) +
            " is not present in deploy_mode_profiles");
    }

    refreshPolicyMode(initial_mode_id, false);
    handlePolicySwitch();
    deploy_state_machine_initialized_ = false;
    last_deploy_state_ = rl_master::DeployLifecycleState::kInitializing;
    resetPolicyScheduler();
    phase_origin_t_ = 0.0;
    phase_origin_initialized_ = false;
    phase_reset_pending_ = true;

    start_time = std::chrono::high_resolution_clock::now();
}

rl_master::RobotCommandData RL_controller::step(
    const rl_master::RobotStateData &state,
    const rl_master::TeleopCommand &command,
    int mode_command,
    double phase_t)
{
    updateStateFromIO(state);
    updateCommandFromIO(command);

    if (!deploy_state_machine_initialized_)
    {
        handlePolicySwitch();
        deploy_state_machine_.configure(activePolicyCfg());
        deploy_state_machine_.initialize(robot->joint_q, activeZeroPose(), active_mode_id_);
        deploy_state_machine_initialized_ = true;
        last_deploy_state_ = deploy_state_machine_.state();
    }

    const bool auto_hot_switch_applied = applyPendingAutoModeSwitch(phase_t);

    const double now_s = rl_master::monotonicTimeSec();
    int sanitized_mode_command = sanitizeRuntimeModeCommand(mode_command);
    if (auto_hot_switch_applied)
    {
        sanitized_mode_command = rl_master::kCtrlWordSetModeBase + active_mode_id_;
    }
    auto deploy_output = deploy_state_machine_.update(
        sanitized_mode_command,
        now_s,
        robot->joint_q,
        robot->joint_dq);
    const auto previous_state = last_deploy_state_;

    if (isKnownMode(deploy_output.locomotion_mode))
    {
        refreshPolicyMode(deploy_output.locomotion_mode, false);
        handlePolicySwitch();
    }
    else
    {
        const std::string warning_message =
            "deploy state machine produced unknown locomotion_mode, keep current active mode";
        std::cerr << "[RL_controller] " << warning_message
                  << ": locomotion_mode=" << deploy_output.locomotion_mode
                  << ", keep active_mode_id=" << active_mode_id_
                  << std::endl;
        queueRuntimeWarningEvent(
            "unknown_locomotion_mode_ignored",
            warning_message,
            {
                {"locomotion_mode", std::to_string(deploy_output.locomotion_mode)},
                {"kept_active_mode_id", std::to_string(active_mode_id_)},
            });
    }

    const bool entered_running =
        (deploy_output.state == rl_master::DeployLifecycleState::kRunning) &&
        (previous_state != rl_master::DeployLifecycleState::kRunning);
    const bool policy_context_restarted = auto_hot_switch_applied;
    if (!phase_origin_initialized_ || phase_reset_pending_ || entered_running || policy_context_restarted)
    {
        phase_origin_t_ = phase_t;
        phase_origin_initialized_ = true;
        phase_reset_pending_ = false;
        if (entered_running || policy_context_restarted)
        {
            resetPolicyScheduler();
            running_start_reference_observation_seed_pending_ =
                activePolicyCfg().seed_running_start_observation_from_reference;
        }
    }
    const double local_phase_t = std::max(0.0, phase_t - phase_origin_t_);

    if (deploy_output.state != previous_state)
    {
        std::cout << "[RL_controller] lifecycle -> "
                  << rl_master::DeployStateMachine::stateName(deploy_output.state)
                  << std::endl;
        last_deploy_state_ = deploy_output.state;
    }
    if (deploy_output.state != rl_master::DeployLifecycleState::kRunning)
    {
        running_start_reference_observation_seed_pending_ = false;
    }

    bool policy_ran_this_tick = false;
    if (deploy_output.enable_policy)
    {
        const int policy_hz = std::max(1, activePolicyCfg().RL_control_f);
        const double policy_period_s = 1.0 / static_cast<double>(policy_hz);
        if (!policy_schedule_initialized_)
        {
            next_policy_phase_t_ = local_phase_t;
        }

        constexpr double kPolicyScheduleEps = 1.0e-9;
        const bool should_run_policy =
            !policy_schedule_initialized_ ||
            (local_phase_t + kPolicyScheduleEps >= next_policy_phase_t_);

        if (should_run_policy)
        {
            if (entered_running || policy_context_restarted)
            {
                warmStartPolicyState(local_phase_t);
            }
            if (latest_policy_extra_outputs_.empty())
            {
                prefetchCurrentPolicyReferenceOutputs(
                    activePolicyCfg().advance_time_step_on_reference_prefetch);
            }
            std::vector<float> current_obs = get_robot_observation(local_phase_t);
            const bool should_prefill_observation_history =
                activePolicyCfg().prefill_observation_history_on_running_start &&
                (entered_running || observation_history_prefill_pending_);
            const bool gmt_tracker = activePolicyCfg().policy_family == "gmt_tracker";
            if (should_prefill_observation_history)
            {
                obs_deque.clear();
                for (int i = 0; i < std::max(1, activePolicyCfg().obs_stack_N); ++i)
                {
                    obs_deque.push_back(current_obs);
                }
                observation_history_prefill_pending_ = false;
            }
            else if (!gmt_tracker)
            {
                update_obs_deque(current_obs);
            }

            const std::vector<float> policy_action = run_policy();
            if (gmt_tracker)
            {
                // Official GMT inference consumes the previous 20 proprio frames,
                // then appends the current frame for the next control step.
                update_obs_deque(current_obs);
            }
            robot->joint_target_q = get_joint_target_q(policy_action);
            robot->joint_target_tau = get_joint_target_torque(robot->joint_target_q);
            last_policy_sample_time_sec_ = now_s;
            last_policy_sample_phase_t_ = local_phase_t;
            policy_ran_this_tick = true;
            ++policy_step_counter_;
            scheduleReferenceEndAutoModeSwitch();

            // The policy forward above has already consumed the current
            // time_step. Prefetch the next reference frame immediately so the
            // next observation does not reuse the same reference twice.
            prefetchCurrentPolicyReferenceOutputs(false);

            if (!policy_schedule_initialized_)
            {
                next_policy_phase_t_ = local_phase_t + policy_period_s;
            }
            else
            {
                while (next_policy_phase_t_ <= local_phase_t + kPolicyScheduleEps)
                {
                    next_policy_phase_t_ += policy_period_s;
                }
            }
            policy_schedule_initialized_ = true;
        }
        else
        {
            if (robot->joint_target_q.size() != joint_order_.size())
            {
                if (!action.empty())
                {
                    robot->joint_target_q = get_joint_target_q(action);
                    robot->joint_target_tau = get_joint_target_torque(robot->joint_target_q);
                }
                else
                {
                    robot->joint_target_q = robot->default_angle;
                    robot->joint_target_tau = get_joint_target_torque(robot->joint_target_q);
                }
            }
            else
            {
                robot->joint_target_tau = get_joint_target_torque(robot->joint_target_q);
            }
        }
        robot->open_rl = rl_master::kOpenRlPolicyEnabled;
    }
    else if (deploy_output.enable_command_stream)
    {
        robot->joint_target_q.assign(robot->default_angle.begin(), robot->default_angle.end());
        const size_t copy_n = std::min(robot->joint_target_q.size(), deploy_output.target_q.size());
        for (size_t i = 0; i < copy_n; ++i)
        {
            robot->joint_target_q[i] = deploy_output.target_q[i];
        }
        robot->joint_target_tau = get_joint_target_torque(robot->joint_target_q);
        // Non-policy command stream (for lifecycle actions like zeroing).
        robot->open_rl = rl_master::kOpenRlCommandStream;
        prefetched_policy_extra_outputs_.clear();
        latest_policy_extra_outputs_.clear();
    }
    else
    {
        robot->joint_target_q = robot->joint_q;
        robot->joint_target_tau.assign(robot->joint_q.size(), 0.0f);
        robot->open_rl = (deploy_output.state == rl_master::DeployLifecycleState::kEstop)
                             ? rl_master::kOpenRlEstop
                             : rl_master::kOpenRlDisabled;
        prefetched_policy_extra_outputs_.clear();
        latest_policy_extra_outputs_.clear();
    }

    rl_master::RobotCommandData out_cmd;
    out_cmd.protocol_version = rl_master::kProtocolVersionDynamicJointsV2;
    out_cmd.active_joint_count = static_cast<int>(robot->joint_target_q.size());
    out_cmd.open_rl = robot->open_rl;
    out_cmd.joint_target_q = robot->joint_target_q;
    out_cmd.joint_target_dq.assign(robot->joint_target_q.size(), 0.0f);
    out_cmd.joint_target_tau = robot->joint_target_tau;

    const auto &safety_cfg = activePolicyCfg().safety;
    if (deploy_output.enable_policy)
    {
        if (safety_cfg.enable_tilt_cutoff && safety_cfg.max_tilt_rad > 0.0f)
        {
            const float tilt_rad = rl_master::runtime::computeTiltAngleRadFromQuatXyzw(robot->base_quat);
            if (tilt_rad > safety_cfg.max_tilt_rad)
            {
                estop();
                queueRuntimeWarningEvent(
                    "safety_tilt_cutoff",
                    "Base tilt exceeded max_tilt_rad (" + std::to_string(tilt_rad) +
                        " > " + std::to_string(safety_cfg.max_tilt_rad) + "), latching E-Stop.",
                    {});
                robot->joint_target_q = robot->joint_q;
                robot->joint_target_tau.assign(robot->joint_q.size(), 0.0f);
                robot->open_rl = rl_master::kOpenRlEstop;
                out_cmd.open_rl = rl_master::kOpenRlEstop;
                out_cmd.joint_target_q = robot->joint_q;
                out_cmd.joint_target_dq.assign(robot->joint_q.size(), 0.0f);
                out_cmd.joint_target_tau.assign(robot->joint_q.size(), 0.0f);
                deploy_output.state = rl_master::DeployLifecycleState::kEstop;
                deploy_output.enable_policy = false;
            }
        }
        if (deploy_output.enable_policy && safety_cfg.estop_on_nan_command &&
            rl_master::runtime::hasNonFiniteCommand(out_cmd))
        {
            estop();
            queueRuntimeWarningEvent(
                "safety_nan_command",
                "Non-finite (NaN/Inf) policy command detected, latching E-Stop.",
                {});
            robot->joint_target_q = robot->joint_q;
            robot->joint_target_tau.assign(robot->joint_q.size(), 0.0f);
            robot->open_rl = rl_master::kOpenRlEstop;
            out_cmd.open_rl = rl_master::kOpenRlEstop;
            out_cmd.joint_target_q = robot->joint_q;
            out_cmd.joint_target_dq.assign(robot->joint_q.size(), 0.0f);
            out_cmd.joint_target_tau.assign(robot->joint_q.size(), 0.0f);
            deploy_output.state = rl_master::DeployLifecycleState::kEstop;
            deploy_output.enable_policy = false;
        }
    }

    latest_log_snapshot_.valid = true;
    latest_log_snapshot_.frame_index = log_frame_index_++;
    latest_log_snapshot_.monotonic_time_sec = rl_master::monotonicTimeSec();
    latest_log_snapshot_.phase_t = local_phase_t;
    latest_log_snapshot_.phase_t_global = phase_t;
    latest_log_snapshot_.phase_origin_t = phase_origin_t_;
    latest_log_snapshot_.requested_mode_command = mode_command;
    latest_log_snapshot_.active_mode_id = active_mode_id_;
    latest_log_snapshot_.deploy_state = static_cast<int>(deploy_output.state);
    latest_log_snapshot_.active_profile_index = static_cast<int>(active_profile_index_);
    latest_log_snapshot_.policy_step_index = static_cast<uint64_t>(policy_step_counter_);
    latest_log_snapshot_.policy_ran_this_tick = policy_ran_this_tick;
    latest_log_snapshot_.policy_sample_time_sec = last_policy_sample_time_sec_;
    latest_log_snapshot_.policy_sample_age_sec =
        last_policy_sample_time_sec_ > 0.0 ? std::max(0.0, now_s - last_policy_sample_time_sec_) : 0.0;
    latest_log_snapshot_.open_rl = robot->open_rl;
    latest_log_snapshot_.cmd_vx = cmd.vx;
    latest_log_snapshot_.cmd_vy = cmd.vy;
    latest_log_snapshot_.cmd_dyaw = cmd.dyaw;
    latest_log_snapshot_.active_tag = activeModeProfile().tag;
    latest_log_snapshot_.active_config_section = activeModeProfile().config_section;
    latest_log_snapshot_.policy_name = activePolicyCfg().policy_name;
    latest_log_snapshot_.runtime_warning_seq = pending_runtime_warning_seq_;
    latest_log_snapshot_.runtime_warning_type = pending_runtime_warning_type_;
    latest_log_snapshot_.runtime_warning_message = pending_runtime_warning_message_;
    latest_log_snapshot_.runtime_warning_tags = pending_runtime_warning_tags_;
    latest_log_snapshot_.joint_q = robot->joint_q;
    latest_log_snapshot_.joint_dq = robot->joint_dq;
    latest_log_snapshot_.joint_tau = robot->joint_tau;
    latest_log_snapshot_.joint_target_q = robot->joint_target_q;
    latest_log_snapshot_.joint_target_tau = robot->joint_target_tau;
    latest_log_snapshot_.observation = deploy_output.enable_policy ? obs : std::vector<float>{};
    latest_log_snapshot_.policy_action = deploy_output.enable_policy ? action : std::vector<float>{};
    latest_log_snapshot_.named_features.clear();
    if (deploy_output.enable_policy)
    {
        latest_log_snapshot_.named_features = latest_observation_feature_context_.named_features;
        latest_log_snapshot_.named_features["policy_action_final"] = action;

        const std::string policy_output_prefix = "policy_output/";
        for (const auto &kv : latest_policy_extra_outputs_)
        {
            latest_log_snapshot_.named_features[policy_output_prefix + kv.first] = kv.second;
        }

        const std::string active_prefix = activeModeProfile().tag + "/";
        auto addPolicyOutputAlias = [&](const std::string &source_suffix, const std::string &alias) {
            const auto it = latest_policy_extra_outputs_.find(active_prefix + source_suffix);
            if (it != latest_policy_extra_outputs_.end())
            {
                latest_log_snapshot_.named_features[alias] = it->second;
            }
        };
        addPolicyOutputAlias("main/action", "base_action");
        addPolicyOutputAlias("main/__inference_time_ms", "base_inference_time_ms");
        addPolicyOutputAlias("main/__ort_run_time_ms", "base_ort_run_time_ms");
        addPolicyOutputAlias("residual/action", "residual_action");
        addPolicyOutputAlias("residual/__inference_time_ms", "residual_inference_time_ms");
        addPolicyOutputAlias("residual/__ort_run_time_ms", "residual_ort_run_time_ms");

        auto providerFlags = [](const std::vector<std::string> &providers) {
            std::vector<float> flags(3, 0.0f); // [TensorRT, CUDA, CPU]
            for (const auto &provider_name : providers)
            {
                const std::string provider = toLowerCopy(provider_name);
                if (provider.find("tensorrt") != std::string::npos)
                {
                    flags[0] = 1.0f;
                }
                if (provider.find("cuda") != std::string::npos)
                {
                    flags[1] = 1.0f;
                }
                if (provider.find("cpu") != std::string::npos)
                {
                    flags[2] = 1.0f;
                }
            }
            return flags;
        };
        for (const auto &node : activePolicyGroup().runners)
        {
            if (!node.runner)
            {
                continue;
            }
            const std::vector<float> flags = providerFlags(node.runner->effectiveExecutionProviders());
            latest_log_snapshot_.named_features["policy_provider_flags/" + node.name] = flags;
            if (node.name == active_prefix + "main")
            {
                latest_log_snapshot_.named_features["base_provider_flags"] = flags;
            }
            else if (node.name == active_prefix + "residual")
            {
                latest_log_snapshot_.named_features["residual_provider_flags"] = flags;
            }
        }
    }
    latest_log_snapshot_.external_feature_names.clear();
    for (const auto &spec : activePolicyCfg().external_observations)
    {
        latest_log_snapshot_.external_feature_names.push_back(spec.name);
    }
    pending_runtime_warning_seq_ = 0;
    pending_runtime_warning_type_.clear();
    pending_runtime_warning_message_.clear();
    pending_runtime_warning_tags_.clear();
    return out_cmd;
}

void RL_controller::estop()
{
    robot->open_rl = rl_master::kOpenRlDisabled;
}

std::vector<float> RL_controller::get_robot_observation(double phase_t)
{
    const auto &active_cfg = activePolicyCfg();

    const ObservationFeatureContext feature_context = buildObservationFeatureContext(active_cfg, phase_t);
    latest_observation_feature_context_ = feature_context;
    const RobotState *observation_robot = robot.get();
    RobotState running_start_seeded_robot;
    if (running_start_reference_observation_seed_pending_ && robot)
    {
        running_start_seeded_robot = *robot;
        bool seeded_any = false;

        const auto reference_joint_vel_it = feature_context.named_features.find("reference_joint_vel");
        if (reference_joint_vel_it != feature_context.named_features.end())
        {
            const auto &reference_joint_vel = reference_joint_vel_it->second;
            if (reference_joint_vel.size() == running_start_seeded_robot.joint_dq.size())
            {
                running_start_seeded_robot.joint_dq = reference_joint_vel;
                seeded_any = true;
            }
        }

        const auto reference_body_lin_vel_it = feature_context.named_features.find("reference_body_lin_vel_w");
        const auto reference_body_ang_vel_it = feature_context.named_features.find("reference_body_ang_vel_w");
        if ((reference_body_lin_vel_it != feature_context.named_features.end() ||
             reference_body_ang_vel_it != feature_context.named_features.end()) &&
            running_start_seeded_robot.base_quat.size() >= 4)
        {
            const std::vector<std::string> body_names =
                effectiveReferenceBodyNames(active_cfg, &activeReferenceMotionProvider());
            const std::string anchor_body =
                effectiveReferenceAnchorBody(active_cfg, &activeReferenceMotionProvider());
            const auto anchor_it = std::find(body_names.begin(), body_names.end(), anchor_body);
            if (anchor_it != body_names.end())
            {
                const size_t anchor_index =
                    static_cast<size_t>(std::distance(body_names.begin(), anchor_it));
                const std::array<float, 4> base_quat = {
                    running_start_seeded_robot.base_quat[0],
                    running_start_seeded_robot.base_quat[1],
                    running_start_seeded_robot.base_quat[2],
                    running_start_seeded_robot.base_quat[3]};
                const std::string velocity_source =
                    toLowerCopy(active_cfg.source_contract.sim_base.velocity_source);

                if (reference_body_lin_vel_it != feature_context.named_features.end())
                {
                    const auto &reference_body_lin_vel = reference_body_lin_vel_it->second;
                    const size_t offset = anchor_index * 3;
                    if ((offset + 2) < reference_body_lin_vel.size() &&
                        running_start_seeded_robot.base_lin_vel.size() >= 3)
                    {
                        std::array<float, 3> lin_vel_world = {
                            reference_body_lin_vel[offset + 0],
                            reference_body_lin_vel[offset + 1],
                            reference_body_lin_vel[offset + 2]};
                        if (velocity_source == "body_object_velocity_local" ||
                            velocity_source == "body_object_velocity_root_local" ||
                            velocity_source == "body_cvel")
                        {
                            lin_vel_world = rotateWorldVectorToBodyFrame(lin_vel_world, base_quat);
                        }
                        for (size_t i = 0; i < 3; ++i)
                        {
                            running_start_seeded_robot.base_lin_vel[i] = lin_vel_world[i];
                        }
                        seeded_any = true;
                    }
                }

                if (reference_body_ang_vel_it != feature_context.named_features.end())
                {
                    const auto &reference_body_ang_vel = reference_body_ang_vel_it->second;
                    const size_t offset = anchor_index * 3;
                    if ((offset + 2) < reference_body_ang_vel.size() &&
                        running_start_seeded_robot.base_ang_vel.size() >= 3)
                    {
                        std::array<float, 3> ang_vel_world = {
                            reference_body_ang_vel[offset + 0],
                            reference_body_ang_vel[offset + 1],
                            reference_body_ang_vel[offset + 2]};
                        const std::array<float, 3> ang_vel_observation =
                            rotateWorldVectorToBodyFrame(ang_vel_world, base_quat);
                        for (size_t i = 0; i < 3; ++i)
                        {
                            running_start_seeded_robot.base_ang_vel[i] = ang_vel_observation[i];
                        }
                        seeded_any = true;
                    }
                }
            }
        }

        if (seeded_any)
        {
            observation_robot = &running_start_seeded_robot;
            running_start_reference_observation_seed_pending_ = false;
        }
    }
    obs = activeObservationBuilder().build(
        *observation_robot,
        cmd,
        action,
        phase_t,
        active_cfg,
        currentObsIndexMap(),
        currentReferenceIndexMap(),
        feature_context);
    return obs;
}

std::vector<float> RL_controller::run_policy(std::deque<std::vector<float>> *obs_deque_ptr, bool advance_time_step)
{
    if (!obs_deque_ptr)
    {
        obs_deque_ptr = &obs_deque;
    }

    const auto &active_cfg = activePolicyCfg();
    PolicyRunOutput policy_output;
    if (active_cfg.policy_family == "sonic_tracker")
    {
        ObservationFeatureContext sonic_feature_context = latest_observation_feature_context_;
        if (!runSonicEncoder(&sonic_feature_context, advance_time_step))
        {
            throw std::runtime_error("SONIC encoder sub-model is missing or failed to initialize");
        }
        latest_observation_feature_context_ = sonic_feature_context;
        prepareJingchu01MassComWorkflowBeforePolicyRun();
    buildStackedObservation(*obs_deque_ptr, "policy run");
    injectJingchu01B3EstimateIntoStackedObservation();

        auto &group = activePolicyGroup();
        if (group.runners.empty() || !group.runners.front().runner)
        {
            throw std::runtime_error("SONIC decoder runner is missing");
        }

        const PolicyExecutionRequest request{
            &stacked_obs_buffer_,
            &obs,
            &action,
            &latest_observation_feature_context_.named_features,
            advance_time_step,
            static_cast<uint64_t>(policy_step_counter_)};
        PolicyInferenceResult decoder_result = group.runners.front().runner->infer(request);
        policy_output.action = std::move(decoder_result.action);
        policy_output.extra_outputs[group.runners.front().name + "/action"] = policy_output.action;
        for (auto &kv : decoder_result.extra_outputs)
        {
            policy_output.extra_outputs[group.runners.front().name + "/" + kv.first] = std::move(kv.second);
        }
        for (const auto &kv : latest_policy_extra_outputs_)
        {
            policy_output.extra_outputs.emplace(kv.first, kv.second);
        }
    }
    else
    {
        buildStackedObservation(*obs_deque_ptr, "policy run");

        policy_output = runPolicyGroup(
            &activePolicyGroup(),
            stacked_obs_buffer_,
            obs,
            latest_observation_feature_context_,
            advance_time_step);
    }
    std::vector<float> target_action = std::move(policy_output.action);
    latest_policy_extra_outputs_ = std::move(policy_output.extra_outputs);
    updateJingchu01B2StaticEstimateAfterPolicyRun();

    if (active_cfg.action_clip_stage == "raw_action")
    {
        for (auto &value : target_action)
        {
            value = std::clamp(value, -active_cfg.clip_actions, active_cfg.clip_actions);
        }
    }

    if (action.size() != target_action.size())
    {
        action.assign(target_action.size(), 0.0f);
    }
    for (size_t i = 0; i < target_action.size(); ++i)
    {
        target_action[i] = (1.0f - active_cfg.action_filter) * target_action[i] + active_cfg.action_filter * action[i];
    }

    action = target_action;
    return target_action;
}

std::deque<std::vector<float>> RL_controller::update_obs_deque(const std::vector<float> &new_obs)
{
    const auto &active_cfg = activePolicyCfg();
    if (new_obs.size() != static_cast<size_t>(active_cfg.obs_dim))
    {
        throw std::runtime_error(
            "Observation dim mismatch in deque update. got=" + std::to_string(new_obs.size()) +
            ", expected=" + std::to_string(active_cfg.obs_dim));
    }

    const size_t expected_stack = static_cast<size_t>(active_cfg.obs_stack_N);
    if (obs_deque.size() != expected_stack)
    {
        obs_deque.clear();
        for (size_t i = 0; i < expected_stack; ++i)
        {
            obs_deque.push_back(std::vector<float>(new_obs.size(), 0.0f));
        }
    }

    obs_deque.push_back(new_obs);
    while (obs_deque.size() > expected_stack)
    {
        obs_deque.pop_front();
    }
    return obs_deque;
}

std::vector<float> RL_controller::get_joint_target_torque(const std::vector<float> &target_q)
{
    const auto &active_cfg = activePolicyCfg();
    const std::vector<int> &action_robot_indices = currentActionIndexMap();
    const std::vector<float> &q = robot->joint_q;
    const std::vector<float> &dq = robot->joint_dq;
    std::vector<float> target_tau(target_q.size(), 0.0f);

    const size_t policy_dim = std::min(
        action_robot_indices.size(),
        std::min(active_cfg.kps.size(), active_cfg.kds.size()));
    for (size_t policy_idx = 0; policy_idx < policy_dim; ++policy_idx)
    {
        const int robot_idx = action_robot_indices[policy_idx];
        if (robot_idx < 0)
        {
            continue;
        }
        const size_t joint_idx = static_cast<size_t>(robot_idx);
        if (joint_idx >= target_q.size() || joint_idx >= q.size() || joint_idx >= dq.size())
        {
            continue;
        }
        float tau = 
            (target_q[joint_idx] - q[joint_idx]) * active_cfg.kps[policy_idx] +
            (0.0f - dq[joint_idx]) * active_cfg.kds[policy_idx];

        if (active_cfg.sim_dc_motor.enabled && policy_idx < active_cfg.action_joint_order.size())
        {
            const std::string &joint_name = active_cfg.action_joint_order[policy_idx];
            const auto vel_limit_it = active_cfg.sim_dc_motor.velocity_limit.find(joint_name);
            if (vel_limit_it != active_cfg.sim_dc_motor.velocity_limit.end())
            {
                tau = applyDcMotorTorqueSpeedClip(
                    tau,
                    dq[joint_idx],
                    active_cfg.sim_dc_motor.saturation_effort,
                    active_cfg.sim_dc_motor.effort_limit,
                    vel_limit_it->second);
            }
        }

        float limit = 0.0f;
        if (policy_idx < active_cfg.tau_limit.size())
        {
            limit = std::max(limit, std::abs(active_cfg.tau_limit[policy_idx]));
        }
        if (limit > 0.0f)
        {
            tau = std::clamp(tau, -limit, limit);
        }
        target_tau[joint_idx] = tau;
    }

    joint_target_torque = target_tau;
    return target_tau;
}

std::vector<float> RL_controller::get_joint_target_q(const std::vector<float> &policy_action)
{
    const Sim2realCfg &active_cfg = activePolicyCfg();
    const std::vector<int> &action_robot_indices = currentActionIndexMap();
    const std::vector<float> &q = robot->joint_q;
    const std::vector<float> &dq = robot->joint_dq;
    std::vector<float> target_q = robot->default_angle;
    if (target_q.size() != joint_order_.size())
    {
        target_q.assign(joint_order_.size(), 0.0f);
    }
    std::vector<float> action_anchor = robot->default_angle;
    if (action_anchor.size() != joint_order_.size())
    {
        action_anchor.assign(joint_order_.size(), 0.0f);
    }
    if (active_cfg.action_target_anchor == "reference_joint_pos")
    {
        const auto reference_joint_pos_it =
            latest_observation_feature_context_.named_features.find("reference_joint_pos");
        if (reference_joint_pos_it == latest_observation_feature_context_.named_features.end())
        {
            throw std::runtime_error(
                "action_target_anchor=reference_joint_pos but reference_joint_pos is missing from observation feature context");
        }
        action_anchor = fitDim(reference_joint_pos_it->second, joint_order_.size());
    }
    const size_t action_count = std::min(
        policy_action.size(),
        std::min(action_robot_indices.size(), static_cast<size_t>(std::max(0, active_cfg.action_dim))));
    for (size_t policy_idx = 0; policy_idx < action_count; ++policy_idx)
    {
        const int robot_idx = action_robot_indices[policy_idx];
        if (robot_idx < 0 || static_cast<size_t>(robot_idx) >= target_q.size())
        {
            continue;
        }
        const float joint_action_scale =
            policy_idx < active_cfg.action_scales.size() ? active_cfg.action_scales[policy_idx] : active_cfg.action_scale;
        float target_delta = policy_action[policy_idx] * joint_action_scale;
        if (active_cfg.action_clip_stage == "target_delta" && active_cfg.target_delta_clip > 0.0f)
        {
            target_delta = std::clamp(
                target_delta,
                -active_cfg.target_delta_clip,
                active_cfg.target_delta_clip);
        }
        float target_position =
            action_anchor[static_cast<size_t>(robot_idx)] +
            target_delta;
        if (active_cfg.action_clip_stage == "target_q" && active_cfg.target_q_clip > 0.0f)
        {
            target_position = std::clamp(
                target_position,
                -active_cfg.target_q_clip,
                active_cfg.target_q_clip);
        }
        if (active_cfg.target_q_velocity_envelope.enabled &&
            policy_idx < active_cfg.action_joint_order.size() &&
            policy_idx < active_cfg.kps.size() &&
            policy_idx < active_cfg.kds.size() &&
            static_cast<size_t>(robot_idx) < q.size() &&
            static_cast<size_t>(robot_idx) < dq.size())
        {
            const std::string &joint_name = active_cfg.action_joint_order[policy_idx];
            const auto x1_it = active_cfg.target_q_velocity_envelope.x1.find(joint_name);
            const auto x2_it = active_cfg.target_q_velocity_envelope.x2.find(joint_name);
            const auto y1_it = active_cfg.target_q_velocity_envelope.y1.find(joint_name);
            const auto y2_it = active_cfg.target_q_velocity_envelope.y2.find(joint_name);
            if (x1_it != active_cfg.target_q_velocity_envelope.x1.end() &&
                x2_it != active_cfg.target_q_velocity_envelope.x2.end() &&
                y1_it != active_cfg.target_q_velocity_envelope.y1.end() &&
                y2_it != active_cfg.target_q_velocity_envelope.y2.end())
            {
                target_position = clampTargetQToVelocityEnvelope(
                    target_position,
                    q[static_cast<size_t>(robot_idx)],
                    dq[static_cast<size_t>(robot_idx)],
                    active_cfg.kps[policy_idx],
                    active_cfg.kds[policy_idx],
                    x1_it->second,
                    x2_it->second,
                    y1_it->second,
                    y2_it->second,
                    active_cfg.target_q_velocity_envelope.zero_velocity_epsilon);
            }
        }
        if (active_cfg.clamp_target_q_to_joint_limits && policy_idx < active_cfg.action_joint_order.size())
        {
            const std::string &joint_name = active_cfg.action_joint_order[policy_idx];
            const auto limit_it = active_cfg.robotCfg.joint_limit_range.find(joint_name);
            if (limit_it != active_cfg.robotCfg.joint_limit_range.end() && limit_it->second.size() >= 2)
            {
                const float lower = limit_it->second[0] + active_cfg.target_q_joint_limit_margin;
                const float upper = limit_it->second[1] - active_cfg.target_q_joint_limit_margin;
                if (lower <= upper)
                {
                    target_position = std::clamp(target_position, lower, upper);
                }
            }
        }
        target_q[static_cast<size_t>(robot_idx)] = target_position;
    }

    joint_target_q = target_q;
    return target_q;
}
