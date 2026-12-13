#include "rl_controller_internal.hpp"

using namespace rl_master::controller_internal;

void RL_controller::buildStackedObservation(
    const std::deque<std::vector<float>> &observation_history,
    const char *context)
{
    const auto &active_cfg = activePolicyCfg();
    const size_t frame_dim = static_cast<size_t>(active_cfg.obs_dim);

    if (active_cfg.policy_family == "sonic_tracker")
    {
        if (frame_dim != kSonicHistoryFrameDim || obs.size() != frame_dim)
        {
            throw std::runtime_error(
                "SONIC observation must contain one 93D proprioception frame");
        }
        if (observation_history.size() != static_cast<size_t>(active_cfg.obs_stack_N))
        {
            throw std::runtime_error("SONIC proprioception history length mismatch");
        }

        const auto token_it = latest_observation_feature_context_.named_features.find("token_state");
        if (token_it == latest_observation_feature_context_.named_features.end())
        {
            throw std::runtime_error("SONIC token_state is missing before decoder inference");
        }
        const std::vector<float> token_state = fitDim(token_it->second, kSonicTokenDim);
        const size_t expected_obs_size = token_state.size() + frame_dim * observation_history.size();
        stacked_obs_buffer_.clear();
        stacked_obs_buffer_.reserve(expected_obs_size);
        stacked_obs_buffer_.insert(stacked_obs_buffer_.end(), token_state.begin(), token_state.end());
        for (const auto &history_frame : observation_history)
        {
            if (history_frame.size() != frame_dim)
            {
                throw std::runtime_error(
                    std::string("SONIC history frame dim mismatch") +
                    (context ? std::string(" during ") + context : std::string()));
            }
            stacked_obs_buffer_.insert(
                stacked_obs_buffer_.end(),
                history_frame.begin(),
                history_frame.end());
        }
        return;
    }

    if (active_cfg.policy_family == "gmt_tracker")
    {
        constexpr size_t kGmtMimicDim = 600;
        if (frame_dim <= kGmtMimicDim || obs.size() != frame_dim)
        {
            throw std::runtime_error(
                "GMT observation must contain 600 mimic values followed by current proprioception");
        }
        if (observation_history.size() != static_cast<size_t>(active_cfg.obs_stack_N))
        {
            throw std::runtime_error("GMT proprioception history length mismatch");
        }

        const size_t proprio_dim = frame_dim - kGmtMimicDim;
        const size_t expected_obs_size = frame_dim + proprio_dim * observation_history.size();
        stacked_obs_buffer_.clear();
        stacked_obs_buffer_.reserve(expected_obs_size);
        stacked_obs_buffer_.insert(stacked_obs_buffer_.end(), obs.begin(), obs.end());
        for (const auto &history_frame : observation_history)
        {
            if (history_frame.size() != frame_dim)
            {
                throw std::runtime_error(
                    std::string("GMT history frame dim mismatch") +
                    (context ? std::string(" during ") + context : std::string()));
            }
            stacked_obs_buffer_.insert(
                stacked_obs_buffer_.end(),
                history_frame.begin() + static_cast<std::ptrdiff_t>(kGmtMimicDim),
                history_frame.end());
        }
        return;
    }

    const size_t expected_obs_size = frame_dim * observation_history.size();
    if (stacked_obs_buffer_.size() != expected_obs_size)
    {
        stacked_obs_buffer_.assign(expected_obs_size, 0.0f);
    }

    for (const auto &frame_obs : observation_history)
    {
        if (frame_obs.size() != frame_dim)
        {
            throw std::runtime_error(
                std::string("Stacked observation frame dim mismatch") +
                (context ? std::string(" during ") + context : std::string()) +
                ". got=" + std::to_string(frame_obs.size()) +
                ", expected=" + std::to_string(active_cfg.obs_dim));
        }
    }

    if (active_cfg.observation_stack_layout == "frame_major")
    {
        size_t offset = 0;
        for (const auto &frame_obs : observation_history)
        {
            std::copy(
                frame_obs.begin(),
                frame_obs.end(),
                stacked_obs_buffer_.begin() + static_cast<std::ptrdiff_t>(offset));
            offset += frame_obs.size();
        }
        return;
    }

    if (active_cfg.observation_stack_layout != "term_major")
    {
        throw std::runtime_error(
            "Unsupported observation_stack_layout: " + active_cfg.observation_stack_layout);
    }

    size_t offset = 0;
    for (const auto &term : activeObservationBuilder().termLayout())
    {
        if (term.offset + term.dim > frame_dim)
        {
            throw std::runtime_error(
                "Observation term layout exceeds frame dim for term '" + term.name + "'");
        }
        for (const auto &frame_obs : observation_history)
        {
            std::copy(
                frame_obs.begin() + static_cast<std::ptrdiff_t>(term.offset),
                frame_obs.begin() + static_cast<std::ptrdiff_t>(term.offset + term.dim),
                stacked_obs_buffer_.begin() + static_cast<std::ptrdiff_t>(offset));
            offset += term.dim;
        }
    }
}

bool RL_controller::canHotSwitch(int from_mode, int to_mode) const
{
    if (from_mode == to_mode)
    {
        return true;
    }

    const auto from_it = mode_to_profile_index_.find(from_mode);
    const auto to_it = mode_to_profile_index_.find(to_mode);
    if (from_it == mode_to_profile_index_.end() ||
        to_it == mode_to_profile_index_.end())
    {
        std::cout << "[RL_controller] hot switch rejected: unknown mode id transition from "
                  << from_mode << " to " << to_mode << std::endl;
        return false;
    }

    const auto &from_profile = modeProfileForModeId(from_mode);
    const auto &to_profile = modeProfileForModeId(to_mode);
    const auto &from_cfg = from_profile.cfg;
    const auto &to_cfg = to_profile.cfg;

    auto reject = [&](const std::string &reason) {
        std::cout << "[RL_controller] hot switch rejected: from mode_id=" << from_mode
                  << " (" << from_profile.tag << ")"
                  << " to mode_id=" << to_mode
                  << " (" << to_profile.tag << ")"
                  << ", reason=" << reason << std::endl;
        return false;
    };

    // Hot switching only needs the robot-facing runtime contract to stay
    // compatible. Policy family, observation layout, reference usage, and
    // manifest internals are reset on switch and do not need to match.
    if (from_cfg.action_dim != to_cfg.action_dim)
    {
        return reject("action_dim mismatch");
    }
    if (from_cfg.control_mode != to_cfg.control_mode)
    {
        return reject(
            "control_mode mismatch: '" + from_cfg.control_mode +
            "' vs '" + to_cfg.control_mode + "'");
    }
    if (from_cfg.action_joint_order != to_cfg.action_joint_order)
    {
        return reject("action_joint_order mismatch");
    }
    if (from_cfg.installed_joint_run_modes != to_cfg.installed_joint_run_modes)
    {
        return reject("installed_joint_run_modes mismatch");
    }
    return true;
}

size_t RL_controller::profileIndexForMode(int mode_id, bool sanitize_invalid_mode) const
{
    (void)sanitize_invalid_mode;
    const auto it = mode_to_profile_index_.find(mode_id);
    if (it != mode_to_profile_index_.end())
    {
        return it->second;
    }
    throw std::runtime_error("Unknown mode id: " + std::to_string(mode_id));
}

std::vector<RL_controller::ModeProfileSpec> RL_controller::loadModeProfileSpecsFromYaml() const
{
    std::shared_ptr<const rl_master::ModeProfileRegistry> registry = mode_registry_;
    if (!registry)
    {
        throw std::runtime_error(
            "RL_controller requires an injected ModeProfileRegistry. "
            "Lazy registry self-loading has been disabled for strict debugging.");
    }

    const auto &parsed_specs = registry->specs();
    if (parsed_specs.empty())
    {
        throw std::runtime_error("mode registry is empty");
    }

    std::vector<ModeProfileSpec> parsed;
    parsed.reserve(parsed_specs.size());
    for (const auto &spec : parsed_specs)
    {
        ModeProfileSpec node_spec;
        node_spec.mode_id = spec.mode_id;
        node_spec.config_section = spec.config_section;
        node_spec.tag = spec.tag.empty() ? spec.config_section : spec.tag;
        parsed.push_back(std::move(node_spec));
    }

    return parsed;
}

void RL_controller::initModeProfiles()
{
    mode_profiles_.clear();
    mode_to_profile_index_.clear();

    if (!mode_registry_)
    {
        throw std::runtime_error(
            "RL_controller::initModeProfiles requires an injected ModeProfileRegistry. "
            "Lazy registry self-loading has been disabled for strict debugging.");
    }

    const std::vector<ModeProfileSpec> specs = loadModeProfileSpecsFromYaml();
    if (specs.empty())
    {
        throw std::runtime_error("No deploy mode profile spec is configured");
    }

    joint_order_ = mode_registry_->jointOrder();
    if (joint_order_.empty())
    {
        throw std::runtime_error("Global robot joint order resolved from mode registry is empty");
    }

    for (const auto &spec : specs)
    {
        if (mode_to_profile_index_.find(spec.mode_id) != mode_to_profile_index_.end())
        {
            throw std::runtime_error("Duplicate mode_id in deploy_mode_profiles: " + std::to_string(spec.mode_id));
        }
        if (spec.mode_id < rl_master::kModeCodeMin || spec.mode_id > rl_master::kModeCodeMax)
        {
            throw std::runtime_error(
                "mode_id out of supported range [" +
                std::to_string(rl_master::kModeCodeMin) +
                ", " +
                std::to_string(rl_master::kModeCodeMax) +
                "]: " +
                std::to_string(spec.mode_id));
        }

        const auto &cfg = mode_registry_->cfgForSection(spec.config_section);
        const auto &layout = mode_registry_->layoutForSection(spec.config_section);

        ModeProfile profile;
        profile.mode_id = spec.mode_id;
        profile.config_section = spec.config_section;
        profile.tag = spec.tag;
        profile.cfg = cfg;
        profile.joint_names = joint_order_;
        profile.default_angle = layout.default_angle;
        profile.zero_pose = layout.zero_pose;
        profile.action_robot_indices = layout.action_global_indices;
        profile.obs_index_map = layout.obs_global_indices;
        profile.reference_index_map = layout.reference_global_indices;
        profile.observation_manifest = ObservationManifest::loadFromYAML(profile.cfg.observation_manifest_path);
        profile.required_reference_features = collectRequiredReferenceFeatures(profile.observation_manifest);
        collectRequiredReferenceFeatures(
            mergedComputedFeatures(profile.observation_manifest, profile.cfg),
            &profile.required_reference_features);
        augmentRequiredReferenceFeaturesForPolicy(profile.cfg, &profile.required_reference_features);
        validateRequiredReferenceSourceContract(profile.cfg, profile.required_reference_features, profile.tag);
        profile.observation_builder = std::make_unique<ObservationBuilder>(profile.observation_manifest);
        if (profile.observation_builder->expectedDim() != static_cast<size_t>(profile.cfg.obs_dim))
        {
            throw std::runtime_error(
                profile.tag + " observation manifest dim (" +
                std::to_string(profile.observation_builder->expectedDim()) +
                ") does not match cfg obs_dim (" + std::to_string(profile.cfg.obs_dim) + ")");
        }
        initPolicyGroup(profile.cfg, profile.tag, &profile.policy_group);
        initReferenceMotionProvider(
            profile.cfg,
            profile.required_reference_features,
            &profile.reference_motion,
            profile.tag);
        profile.resolved_reference_end_total_steps =
            resolveReferenceEndAutoSwitchTotalSteps(profile);
        validateRequiredNamedBodyLayout(
            profile.cfg,
            profile.required_reference_features,
            &profile.reference_motion,
            profile.tag);
        if (profile.required_reference_features.named_body_layout)
        {
            if (profile.cfg.pinocchio_urdf_path.empty())
            {
                throw std::runtime_error(
                    "[RL_controller][" + profile.tag +
                    "] named-body observation features require pinocchio_urdf_path or pinocchio_urdf_file.");
            }
            if (!std::filesystem::exists(profile.cfg.pinocchio_urdf_path))
            {
                throw std::runtime_error(
                    "[RL_controller][" + profile.tag +
                    "] pinocchio URDF does not exist: " + profile.cfg.pinocchio_urdf_path);
            }

            profile.pinocchio_motion_features = std::make_unique<rl_master::PinocchioMotionFeatures>(
                profile.cfg.pinocchio_urdf_path,
                profile.joint_names);
            if (!profile.pinocchio_motion_features->available())
            {
                throw std::runtime_error(
                    "[RL_controller][" + profile.tag +
                    "] failed to initialize Pinocchio motion features: " +
                    profile.pinocchio_motion_features->lastError());
            }
        }
        if (profile.cfg.reference_anchor_current_source == "fk_onnx")
        {
            if (profile.cfg.reference_anchor_fk_path.empty() ||
                !std::filesystem::exists(profile.cfg.reference_anchor_fk_path))
            {
                throw std::runtime_error(
                    "[RL_controller][" + profile.tag +
                    "] reference_anchor_current_source='fk_onnx' but FK ONNX does not exist: " +
                    profile.cfg.reference_anchor_fk_path);
            }
            Ort::SessionOptions fk_session_options;
            fk_session_options.SetGraphOptimizationLevel(GraphOptimizationLevel::ORT_ENABLE_ALL);
            fk_session_options.SetExecutionMode(ExecutionMode::ORT_SEQUENTIAL);
            fk_session_options.SetIntraOpNumThreads(std::max(1, profile.cfg.onnx_intra_threads));
            fk_session_options.SetInterOpNumThreads(std::max(1, profile.cfg.onnx_inter_threads));
            profile.reference_anchor_fk_session = std::make_unique<Ort::Session>(
                onnx_env_,
                profile.cfg.reference_anchor_fk_path.c_str(),
                fk_session_options);
        }

        mode_to_profile_index_[profile.mode_id] = mode_profiles_.size();
        mode_profiles_.push_back(std::move(profile));
    }

    default_mode_id_ = mode_profiles_.front().mode_id;
    active_mode_id_ = default_mode_id_;
    active_profile_index_ = profileIndexForMode(default_mode_id_, false);

    for (const auto &profile : mode_profiles_)
    {
        const auto &auto_cfg = profile.cfg.auto_switch_on_reference_end;
        if (!auto_cfg.enabled)
        {
            continue;
        }
        if (!isKnownMode(auto_cfg.target_mode_id))
        {
            throw std::runtime_error(
                "[RL_controller][" + profile.tag +
                "] auto_switch_on_reference_end.target_mode_id is not present in deploy_mode_profiles: " +
                std::to_string(auto_cfg.target_mode_id));
        }
        if (profile.resolved_reference_end_total_steps <= 0)
        {
            throw std::runtime_error(
                "[RL_controller][" + profile.tag +
                "] auto_switch_on_reference_end is enabled but total reference steps could not be resolved.");
        }
        std::cout << "[RL_controller][" << profile.tag
                  << "] reference-end auto switch armed: total_steps="
                  << profile.resolved_reference_end_total_steps
                  << ", target_mode_id=" << auto_cfg.target_mode_id
                  << std::endl;
    }

    std::cout << "[RL_controller] mode profiles loaded: " << mode_profiles_.size() << std::endl;
    for (const auto &profile : mode_profiles_)
    {
        std::cout << "  - mode_id=" << profile.mode_id
                  << ", tag=" << profile.tag
                  << ", section=" << profile.config_section
                  << ", policy=" << profile.cfg.policy_name << std::endl;
    }
}

void RL_controller::configureBaseVelocityEstimator(const SourceContractBaseVelocityEstimator &cfg)
{
    rl_master::filters::BaseVelocityKalmanFilter::Options options;
    options.initial_variance = cfg.initial_variance;
    options.process_noise = cfg.process_noise;
    options.accel_noise = cfg.accel_noise;
    options.min_dt = cfg.min_dt;
    options.max_dt = cfg.max_dt;
    base_velocity_filter_.configure(options);
}

std::array<float, 3> RL_controller::estimateBaseLinearVelocity(const rl_master::RobotStateData &state)
{
    const auto &cfg = activePolicyCfg().source_contract.base_velocity_estimator;
    if (!cfg.enabled)
    {
        return state.base_lin_vel;
    }

    configureBaseVelocityEstimator(cfg);

    const double now_sec = rl_master::monotonicTimeSec();
    float dt = 0.0f;
    if (base_velocity_filter_time_initialized_)
    {
        dt = static_cast<float>(now_sec - base_velocity_filter_last_time_sec_);
    }
    base_velocity_filter_last_time_sec_ = now_sec;
    base_velocity_filter_time_initialized_ = true;

    if (!base_velocity_filter_.initialized())
    {
        base_velocity_filter_.reset(state.base_lin_vel_valid ? state.base_lin_vel : std::array<float, 3>{0.0f, 0.0f, 0.0f});
    }

    if (cfg.use_imu_prediction && state.base_lin_acc_valid)
    {
        std::array<float, 3> linear_acc_w = state.base_lin_acc;
        if (toLowerCopy(cfg.imu_accel_frame) == "body")
        {
            linear_acc_w = rotateVectorByQuat(linear_acc_w, state.base_quat);
        }
        if (cfg.imu_accel_includes_gravity)
        {
            linear_acc_w[2] -= cfg.gravity_mps2;
        }
        base_velocity_filter_.predict(linear_acc_w, dt);
    }
    else
    {
        base_velocity_filter_.predict({0.0f, 0.0f, 0.0f}, dt);
    }

    if (cfg.use_input_velocity_measurement && state.base_lin_vel_valid)
    {
        base_velocity_filter_.updateVelocity(state.base_lin_vel, cfg.input_velocity_measurement_noise);
    }

    if (cfg.zero_velocity_update && state.base_lin_acc_valid)
    {
        float max_joint_dq = 0.0f;
        for (const float dq : state.joint_dq)
        {
            max_joint_dq = std::max(max_joint_dq, std::fabs(dq));
        }
        const float ang_vel_norm = vectorNorm3(state.base_ang_vel);
        const float acc_norm = vectorNorm3(state.base_lin_acc);
        const float expected_acc_norm = cfg.imu_accel_includes_gravity ? cfg.gravity_mps2 : 0.0f;
        const bool stationary =
            max_joint_dq <= cfg.stationary_joint_velocity_threshold &&
            ang_vel_norm <= cfg.stationary_ang_vel_threshold &&
            std::fabs(acc_norm - expected_acc_norm) <= cfg.stationary_accel_norm_tolerance;
        if (stationary)
        {
            base_velocity_filter_.updateVelocity({0.0f, 0.0f, 0.0f}, cfg.zero_velocity_measurement_noise);
        }
    }

    return base_velocity_filter_.velocity();
}

void RL_controller::updateStateFromIO(const rl_master::RobotStateData &state)
{
    const size_t joint_count = joint_order_.size();
    if (robot->joint_q.size() != joint_count)
    {
        robot->initialize_buffers(joint_count, robot->default_angle);
        robot->joint_names = joint_order_;
    }
    for (size_t i = 0; i < joint_count; ++i)
    {
        robot->joint_q[i] = (i < state.joint_q.size()) ? state.joint_q[i] : robot->default_angle[i];
        robot->joint_dq[i] = (i < state.joint_dq.size()) ? state.joint_dq[i] : 0.0f;
        robot->joint_tau[i] = (i < state.joint_tau.size()) ? state.joint_tau[i] : 0.0f;
    }

    for (size_t i = 0; i < 3; ++i)
    {
        robot->base_pos_w[i] = state.base_pos_w[i];
        robot->base_ang_vel[i] = state.base_ang_vel[i];
        robot->base_rpy[i] = state.base_rpy[i];
    }

    const std::array<float, 3> estimated_base_lin_vel = estimateBaseLinearVelocity(state);
    for (size_t i = 0; i < 3; ++i)
    {
        robot->base_lin_vel[i] = estimated_base_lin_vel[i];
    }

    for (size_t i = 0; i < 4; ++i)
    {
        robot->base_quat[i] = state.base_quat[i];
    }
}

void RL_controller::updateCommandFromIO(const rl_master::TeleopCommand &command)
{
    const auto &limits = activePolicyCfg().command_limits;
    if (limits.enabled)
    {
        cmd.vx = std::clamp(command.vx, limits.vx_min, limits.vx_max);
        cmd.vy = std::clamp(command.vy, limits.vy_min, limits.vy_max);
        cmd.dyaw = std::clamp(command.dyaw, limits.dyaw_min, limits.dyaw_max);
        return;
    }
    cmd.vx = command.vx;
    cmd.vy = command.vy;
    cmd.dyaw = command.dyaw;
}

void RL_controller::initPolicyGroup(const Sim2realCfg &cfg, const std::string &tag, PolicyRuntimeGroup *group)
{
    if (!group)
    {
        throw std::runtime_error("initPolicyGroup: group is null");
    }

    group->runners.clear();
    if (cfg.inference_strategy == "chunked_receding")
    {
        group->strategy = std::make_unique<ChunkedRecedingInferenceStrategy>();
    }
    else if (cfg.inference_strategy == "residual_additive")
    {
        group->strategy = std::make_unique<ResidualAdditiveInferenceStrategy>();
    }
    else
    {
        group->strategy = std::make_unique<SyncWeightedInferenceStrategy>();
    }
    group->strategy->configure(PolicyInferenceConfig{
        cfg.inference_strategy,
        static_cast<size_t>(std::max(0, cfg.action_dim)),
        cfg.action_chunk_steps,
        cfg.action_chunk_execute_steps,
        cfg.action_chunk_replan_interval});
    group->strategy->reset();

    Sim2realCfg primary_cfg = cfg;
    if (primary_cfg.action_output_indices.empty() &&
        (!primary_cfg.action_output_source_order.empty() || !primary_cfg.action_output_target_order.empty()))
    {
        primary_cfg.action_output_indices = buildIndexMapFromJointOrderAliases(
            primary_cfg,
            joint_order_,
            primary_cfg.action_output_source_order,
            primary_cfg.action_output_target_order,
            tag + "/main.action_output_order_mapping");
    }

    PolicyRunnerNode primary;
    primary.name = tag + "/main";
    primary.weight = 1.0f;
    if (primary_cfg.policy_adapter == "instinct_parkour")
    {
        primary.runner = std::make_unique<InstinctParkourPolicyAdapter>(
            onnx_env_, primary_cfg, primary.name);
    }
    else
    {
        primary.runner = std::make_unique<OnnxPolicyAdapter>(
            onnx_env_,
            primary_cfg.policy_path,
            primary_cfg,
            primary.name);
    }
    primary.runner->init();
    group->runners.push_back(std::move(primary));

    for (const auto &sub : cfg.sub_models)
    {
        if (!sub.enabled)
        {
            continue;
        }

        Sim2realCfg sub_cfg = cfg;
        sub_cfg.policy_path = sub.policy_path;
        if (sub.action_dim > 0)
        {
            sub_cfg.action_dim = sub.action_dim;
        }
        sub_cfg.obs_input_name = sub.obs_input_name;
        sub_cfg.action_output_name = sub.action_output_name;
        sub_cfg.time_step_input_name = sub.time_step_input_name;
        sub_cfg.time_step_start = sub.time_step_start;
        sub_cfg.enable_time_step_input = sub.enable_time_step_input;
        sub_cfg.strict_model_io = sub.strict_model_io;
        sub_cfg.extra_output_names = sub.extra_output_names;
        sub_cfg.onnx_inputs = sub.onnx_inputs;
        sub_cfg.action_output_indices = sub.action_output_indices;
        sub_cfg.action_output_source_order = sub.action_output_source_order;
        sub_cfg.action_output_target_order = sub.action_output_target_order;
        sub_cfg.enable_metadata_check = sub.enable_metadata_check;
        sub_cfg.metadata_check_strict = sub.metadata_check_strict;
        sub_cfg.required_metadata_keys = sub.required_metadata_keys;
        sub_cfg.expected_metadata = sub.expected_metadata;
        if (sub_cfg.action_output_indices.empty() &&
            (!sub_cfg.action_output_source_order.empty() || !sub_cfg.action_output_target_order.empty()))
        {
            sub_cfg.action_output_indices = buildIndexMapFromJointOrderAliases(
                sub_cfg,
                joint_order_,
                sub_cfg.action_output_source_order,
                sub_cfg.action_output_target_order,
                tag + "/" + sub.name + ".action_output_order_mapping");
        }

        PolicyRunnerNode node;
        node.name = tag + "/" + sub.name;
        node.weight = std::max(0.0f, sub.weight);
        node.primary_action_indices = sub.primary_action_indices;
        if (node.primary_action_indices.empty() &&
            (!sub.primary_action_source_order.empty() || !sub.primary_action_target_order.empty()))
        {
            node.primary_action_indices = buildIndexMapFromJointOrderAliases(
                cfg,
                joint_order_,
                sub.primary_action_source_order,
                sub.primary_action_target_order,
                tag + "/" + sub.name + ".primary_action_order_mapping");
        }
        node.runner = std::make_unique<OnnxPolicyAdapter>(
            onnx_env_,
            sub_cfg.policy_path,
            sub_cfg,
            node.name);
        node.runner->init();
        group->runners.push_back(std::move(node));
    }
}

RL_controller::PolicyRunOutput RL_controller::runPolicyGroup(
    PolicyRuntimeGroup *group,
    const std::vector<float> &stacked_obs,
    const std::vector<float> &current_observation,
    const ObservationFeatureContext &feature_context,
    bool advance_time_step)
{
    if (!group || group->runners.empty())
    {
        throw std::runtime_error("runPolicyGroup: empty policy group");
    }
    if (!group->strategy)
    {
        throw std::runtime_error("runPolicyGroup: policy inference strategy is null");
    }

    std::vector<PolicyAdapterNodeView> nodes;
    nodes.reserve(group->runners.size());
    for (auto &node : group->runners)
    {
        if (!node.runner)
        {
            continue;
        }
        nodes.push_back(PolicyAdapterNodeView{node.name, node.weight, node.primary_action_indices, node.runner.get()});
    }
    if (nodes.empty())
    {
        throw std::runtime_error("runPolicyGroup: no valid policy adapters");
    }

    const PolicyExecutionRequest request{
        &stacked_obs,
        &current_observation,
        &action,
        &feature_context.named_features,
        advance_time_step,
        static_cast<uint64_t>(policy_step_counter_)};
    PolicyGroupExecutionResult strategy_output =
        group->strategy->execute(
            nodes,
            request);

    PolicyRunOutput output;
    output.action = std::move(strategy_output.action);
    output.extra_outputs = std::move(strategy_output.extra_outputs);
    return output;
}

void RL_controller::prefetchCurrentPolicyReferenceOutputs(bool advance_time_step)
{
    prefetched_policy_extra_outputs_.clear();

    auto &profile = activeModeProfile();
    const auto &cfg = profile.cfg;
    if (!cfg.enable_reference_motion)
    {
        return;
    }
    if (!profile.required_reference_features.sourceAny())
    {
        return;
    }
    if (toLowerCopy(cfg.reference_motion_source) == "file")
    {
        return;
    }
    if (profile.policy_group.runners.empty() || !profile.policy_group.runners.front().runner)
    {
        return;
    }
    if (!profile.policy_group.strategy)
    {
        throw std::runtime_error("prefetchCurrentPolicyReferenceOutputs: policy inference strategy is null");
    }

    std::vector<std::string> requested_output_names;
    auto append_requested = [&](bool enabled, const std::string &name) {
        if (!enabled || name.empty())
        {
            return;
        }
        if (std::find(requested_output_names.begin(), requested_output_names.end(), name) ==
            requested_output_names.end())
        {
            requested_output_names.push_back(name);
        }
    };
    auto append_configured_extra = [&](const std::string &name) {
        if (name.empty())
        {
            return;
        }
        if (std::find(cfg.extra_output_names.begin(), cfg.extra_output_names.end(), name) ==
            cfg.extra_output_names.end())
        {
            return;
        }
        append_requested(true, name);
    };

    append_requested(
        profile.required_reference_features.reference_motion,
        cfg.source_contract.policy_extra_outputs.reference_motion_key);
    append_requested(
        profile.required_reference_features.reference_joint_pos,
        cfg.source_contract.policy_extra_outputs.reference_joint_pos_key);
    append_requested(
        profile.required_reference_features.reference_joint_vel,
        cfg.source_contract.policy_extra_outputs.reference_joint_vel_key);
    append_requested(
        profile.required_reference_features.reference_body_pos_w ||
            profile.required_reference_features.named_body_layout,
        cfg.source_contract.policy_extra_outputs.reference_body_pos_w_key);
    append_requested(
        profile.required_reference_features.reference_body_quat_w ||
            profile.required_reference_features.named_body_layout,
        cfg.source_contract.policy_extra_outputs.reference_body_quat_w_key);
    append_configured_extra(cfg.source_contract.policy_extra_outputs.reference_body_lin_vel_w_key);
    append_configured_extra(cfg.source_contract.policy_extra_outputs.reference_body_ang_vel_w_key);
    if (requested_output_names.empty())
    {
        return;
    }

    const auto &active_cfg = activePolicyCfg();
    buildStackedObservation(obs_deque, "reference prefetch");

    std::vector<float> current_observation = obs;
    if (current_observation.size() != static_cast<size_t>(active_cfg.obs_dim))
    {
        current_observation.assign(static_cast<size_t>(active_cfg.obs_dim), 0.0f);
    }

    std::vector<PolicyAdapterNodeView> nodes;
    nodes.reserve(profile.policy_group.runners.size());
    for (auto &node : profile.policy_group.runners)
    {
        if (!node.runner)
        {
            continue;
        }
        nodes.push_back(PolicyAdapterNodeView{node.name, node.weight, node.primary_action_indices, node.runner.get()});
    }
    if (nodes.empty())
    {
        return;
    }

    const PolicyExecutionRequest request{
        &stacked_obs_buffer_,
        &current_observation,
        &action,
        &latest_observation_feature_context_.named_features,
        advance_time_step,
        static_cast<uint64_t>(policy_step_counter_)};
    const auto prefetched =
        profile.policy_group.strategy->prefetchPrimaryExtraOutputs(
            nodes,
            requested_output_names,
            request);

    const std::string prefix = profile.policy_group.runners.front().name + "/";
    for (const auto &kv : prefetched)
    {
        prefetched_policy_extra_outputs_[prefix + kv.first] = kv.second;
    }
}

void RL_controller::warmStartPolicyState(double phase_t)
{
    (void)phase_t;
    const auto &cfg = activePolicyCfg();
    const int warmup_steps = std::max(0, cfg.policy_startup_warmup_steps);
    if (warmup_steps <= 0)
    {
        return;
    }

    for (int i = 0; i < warmup_steps; ++i)
    {
        const std::vector<float> zero_obs(static_cast<size_t>(cfg.obs_dim), 0.0f);
        std::vector<float> zero_stacked(static_cast<size_t>(cfg.obs_dim * std::max(1, cfg.obs_stack_N)), 0.0f);
        ObservationFeatureContext empty_feature_context;
        PolicyRunOutput warmup_output = runPolicyGroup(
            &activePolicyGroup(),
            zero_stacked,
            zero_obs,
            empty_feature_context,
            true);

        (void)warmup_output;
        prefetched_policy_extra_outputs_.clear();
    }
    action.assign(static_cast<size_t>(cfg.action_dim), 0.0f);
    latest_policy_extra_outputs_.clear();
    prefetched_policy_extra_outputs_.clear();

    std::cout << "[RL_controller] startup warmup complete: steps=" << warmup_steps
              << ", mode=" << activeModeProfile().tag << std::endl;
}

