#include "rl_controller_internal.hpp"

using namespace rl_master::controller_internal;

void RL_controller::initReferenceMotionProvider(
    const Sim2realCfg &cfg,
    const ReferenceFeatureRequirements &required_features,
    ReferenceMotionProvider *provider,
    const std::string &tag)
{
    if (!provider)
    {
        return;
    }

    provider->clear();
    if (!cfg.enable_reference_motion)
    {
        return;
    }
    if (!required_features.sourceAny())
    {
        return;
    }

    std::string source = toLowerCopy(cfg.reference_motion_source);
    if (source == "policy_outputs")
    {
        return;
    }
    if (cfg.reference_motion_path.empty())
    {
        if (source == "file")
        {
            throw std::runtime_error(
                "[RL_controller][" + tag +
                "] reference_motion_source=file but reference_motion_path is empty.");
        }
        return;
    }

    const ReferenceMotionFieldMap field_map{
        cfg.source_contract.reference_file.reference_motion_key,
        cfg.source_contract.reference_file.reference_joint_pos_key,
        cfg.source_contract.reference_file.reference_joint_vel_key,
        cfg.source_contract.reference_file.reference_body_pos_w_key,
        cfg.source_contract.reference_file.reference_body_quat_w_key};

    if (!provider->load(
            cfg.reference_motion_path,
            cfg.reference_motion_dim,
            required_features,
            field_map,
            cfg.source_contract.reference_file.body_quat_order))
    {
        throw std::runtime_error(
            "[RL_controller][" + tag + "] failed to load reference motion file: " +
            cfg.reference_motion_path);
    }

    const auto &metadata = provider->metadata();
    std::cout << "[RL_controller][" << tag << "] reference motion loaded. frames="
              << provider->frameCount() << ", dim=" << provider->dim()
              << ", source_format=" << metadata.source_format
              << ", body_count=" << metadata.body_names.size() << std::endl;
}

int RL_controller::resolveReferenceEndAutoSwitchTotalSteps(const ModeProfile &profile) const
{
    const auto &auto_cfg = profile.cfg.auto_switch_on_reference_end;
    if (!auto_cfg.enabled)
    {
        return -1;
    }
    if (auto_cfg.total_steps > 0)
    {
        return auto_cfg.total_steps;
    }

    if (!profile.policy_group.runners.empty() &&
        profile.policy_group.runners.front().runner)
    {
        const auto *onnx_adapter =
            dynamic_cast<const OnnxPolicyAdapter *>(profile.policy_group.runners.front().runner.get());
        if (onnx_adapter)
        {
            const auto &metadata = onnx_adapter->customMetadata();
            for (const auto &key : auto_cfg.metadata_keys)
            {
                const auto it = metadata.find(key);
                if (it == metadata.end())
                {
                    continue;
                }
                int total_steps = -1;
                if (parsePositiveIntValue(it->second, &total_steps))
                {
                    return total_steps;
                }
            }
        }
    }

    if (profile.reference_motion.available())
    {
        const size_t frame_count = profile.reference_motion.frameCount();
        if (frame_count > 0 && frame_count <= static_cast<size_t>(std::numeric_limits<int>::max()))
        {
            return static_cast<int>(frame_count);
        }
    }

    return -1;
}

void RL_controller::scheduleReferenceEndAutoModeSwitch()
{
    const auto &profile = activeModeProfile();
    const auto &auto_cfg = profile.cfg.auto_switch_on_reference_end;
    if (!auto_cfg.enabled || auto_cfg.target_mode_id < 0)
    {
        return;
    }
    if (profile.resolved_reference_end_total_steps <= 0)
    {
        return;
    }
    if (pending_auto_mode_switch_target_mode_id_ >= 0)
    {
        return;
    }
    if (static_cast<int>(policy_step_counter_) < profile.resolved_reference_end_total_steps)
    {
        return;
    }

    pending_auto_mode_switch_target_mode_id_ = auto_cfg.target_mode_id;
    pending_auto_mode_switch_trigger_step_ = static_cast<uint64_t>(policy_step_counter_);
    pending_auto_mode_switch_reason_ = "reference_end";

    const std::string message =
        "schedule automatic hot switch after reference end";
    std::cout << "[RL_controller] " << message
              << ": from mode_id=" << active_mode_id_
              << " to mode_id=" << pending_auto_mode_switch_target_mode_id_
              << ", trigger_step=" << pending_auto_mode_switch_trigger_step_
              << ", resolved_total_steps=" << profile.resolved_reference_end_total_steps
              << std::endl;
    queueRuntimeWarningEvent(
        "reference_end_auto_mode_switch_scheduled",
        message,
        {
            {"from_mode_id", std::to_string(active_mode_id_)},
            {"to_mode_id", std::to_string(pending_auto_mode_switch_target_mode_id_)},
            {"trigger_step", std::to_string(pending_auto_mode_switch_trigger_step_)},
            {"resolved_total_steps", std::to_string(profile.resolved_reference_end_total_steps)},
        });
}

bool RL_controller::applyPendingAutoModeSwitch(double phase_t)
{
    if (pending_auto_mode_switch_target_mode_id_ < 0)
    {
        return false;
    }

    const int target_mode_id = pending_auto_mode_switch_target_mode_id_;
    const uint64_t trigger_step = pending_auto_mode_switch_trigger_step_;
    const std::string reason = pending_auto_mode_switch_reason_;
    pending_auto_mode_switch_target_mode_id_ = -1;
    pending_auto_mode_switch_trigger_step_ = 0;
    pending_auto_mode_switch_reason_.clear();

    if (!isKnownMode(target_mode_id))
    {
        const std::string message =
            "drop automatic hot switch because target mode is unknown";
        std::cerr << "[RL_controller] " << message
                  << ": target_mode_id=" << target_mode_id << std::endl;
        queueRuntimeWarningEvent(
            "reference_end_auto_mode_switch_ignored",
            message,
            {
                {"target_mode_id", std::to_string(target_mode_id)},
                {"trigger_step", std::to_string(trigger_step)},
                {"reason", reason},
            });
        return false;
    }
    if (target_mode_id == active_mode_id_)
    {
        return false;
    }

    refreshPolicyMode(target_mode_id, false);
    handlePolicySwitch();
    deploy_state_machine_.forceLocomotionMode(target_mode_id);
    phase_origin_t_ = phase_t;
    phase_origin_initialized_ = true;
    phase_reset_pending_ = false;
    running_start_reference_observation_seed_pending_ =
        activePolicyCfg().seed_running_start_observation_from_reference;

    const std::string message =
        "apply automatic hot switch after reference end";
    std::cout << "[RL_controller] " << message
              << ": target_mode_id=" << target_mode_id
              << ", trigger_step=" << trigger_step
              << std::endl;
    queueRuntimeWarningEvent(
        "reference_end_auto_mode_switch_applied",
        message,
        {
            {"target_mode_id", std::to_string(target_mode_id)},
            {"trigger_step", std::to_string(trigger_step)},
            {"reason", reason},
        });
    return true;
}

ObservationFeatureContext RL_controller::buildObservationFeatureContext(const Sim2realCfg &cfg, double phase_t)
{
    ObservationFeatureContext feature_context;
    auto &profile = activeModeProfile();
    const ReferenceFeatureRequirements &required_features = profile.required_reference_features;
    std::string source = toLowerCopy(cfg.reference_motion_source);

    const ObservationFeatureContract reference_joint_contract{
        joint_order_,
        "joint_vector",
        "joint_space"};
    const ObservationFeatureContract reference_body_quat_contract{
        {"x", "y", "z", "w"},
        cfg.observation_canonical_contract.quat_representation,
        cfg.observation_canonical_contract.body_quat_frame};

    auto external = external_observation_provider_.collect(cfg.external_observations);
    for (auto &kv : external)
    {
        feature_context.named_features.emplace(std::move(kv.first), std::move(kv.second));
    }

    const bool enable_reference = cfg.enable_reference_motion && required_features.sourceAny();
    const bool use_file_source = enable_reference && source != "policy_outputs";
    const bool use_policy_source = enable_reference && source != "file";
    const bool need_named_body_layout = required_features.named_body_layout;
    const int reference_motion_dim = cfg.reference_motion_dim > 0 ? cfg.reference_motion_dim : activeReferenceMotionProvider().dim();
    std::vector<std::string> body_names = effectiveReferenceBodyNames(cfg, &activeReferenceMotionProvider());
    std::string anchor_body = effectiveReferenceAnchorBody(cfg, &activeReferenceMotionProvider());

    if (use_file_source && activeReferenceMotionProvider().available())
    {
        const auto &provider = activeReferenceMotionProvider();
        const ReferenceMotionFrame sampled_frame =
            (cfg.reference_motion_sampling == "step")
                ? provider.sampleFrameByStep(
                      policy_step_counter_ + static_cast<size_t>(std::max(0, cfg.reference_motion_step_offset)),
                      reference_motion_dim)
                : provider.sampleFrameByPhase(phase_t, cfg.cycle_time, reference_motion_dim);

        if (!sampled_frame.reference_motion.empty())
        {
            setFeatureIfNonEmpty(
                &feature_context,
                "reference_motion",
                reference_motion_dim > 0 ? fitDim(sampled_frame.reference_motion, static_cast<size_t>(reference_motion_dim))
                                         : sampled_frame.reference_motion);
        }
        setFeatureIfNonEmptyWithContract(
            &feature_context,
            "reference_joint_pos",
            remapJointVectorToCanonical(
                sampled_frame.joint_pos,
                cfg.reference_joint_order,
                joint_order_),
            reference_joint_contract);
        setFeatureIfNonEmptyWithContract(
            &feature_context,
            "reference_joint_vel",
            remapJointVectorToCanonical(
                sampled_frame.joint_vel,
                cfg.reference_joint_order,
                joint_order_),
            reference_joint_contract);
        setFeatureIfNonEmptyWithContract(
            &feature_context,
            "reference_body_pos_w",
            sampled_frame.body_pos_w,
            ObservationFeatureContract{body_names, "vec3_array", "world"});
        setFeatureIfNonEmptyWithContract(
            &feature_context,
            "reference_body_quat_w",
            sampled_frame.body_quat_w,
            reference_body_quat_contract);
    }

    if (use_policy_source)
    {
        const std::string preferred_prefix = profile.tag + "/main/";
        if (const auto *reference_motion = findPolicyOutputByName(
                prefetched_policy_extra_outputs_,
                latest_policy_extra_outputs_,
                preferred_prefix,
                cfg.source_contract.policy_extra_outputs.reference_motion_key))
        {
            setFeatureIfNonEmpty(
                &feature_context,
                "reference_motion",
                reference_motion_dim > 0 ? fitDim(*reference_motion, static_cast<size_t>(reference_motion_dim))
                                         : *reference_motion);
        }
        if (const auto *joint_pos = findPolicyOutputByName(
                prefetched_policy_extra_outputs_,
                latest_policy_extra_outputs_,
                preferred_prefix,
                cfg.source_contract.policy_extra_outputs.reference_joint_pos_key))
        {
            const bool preserve_policy_reference_order =
                cfg.source_contract.policy_extra_outputs.preserve_reference_joint_order;
            const ObservationFeatureContract policy_reference_joint_contract{
                preserve_policy_reference_order ? cfg.reference_joint_order : joint_order_,
                "joint_vector",
                "joint_space"};
            setFeatureIfNonEmptyWithContract(
                &feature_context,
                "reference_joint_pos",
                preserve_policy_reference_order
                    ? *joint_pos
                    : remapJointVectorToCanonical(
                          *joint_pos,
                          cfg.reference_joint_order,
                          joint_order_),
                policy_reference_joint_contract);
        }
        if (const auto *joint_vel = findPolicyOutputByName(
                prefetched_policy_extra_outputs_,
                latest_policy_extra_outputs_,
                preferred_prefix,
                cfg.source_contract.policy_extra_outputs.reference_joint_vel_key))
        {
            const bool preserve_policy_reference_order =
                cfg.source_contract.policy_extra_outputs.preserve_reference_joint_order;
            const ObservationFeatureContract policy_reference_joint_contract{
                preserve_policy_reference_order ? cfg.reference_joint_order : joint_order_,
                "joint_vector",
                "joint_space"};
            setFeatureIfNonEmptyWithContract(
                &feature_context,
                "reference_joint_vel",
                preserve_policy_reference_order
                    ? *joint_vel
                    : remapJointVectorToCanonical(
                          *joint_vel,
                          cfg.reference_joint_order,
                          joint_order_),
                policy_reference_joint_contract);
        }
        if (const auto *body_pos_w = findPolicyOutputByName(
                prefetched_policy_extra_outputs_,
                latest_policy_extra_outputs_,
                preferred_prefix,
                cfg.source_contract.policy_extra_outputs.reference_body_pos_w_key))
        {
            setFeatureIfNonEmptyWithContract(
                &feature_context,
                "reference_body_pos_w",
                *body_pos_w,
                ObservationFeatureContract{body_names, "vec3_array", "world"});
        }
        if (const auto *body_quat_w = findPolicyOutputByName(
                prefetched_policy_extra_outputs_,
                latest_policy_extra_outputs_,
                preferred_prefix,
                cfg.source_contract.policy_extra_outputs.reference_body_quat_w_key))
        {
            const std::vector<float> quat_xyzw = convertQuatVectorToCanonical(
                *body_quat_w,
                cfg.source_contract.policy_extra_outputs.body_quat_order,
                cfg.observation_canonical_contract.quat_order);
            setFeatureIfNonEmptyWithContract(
                &feature_context,
                "reference_body_quat_w",
                quat_xyzw,
                reference_body_quat_contract);
        }
        if (const auto *body_lin_vel_w = findPolicyOutputByName(
                prefetched_policy_extra_outputs_,
                latest_policy_extra_outputs_,
                preferred_prefix,
                cfg.source_contract.policy_extra_outputs.reference_body_lin_vel_w_key))
        {
            setFeatureIfNonEmptyWithContract(
                &feature_context,
                "reference_body_lin_vel_w",
                *body_lin_vel_w,
                ObservationFeatureContract{body_names, "vec3_array", "world"});
        }
        if (const auto *body_ang_vel_w = findPolicyOutputByName(
                prefetched_policy_extra_outputs_,
                latest_policy_extra_outputs_,
                preferred_prefix,
                cfg.source_contract.policy_extra_outputs.reference_body_ang_vel_w_key))
        {
            setFeatureIfNonEmptyWithContract(
                &feature_context,
                "reference_body_ang_vel_w",
                *body_ang_vel_w,
                ObservationFeatureContract{body_names, "vec3_array", "world"});
        }
    }

    const auto *reference_body_pos_w = findNamedFeature(feature_context.named_features, "reference_body_pos_w");
    const auto *reference_body_quat_w = findNamedFeature(feature_context.named_features, "reference_body_quat_w");
    if (need_named_body_layout &&
        reference_body_pos_w && reference_body_quat_w &&
        reference_body_pos_w->size() % 3 == 0 && reference_body_quat_w->size() % 4 == 0)
    {
        const size_t body_count = std::min(reference_body_pos_w->size() / 3, reference_body_quat_w->size() / 4);
        if (body_count == body_names.size() &&
            robot->base_pos_w.size() >= 3 &&
            robot->base_quat.size() >= 4 &&
            profile.pinocchio_motion_features)
        {
            std::vector<float> motion_anchor_pos_b;
            std::vector<float> motion_anchor_ori_b;
            std::vector<float> motion_body_pos_b;
            std::vector<float> motion_body_ori_b;
            if (profile.pinocchio_motion_features->buildMotionLocalFeatures(
                    *robot,
                    body_names,
                    anchor_body,
                    cfg.motion_reference_alignment,
                    *reference_body_pos_w,
                    *reference_body_quat_w,
                    &motion_anchor_pos_b,
                    &motion_anchor_ori_b,
                    &motion_body_pos_b,
                    &motion_body_ori_b))
            {
                setFeatureIfNonEmpty(&feature_context, "motion_anchor_pos_b", motion_anchor_pos_b);
                setFeatureIfNonEmpty(&feature_context, "motion_ref_pos_b", motion_anchor_pos_b);
                setFeatureIfNonEmptyWithContract(
                    &feature_context,
                    "motion_anchor_ori_b",
                    motion_anchor_ori_b,
                    ObservationFeatureContract{{}, cfg.observation_canonical_contract.body_orientation_representation, "body_local"});
                setFeatureIfNonEmptyWithContract(
                    &feature_context,
                    "motion_ref_ori_b",
                    motion_anchor_ori_b,
                    ObservationFeatureContract{{}, cfg.observation_canonical_contract.body_orientation_representation, "body_local"});
                setFeatureIfNonEmpty(&feature_context, "motion_body_pos_b", motion_body_pos_b);
                setFeatureIfNonEmptyWithContract(
                    &feature_context,
                    "motion_body_ori_b",
                    motion_body_ori_b,
                    ObservationFeatureContract{{}, cfg.observation_canonical_contract.body_orientation_representation, "body_local"});
            }
        }
    }

    if (need_named_body_layout &&
        profile.pinocchio_motion_features)
    {
        const size_t body_count = body_names.size();
        if (body_count > 0)
        {
            std::vector<float> robot_body_pos_b;
            std::vector<float> robot_body_ori_b;
            if (profile.pinocchio_motion_features->buildRobotBodyLocalFeatures(
                    *robot,
                    body_names,
                    anchor_body,
                    &robot_body_pos_b,
                    &robot_body_ori_b))
            {
                setFeatureIfNonEmpty(&feature_context, "robot_body_pos", robot_body_pos_b);
                setFeatureIfNonEmptyWithContract(
                    &feature_context,
                    "robot_body_ori",
                    robot_body_ori_b,
                    ObservationFeatureContract{{}, cfg.observation_canonical_contract.body_orientation_representation, "body_local"});
            }
        }
    }

    injectSonicReferenceFeatures(cfg, &feature_context);

    const std::vector<ComputedFeatureCfg> computed_features =
        mergedComputedFeatures(profile.observation_manifest, cfg);
    if (!computed_features.empty())
    {
        const std::vector<int> &obs_indices = currentObsIndexMap();
        const size_t dof_count = obs_indices.size();
        auto applyPartShape = [&](std::vector<float> values, const ComputedFeaturePartCfg &part) {
            if (!part.indices.empty())
            {
                values = gatherByIndicesOrZeros(values, part.indices);
            }
            else if (!part.source_order.empty() || !part.target_order.empty())
            {
                values = gatherByIndicesOrZeros(
                    values,
                    buildIndexMapFromJointOrderAliases(
                        cfg,
                        joint_order_,
                        part.source_order,
                        part.target_order,
                        "computed feature part '" + part.source + "'"));
            }
            if (part.dim > 0)
            {
                values = fitDim(values, static_cast<size_t>(part.dim));
            }
            return values;
        };
        auto currentJointPosRel = [&]() {
            std::vector<float> values;
            values.reserve(dof_count);
            for (const int robot_idx : obs_indices)
            {
                const bool valid = robot_idx >= 0 &&
                                   static_cast<size_t>(robot_idx) < robot->joint_q.size() &&
                                   static_cast<size_t>(robot_idx) < robot->default_angle.size();
                values.push_back(
                    valid ? (robot->joint_q[static_cast<size_t>(robot_idx)] -
                             robot->default_angle[static_cast<size_t>(robot_idx)]) *
                                cfg.scales.dof_pos
                          : 0.0f);
            }
            return values;
        };
        auto currentJointVel = [&]() {
            std::vector<float> values;
            values.reserve(dof_count);
            for (const int robot_idx : obs_indices)
            {
                values.push_back(
                    (robot_idx >= 0 && static_cast<size_t>(robot_idx) < robot->joint_dq.size())
                        ? robot->joint_dq[static_cast<size_t>(robot_idx)] * cfg.scales.dof_vel
                        : 0.0f);
            }
            return values;
        };
        auto baseAngVel = [&]() {
            std::vector<float> values(3, 0.0f);
            for (size_t i = 0; i < std::min<size_t>(3, robot->base_ang_vel.size()); ++i)
            {
                values[i] = robot->base_ang_vel[i] * cfg.scales.ang_vel;
            }
            return values;
        };
        auto referenceJointPos = [&]() {
            const auto it = feature_context.named_features.find("reference_joint_pos");
            return it != feature_context.named_features.end()
                       ? fitDim(it->second, dof_count)
                       : gatherByIndicesOrZeros(robot->joint_q, obs_indices);
        };
        auto referenceJointVel = [&]() {
            const auto it = feature_context.named_features.find("reference_joint_vel");
            return it != feature_context.named_features.end()
                       ? fitDim(it->second, dof_count)
                       : gatherByIndicesOrZeros(robot->joint_dq, obs_indices);
        };
        auto currentAnchorQuatXyzw = [&]() {
            if (cfg.reference_anchor_current_source == "fk_onnx" &&
                profile.reference_anchor_fk_session)
            {
                try
                {
                    std::vector<float> joint_angles;
                    joint_angles.reserve(cfg.reference_anchor_fk_joint_indices.size());
                    for (const int joint_index : cfg.reference_anchor_fk_joint_indices)
                    {
                        joint_angles.push_back(
                            (joint_index >= 0 && static_cast<size_t>(joint_index) < robot->joint_q.size())
                                ? robot->joint_q[static_cast<size_t>(joint_index)]
                                : 0.0f);
                    }
                    std::vector<float> base_pos = fitDim(cfg.reference_anchor_fk_base_pos, 3);
                    std::vector<float> base_quat_wxyz(4, 0.0f);
                    if (robot->base_quat.size() >= 4)
                    {
                        base_quat_wxyz[0] = robot->base_quat[3];
                        base_quat_wxyz[1] = robot->base_quat[0];
                        base_quat_wxyz[2] = robot->base_quat[1];
                        base_quat_wxyz[3] = robot->base_quat[2];
                    }
                    else
                    {
                        base_quat_wxyz[0] = 1.0f;
                    }

                    Ort::MemoryInfo memory_info =
                        Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault);
                    std::array<int64_t, 2> joint_shape{
                        1,
                        static_cast<int64_t>(joint_angles.size())};
                    std::array<int64_t, 2> vec3_shape{1, 3};
                    std::array<int64_t, 2> quat_shape{1, 4};
                    std::array<Ort::Value, 3> input_tensors{
                        Ort::Value::CreateTensor<float>(
                            memory_info,
                            joint_angles.data(),
                            joint_angles.size(),
                            joint_shape.data(),
                            joint_shape.size()),
                        Ort::Value::CreateTensor<float>(
                            memory_info,
                            base_pos.data(),
                            base_pos.size(),
                            vec3_shape.data(),
                            vec3_shape.size()),
                        Ort::Value::CreateTensor<float>(
                            memory_info,
                            base_quat_wxyz.data(),
                            base_quat_wxyz.size(),
                            quat_shape.data(),
                            quat_shape.size())};
                    std::array<const char *, 3> input_names{
                        cfg.reference_anchor_fk_joint_angles_input_name.c_str(),
                        cfg.reference_anchor_fk_base_pos_input_name.c_str(),
                        cfg.reference_anchor_fk_base_quat_input_name.c_str()};
                    std::array<const char *, 1> output_names{
                        cfg.reference_anchor_fk_output_quat_name.c_str()};
                    Ort::RunOptions run_options;
                    std::vector<Ort::Value> outputs =
                        profile.reference_anchor_fk_session->Run(
                            run_options,
                            input_names.data(),
                            input_tensors.data(),
                            input_tensors.size(),
                            output_names.data(),
                            output_names.size());
                    if (!outputs.empty())
                    {
                        Ort::TensorTypeAndShapeInfo shape_info =
                            outputs.front().GetTensorTypeAndShapeInfo();
                        const size_t value_count = shape_info.GetElementCount();
                        const float *data = outputs.front().GetTensorData<float>();
                        if (data && value_count >= 4)
                        {
                            if (cfg.reference_anchor_fk_output_quat_order == "xyzw")
                            {
                                return std::vector<float>{data[0], data[1], data[2], data[3]};
                            }
                            return std::vector<float>{data[1], data[2], data[3], data[0]};
                        }
                    }
                }
                catch (const std::exception &e)
                {
                    std::cerr << "[RL_controller][" << profile.tag
                              << "] reference anchor FK failed, falling back to base quat: "
                              << e.what() << std::endl;
                }
            }
            return fitDim(robot->base_quat, 4);
        };
        auto referenceAnchorOri6d = [&](size_t body_quat_index) {
            const auto anchor_ori_it = feature_context.named_features.find("motion_anchor_ori_b");
            if (anchor_ori_it != feature_context.named_features.end())
            {
                return fitDim(anchor_ori_it->second, 6);
            }
            const auto body_quat_it = feature_context.named_features.find("reference_body_quat_w");
            if (body_quat_it != feature_context.named_features.end())
            {
                const std::vector<float> current_anchor_quat = currentAnchorQuatXyzw();
                if (cfg.motion_reference_alignment == "startup_anchor_pos_yaw")
                {
                    auto &alignment = profile.reference_anchor_startup_yaw_alignment[body_quat_index];
                    if (!alignment.initialized)
                    {
                        constexpr size_t kQuatDim = 4;
                        const size_t ref_offset = body_quat_index * kQuatDim;
                        if (body_quat_it->second.size() >= ref_offset + kQuatDim &&
                            current_anchor_quat.size() >= kQuatDim)
                        {
                            const std::array<float, 4> current_anchor_quat_xyzw = normalizedQuatXyzw({
                                current_anchor_quat[0],
                                current_anchor_quat[1],
                                current_anchor_quat[2],
                                current_anchor_quat[3],
                            });
                            const std::array<float, 4> initial_reference_quat_xyzw = normalizedQuatXyzw({
                                body_quat_it->second[ref_offset + 0],
                                body_quat_it->second[ref_offset + 1],
                                body_quat_it->second[ref_offset + 2],
                                body_quat_it->second[ref_offset + 3],
                            });
                            const float yaw_delta =
                                yawFromQuatXyzw(current_anchor_quat_xyzw) -
                                yawFromQuatXyzw(initial_reference_quat_xyzw);
                            alignment.reference_yaw_transform_xyzw = yawQuatXyzw(yaw_delta);
                            alignment.initialized = true;
                        }
                    }
                    if (alignment.initialized)
                    {
                        return fitDim(
                            referenceAnchorOri6dFromBodyQuatWithReferenceYawTransform(
                                body_quat_it->second,
                                current_anchor_quat,
                                body_quat_index,
                                alignment.reference_yaw_transform_xyzw),
                            6);
                    }
                }
                return fitDim(
                    referenceAnchorOri6dFromBodyQuat(
                        body_quat_it->second,
                        current_anchor_quat,
                        body_quat_index),
                    6);
            }
            return std::vector<float>{1.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f};
        };
        auto policyOutput = [&](const ComputedFeaturePartCfg &part) {
            const std::string node = part.policy_node.empty() ? "main" : part.policy_node;
            const std::string output_name = part.output_name.empty() ? "action" : part.output_name;
            const std::string preferred_prefix = profile.tag + "/" + node + "/";
            if (const auto *output = findExtraOutputByName(
                    latest_policy_extra_outputs_,
                    preferred_prefix,
                    output_name))
            {
                return *output;
            }
            const size_t fallback_dim =
                part.dim > 0 ? static_cast<size_t>(part.dim) : static_cast<size_t>(std::max(0, cfg.action_dim));
            return std::vector<float>(fallback_dim, 0.0f);
        };
        auto namedFeature = [&](const ComputedFeaturePartCfg &part) {
            const auto it = feature_context.named_features.find(part.feature_name);
            if (it != feature_context.named_features.end())
            {
                return it->second;
            }
            const size_t fallback_dim = part.dim > 0 ? static_cast<size_t>(part.dim) : 0;
            return std::vector<float>(fallback_dim, 0.0f);
        };
        auto resolvePart = [&](const ComputedFeaturePartCfg &part) {
            std::vector<float> values;
            if (part.source == "joint_pos_rel")
            {
                values = currentJointPosRel();
            }
            else if (part.source == "joint_vel")
            {
                values = currentJointVel();
            }
            else if (part.source == "base_ang_vel")
            {
                values = baseAngVel();
            }
            else if (part.source == "last_action")
            {
                values = fitDim(action, dof_count);
            }
            else if (part.source == "policy_output")
            {
                values = policyOutput(part);
            }
            else if (part.source == "reference_joint_pos")
            {
                values = referenceJointPos();
            }
            else if (part.source == "reference_joint_vel")
            {
                values = referenceJointVel();
            }
            else if (part.source == "reference_anchor_ori6d")
            {
                values = referenceAnchorOri6d(static_cast<size_t>(part.body_quat_index));
            }
            else if (part.source == "feature")
            {
                values = namedFeature(part);
            }
            return applyPartShape(std::move(values), part);
        };

        for (const auto &computed_feature : computed_features)
        {
            if (computed_feature.op != "concat")
            {
                continue;
            }
            std::vector<std::vector<float>> parts;
            parts.reserve(computed_feature.parts.size());
            for (const auto &part : computed_feature.parts)
            {
                parts.push_back(resolvePart(part));
            }
            size_t total_dim = 0;
            for (const auto &part_values : parts)
            {
                total_dim += part_values.size();
            }
            std::vector<float> values;
            values.reserve(total_dim);
            for (const auto &part_values : parts)
            {
                values.insert(values.end(), part_values.begin(), part_values.end());
            }
            setFeatureIfNonEmpty(&feature_context, computed_feature.name, values);
        }
    }

    return feature_context;
}

