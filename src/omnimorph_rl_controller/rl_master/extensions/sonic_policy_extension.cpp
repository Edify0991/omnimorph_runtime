#include "rl_controller_internal.hpp"

using namespace rl_master::controller_internal;

void RL_controller::injectSonicReferenceFeatures(
    const Sim2realCfg &cfg,
    ObservationFeatureContext *feature_context) const
{
    if (!feature_context || toLowerCopy(cfg.policy_family) != "sonic_tracker")
    {
        return;
    }
    if (!cfg.enable_reference_motion || !activeReferenceMotionProvider().available())
    {
        return;
    }
    if (!robot)
    {
        return;
    }

    const std::vector<int> lower_body_indices(
        kSonicLowerBodyIsaaclabIndices.begin(),
        kSonicLowerBodyIsaaclabIndices.end());
    const std::vector<int> wrist_indices(
        kSonicWristIsaaclabIndices.begin(),
        kSonicWristIsaaclabIndices.end());

    std::vector<float> motion_joint_positions_10frame_step5;
    std::vector<float> motion_joint_velocities_10frame_step5;
    std::vector<float> motion_anchor_orientation_10frame_step5;
    std::vector<float> motion_joint_positions_lowerbody_10frame_step5;
    std::vector<float> motion_joint_velocities_lowerbody_10frame_step5;
    std::vector<float> motion_root_z_position_10frame_step5;

    motion_joint_positions_10frame_step5.reserve(static_cast<size_t>(kSonicFutureFrames) * kSonicJointDim);
    motion_joint_velocities_10frame_step5.reserve(static_cast<size_t>(kSonicFutureFrames) * kSonicJointDim);
    motion_anchor_orientation_10frame_step5.reserve(static_cast<size_t>(kSonicFutureFrames) * 6);
    motion_joint_positions_lowerbody_10frame_step5.reserve(static_cast<size_t>(kSonicFutureFrames) * lower_body_indices.size());
    motion_joint_velocities_lowerbody_10frame_step5.reserve(static_cast<size_t>(kSonicFutureFrames) * lower_body_indices.size());
    motion_root_z_position_10frame_step5.reserve(static_cast<size_t>(kSonicFutureFrames));

    for (int frame_idx = 0; frame_idx < kSonicFutureFrames; ++frame_idx)
    {
        const size_t step_index =
            policy_step_counter_ +
            static_cast<size_t>(std::max(0, cfg.reference_motion_step_offset)) +
            static_cast<size_t>(frame_idx * kSonicFutureStep);
        const ReferenceMotionFrame sampled =
            activeReferenceMotionProvider().sampleFrameByStep(step_index, cfg.reference_motion_dim);

        const std::vector<float> joint_pos = fitDim(sampled.joint_pos, kSonicJointDim);
        const std::vector<float> joint_vel = fitDim(sampled.joint_vel, kSonicJointDim);
        motion_joint_positions_10frame_step5.insert(
            motion_joint_positions_10frame_step5.end(),
            joint_pos.begin(),
            joint_pos.end());
        motion_joint_velocities_10frame_step5.insert(
            motion_joint_velocities_10frame_step5.end(),
            joint_vel.begin(),
            joint_vel.end());

        const std::vector<float> lower_joint_pos = selectIndices(joint_pos, lower_body_indices);
        const std::vector<float> lower_joint_vel = selectIndices(joint_vel, lower_body_indices);
        motion_joint_positions_lowerbody_10frame_step5.insert(
            motion_joint_positions_lowerbody_10frame_step5.end(),
            lower_joint_pos.begin(),
            lower_joint_pos.end());
        motion_joint_velocities_lowerbody_10frame_step5.insert(
            motion_joint_velocities_lowerbody_10frame_step5.end(),
            lower_joint_vel.begin(),
            lower_joint_vel.end());

        const std::vector<float> anchor_ori =
            referenceAnchorOri6dFromBodyQuat(sampled.body_quat_w, robot->base_quat, 0);
        motion_anchor_orientation_10frame_step5.insert(
            motion_anchor_orientation_10frame_step5.end(),
            anchor_ori.begin(),
            anchor_ori.end());

        const float root_z =
            sampled.body_pos_w.size() >= 3 ? sampled.body_pos_w[2] : 0.0f;
        motion_root_z_position_10frame_step5.push_back(root_z);
    }

    const ReferenceMotionFrame current_sampled =
        activeReferenceMotionProvider().sampleFrameByStep(
            policy_step_counter_ + static_cast<size_t>(std::max(0, cfg.reference_motion_step_offset)),
            cfg.reference_motion_dim);
    const std::vector<float> current_joint_pos = fitDim(current_sampled.joint_pos, kSonicJointDim);
    const std::vector<float> current_joint_vel = fitDim(current_sampled.joint_vel, kSonicJointDim);

    feature_context->named_features["motion_joint_positions_10frame_step5"] = std::move(motion_joint_positions_10frame_step5);
    feature_context->named_features["motion_joint_velocities_10frame_step5"] = std::move(motion_joint_velocities_10frame_step5);
    feature_context->named_features["motion_anchor_orientation_10frame_step5"] = std::move(motion_anchor_orientation_10frame_step5);
    feature_context->named_features["motion_joint_positions_lowerbody_10frame_step5"] = std::move(motion_joint_positions_lowerbody_10frame_step5);
    feature_context->named_features["motion_joint_velocities_lowerbody_10frame_step5"] = std::move(motion_joint_velocities_lowerbody_10frame_step5);
    feature_context->named_features["motion_root_z_position_10frame_step5"] = std::move(motion_root_z_position_10frame_step5);
    feature_context->named_features["motion_root_z_position"] = {
        current_sampled.body_pos_w.size() >= 3 ? current_sampled.body_pos_w[2] : 0.0f};
    feature_context->named_features["motion_anchor_orientation"] =
        referenceAnchorOri6dFromBodyQuat(current_sampled.body_quat_w, robot->base_quat, 0);
    feature_context->named_features["motion_joint_positions_wrists_10frame_step1"] =
        std::vector<float>(static_cast<size_t>(kSonicFutureFrames) * wrist_indices.size(), 0.0f);

    for (int frame_idx = 0; frame_idx < kSonicFutureFrames; ++frame_idx)
    {
        const size_t step_index =
            policy_step_counter_ +
            static_cast<size_t>(std::max(0, cfg.reference_motion_step_offset)) +
            static_cast<size_t>(frame_idx);
        const ReferenceMotionFrame sampled =
            activeReferenceMotionProvider().sampleFrameByStep(step_index, cfg.reference_motion_dim);
        const std::vector<float> joint_pos = fitDim(sampled.joint_pos, kSonicJointDim);
        const std::vector<float> wrist_joint_pos = selectIndices(joint_pos, wrist_indices);
        const size_t offset = static_cast<size_t>(frame_idx) * wrist_indices.size();
        std::copy(
            wrist_joint_pos.begin(),
            wrist_joint_pos.end(),
            feature_context->named_features["motion_joint_positions_wrists_10frame_step1"].begin() +
                static_cast<std::ptrdiff_t>(offset));
    }

    feature_context->named_features["encoder_mode_4"] = {0.0f, 0.0f, 0.0f, 0.0f};
    feature_context->named_features["vr_3point_local_target"] = std::vector<float>(9, 0.0f);
    feature_context->named_features["vr_3point_local_orn_target"] = std::vector<float>(12, 0.0f);
    feature_context->named_features["smpl_joints_10frame_step1"] = std::vector<float>(720, 0.0f);
    feature_context->named_features["smpl_anchor_orientation_10frame_step1"] = std::vector<float>(60, 0.0f);
}

RL_controller::PolicyRunnerNode *RL_controller::findPolicyRunnerBySuffix(
    PolicyRuntimeGroup *group,
    const std::string &suffix)
{
    if (!group || suffix.empty())
    {
        return nullptr;
    }
    for (auto &node : group->runners)
    {
        if (!node.runner)
        {
            continue;
        }
        if (node.name == suffix)
        {
            return &node;
        }
        if (node.name.size() >= suffix.size() &&
            node.name.compare(node.name.size() - suffix.size(), suffix.size(), suffix) == 0)
        {
            return &node;
        }
    }
    return nullptr;
}

bool RL_controller::runSonicEncoder(
    ObservationFeatureContext *feature_context,
    bool advance_time_step)
{
    if (!feature_context)
    {
        return false;
    }

    auto &group = activePolicyGroup();
    PolicyRunnerNode *encoder_runner = findPolicyRunnerBySuffix(&group, "/encoder");
    if (!encoder_runner || !encoder_runner->runner)
    {
        return false;
    }

    const PolicyExecutionRequest request{
        &stacked_obs_buffer_,
        &obs,
        &action,
        &feature_context->named_features,
        advance_time_step,
        static_cast<uint64_t>(policy_step_counter_)};
    PolicyInferenceResult encoder_result = encoder_runner->runner->infer(request);
    if (encoder_result.action.size() != kSonicTokenDim)
    {
        throw std::runtime_error(
            "SONIC encoder output dim mismatch: expected " +
            std::to_string(kSonicTokenDim) +
            ", got " + std::to_string(encoder_result.action.size()));
    }
    feature_context->named_features["token_state"] =
        fitDim(encoder_result.action, kSonicTokenDim);

    latest_policy_extra_outputs_.clear();
    latest_policy_extra_outputs_[encoder_runner->name + "/action"] = encoder_result.action;
    for (auto &kv : encoder_result.extra_outputs)
    {
        latest_policy_extra_outputs_[encoder_runner->name + "/" + kv.first] = std::move(kv.second);
    }
    return true;
}

