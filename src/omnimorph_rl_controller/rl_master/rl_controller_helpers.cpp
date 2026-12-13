#include "rl_controller_internal.hpp"

namespace rl_master::controller_internal
{

std::string toLowerCopy(std::string text)
{
    std::transform(text.begin(), text.end(), text.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return text;
}

std::vector<float> fitDim(const std::vector<float> &values, size_t dim)
{
    std::vector<float> out(dim, 0.0f);
    const size_t copy_n = std::min(values.size(), dim);
    std::copy(values.begin(), values.begin() + static_cast<std::ptrdiff_t>(copy_n), out.begin());
    return out;
}

std::vector<std::string> jointOrderByAlias(
    const Sim2realCfg &cfg,
    const std::vector<std::string> &robot_global_joint_order,
    const std::string &alias,
    const std::string &label)
{
    const std::string normalized = toLowerCopy(alias);
    if (normalized.empty())
    {
        return {};
    }
    if (normalized == "robot_global_joint_order" || normalized == "global_joint_order")
    {
        return robot_global_joint_order;
    }
    if (normalized == "action_joint_order" || normalized == "action_order")
    {
        return cfg.action_joint_order;
    }
    if (normalized == "obs_joint_order" || normalized == "observation_joint_order" || normalized == "observation_order")
    {
        return cfg.obs_joint_order;
    }
    if (normalized == "reference_joint_order" || normalized == "reference_order")
    {
        return cfg.reference_joint_order;
    }
    throw std::runtime_error(label + " unknown joint order alias: " + alias);
}

std::vector<int> buildIndexMapFromJointOrders(
    const std::vector<std::string> &source_order,
    const std::vector<std::string> &target_order,
    const std::string &label)
{
    if (source_order.empty() || target_order.empty())
    {
        return {};
    }

    std::unordered_map<std::string, int> source_index;
    source_index.reserve(source_order.size());
    for (size_t i = 0; i < source_order.size(); ++i)
    {
        if (!source_index.emplace(source_order[i], static_cast<int>(i)).second)
        {
            throw std::runtime_error(label + " source_order contains duplicate joint: " + source_order[i]);
        }
    }

    std::vector<int> indices;
    indices.reserve(target_order.size());
    for (const std::string &joint_name : target_order)
    {
        const auto it = source_index.find(joint_name);
        if (it == source_index.end())
        {
            throw std::runtime_error(label + " target joint is missing from source_order: " + joint_name);
        }
        indices.push_back(it->second);
    }
    return indices;
}

std::vector<int> buildIndexMapFromJointOrderAliases(
    const Sim2realCfg &cfg,
    const std::vector<std::string> &robot_global_joint_order,
    const std::string &source_order_alias,
    const std::string &target_order_alias,
    const std::string &label)
{
    if (source_order_alias.empty() && target_order_alias.empty())
    {
        return {};
    }
    if (source_order_alias.empty() || target_order_alias.empty())
    {
        throw std::runtime_error(label + " requires both source_order and target_order");
    }
    return buildIndexMapFromJointOrders(
        jointOrderByAlias(cfg, robot_global_joint_order, source_order_alias, label + ".source_order"),
        jointOrderByAlias(cfg, robot_global_joint_order, target_order_alias, label + ".target_order"),
        label);
}

bool parsePositiveIntValue(const std::string &text, int *out)
{
    if (!out)
    {
        return false;
    }
    const auto first = text.find_first_not_of(" \t\r\n");
    if (first == std::string::npos)
    {
        return false;
    }
    const auto last = text.find_last_not_of(" \t\r\n");
    const std::string trimmed = text.substr(first, last - first + 1);
    try
    {
        size_t parsed_count = 0;
        const int value = std::stoi(trimmed, &parsed_count, 10);
        if (parsed_count != trimmed.size())
        {
            return false;
        }
        if (value <= 0)
        {
            return false;
        }
        *out = value;
        return true;
    }
    catch (const std::exception &)
    {
        return false;
    }
}

float applyDcMotorTorqueSpeedClip(
    float effort,
    float joint_vel,
    float saturation_effort,
    float effort_limit,
    float velocity_limit)
{
    if (saturation_effort <= 0.0f || effort_limit <= 0.0f || velocity_limit <= 0.0f)
    {
        return effort;
    }

    const float vel_at_effort_limit = velocity_limit * (1.0f + effort_limit / saturation_effort);
    const float clipped_joint_vel = std::clamp(joint_vel, -vel_at_effort_limit, vel_at_effort_limit);
    const float torque_speed_top = saturation_effort * (1.0f - clipped_joint_vel / velocity_limit);
    const float torque_speed_bottom = saturation_effort * (-1.0f - clipped_joint_vel / velocity_limit);
    const float max_effort = std::min(torque_speed_top, effort_limit);
    const float min_effort = std::max(torque_speed_bottom, -effort_limit);
    return std::clamp(effort, min_effort, max_effort);
}

float clampTargetQToVelocityEnvelope(
    float target_position,
    float current_position,
    float current_velocity,
    float kp,
    float kd,
    float x1,
    float x2,
    float y1,
    float y2,
    float zero_velocity_epsilon)
{
    if (kp <= 0.0f || x2 <= x1 || y1 <= 0.0f || y2 <= 0.0f)
    {
        return target_position;
    }

    const float abs_velocity = std::abs(current_velocity);
    const float over_velocity = std::max(0.0f, abs_velocity - x1);
    const float span = std::max(1.0e-6f, x2 - x1);

    const float positive_base =
        (abs_velocity <= zero_velocity_epsilon) ? y2 : (current_velocity >= 0.0f ? y1 : y2);
    const float positive_slope = positive_base / span;
    const float tau_high = std::max(0.0f, positive_base - positive_slope * over_velocity);

    const float negative_base =
        (abs_velocity <= zero_velocity_epsilon) ? -y2 : (current_velocity >= 0.0f ? -y2 : -y1);
    const float negative_slope = (-negative_base) / span;
    const float tau_low = std::min(0.0f, negative_base + negative_slope * over_velocity);

    const float p_low = tau_low + kd * current_velocity;
    const float p_high = tau_high + kd * current_velocity;
    const float target_low = p_low / kp + current_position;
    const float target_high = p_high / kp + current_position;
    return std::clamp(target_position, target_low, target_high);
}

std::array<float, 3> rotateVectorByQuat(
    const std::array<float, 3> &vec,
    const std::array<float, 4> &quat_xyzw)
{
    const float x = quat_xyzw[0];
    const float y = quat_xyzw[1];
    const float z = quat_xyzw[2];
    const float w = quat_xyzw[3];
    const float xx = x * x;
    const float yy = y * y;
    const float zz = z * z;
    const float xy = x * y;
    const float xz = x * z;
    const float yz = y * z;
    const float wx = w * x;
    const float wy = w * y;
    const float wz = w * z;
    return {
        (1.0f - 2.0f * (yy + zz)) * vec[0] + 2.0f * (xy - wz) * vec[1] + 2.0f * (xz + wy) * vec[2],
        2.0f * (xy + wz) * vec[0] + (1.0f - 2.0f * (xx + zz)) * vec[1] + 2.0f * (yz - wx) * vec[2],
        2.0f * (xz - wy) * vec[0] + 2.0f * (yz + wx) * vec[1] + (1.0f - 2.0f * (xx + yy)) * vec[2]};
}

std::array<float, 3> rotateWorldVectorToBodyFrame(
    const std::array<float, 3> &vec_world,
    const std::array<float, 4> &body_quat_xyzw)
{
    const std::array<float, 4> quat_conjugate = {
        -body_quat_xyzw[0],
        -body_quat_xyzw[1],
        -body_quat_xyzw[2],
        body_quat_xyzw[3]};
    return rotateVectorByQuat(vec_world, quat_conjugate);
}

float vectorNorm3(const std::array<float, 3> &vec)
{
    return std::sqrt(vec[0] * vec[0] + vec[1] * vec[1] + vec[2] * vec[2]);
}

std::array<float, 4> normalizedQuatXyzw(std::array<float, 4> quat)
{
    const float norm = std::sqrt(
        quat[0] * quat[0] +
        quat[1] * quat[1] +
        quat[2] * quat[2] +
        quat[3] * quat[3]);
    if (!std::isfinite(norm) || norm < 1.0e-8f)
    {
        return {0.0f, 0.0f, 0.0f, 1.0f};
    }
    for (float &value : quat)
    {
        value /= norm;
    }
    return quat;
}

std::array<float, 4> multiplyQuatXyzw(
    const std::array<float, 4> &a,
    const std::array<float, 4> &b)
{
    return normalizedQuatXyzw({
        a[3] * b[0] + a[0] * b[3] + a[1] * b[2] - a[2] * b[1],
        a[3] * b[1] - a[0] * b[2] + a[1] * b[3] + a[2] * b[0],
        a[3] * b[2] + a[0] * b[1] - a[1] * b[0] + a[2] * b[3],
        a[3] * b[3] - a[0] * b[0] - a[1] * b[1] - a[2] * b[2],
    });
}

std::array<float, 4> conjugateQuatXyzw(const std::array<float, 4> &quat)
{
    return {-quat[0], -quat[1], -quat[2], quat[3]};
}

float yawFromQuatXyzw(const std::array<float, 4> &quat_raw)
{
    const std::array<float, 4> quat = normalizedQuatXyzw(quat_raw);
    const float x = quat[0];
    const float y = quat[1];
    const float z = quat[2];
    const float w = quat[3];
    return std::atan2(
        2.0f * (w * z + x * y),
        1.0f - 2.0f * (y * y + z * z));
}

std::array<float, 4> yawQuatXyzw(float yaw)
{
    const float half_yaw = 0.5f * yaw;
    return {0.0f, 0.0f, std::sin(half_yaw), std::cos(half_yaw)};
}

std::vector<float> quatXyzwToRot6(const std::array<float, 4> &quat_raw)
{
    const std::array<float, 4> quat = normalizedQuatXyzw(quat_raw);
    const float x = quat[0];
    const float y = quat[1];
    const float z = quat[2];
    const float w = quat[3];
    const float xx = x * x;
    const float yy = y * y;
    const float zz = z * z;
    const float xy = x * y;
    const float xz = x * z;
    const float yz = y * z;
    const float wx = w * x;
    const float wy = w * y;
    const float wz = w * z;
    return {
        1.0f - 2.0f * (yy + zz),
        2.0f * (xy - wz),
        2.0f * (xy + wz),
        1.0f - 2.0f * (xx + zz),
        2.0f * (xz - wy),
        2.0f * (yz + wx),
    };
}

std::vector<float> referenceAnchorOri6dFromBodyQuat(
    const std::vector<float> &reference_body_quat_w_xyzw,
    const std::vector<float> &robot_base_quat_xyzw,
    size_t body_quat_index)
{
    constexpr size_t kQuatDim = 4;
    const size_t ref_offset = body_quat_index * kQuatDim;
    if (reference_body_quat_w_xyzw.size() < ref_offset + kQuatDim ||
        robot_base_quat_xyzw.size() < kQuatDim)
    {
        return {1.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f};
    }
    const std::array<float, 4> current_anchor_quat = normalizedQuatXyzw({
        robot_base_quat_xyzw[0],
        robot_base_quat_xyzw[1],
        robot_base_quat_xyzw[2],
        robot_base_quat_xyzw[3],
    });
    const std::array<float, 4> reference_anchor_quat = normalizedQuatXyzw({
        reference_body_quat_w_xyzw[ref_offset + 0],
        reference_body_quat_w_xyzw[ref_offset + 1],
        reference_body_quat_w_xyzw[ref_offset + 2],
        reference_body_quat_w_xyzw[ref_offset + 3],
    });
    const std::array<float, 4> relative_quat =
        multiplyQuatXyzw(conjugateQuatXyzw(current_anchor_quat), reference_anchor_quat);
    return quatXyzwToRot6(relative_quat);
}

std::vector<float> referenceAnchorOri6dFromBodyQuatWithReferenceYawTransform(
    const std::vector<float> &reference_body_quat_w_xyzw,
    const std::vector<float> &robot_base_quat_xyzw,
    size_t body_quat_index,
    const std::array<float, 4> &reference_yaw_transform_xyzw)
{
    constexpr size_t kQuatDim = 4;
    const size_t ref_offset = body_quat_index * kQuatDim;
    if (reference_body_quat_w_xyzw.size() < ref_offset + kQuatDim ||
        robot_base_quat_xyzw.size() < kQuatDim)
    {
        return {1.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f};
    }
    const std::array<float, 4> current_anchor_quat = normalizedQuatXyzw({
        robot_base_quat_xyzw[0],
        robot_base_quat_xyzw[1],
        robot_base_quat_xyzw[2],
        robot_base_quat_xyzw[3],
    });
    const std::array<float, 4> reference_anchor_quat = normalizedQuatXyzw({
        reference_body_quat_w_xyzw[ref_offset + 0],
        reference_body_quat_w_xyzw[ref_offset + 1],
        reference_body_quat_w_xyzw[ref_offset + 2],
        reference_body_quat_w_xyzw[ref_offset + 3],
    });
    const std::array<float, 4> aligned_reference_quat =
        multiplyQuatXyzw(reference_yaw_transform_xyzw, reference_anchor_quat);
    const std::array<float, 4> relative_quat =
        multiplyQuatXyzw(conjugateQuatXyzw(current_anchor_quat), aligned_reference_quat);
    return quatXyzwToRot6(relative_quat);
}

void markRequiredReferenceSource(
    const std::string &canonical_source_raw,
    ReferenceFeatureRequirements *requirements)
{
    if (!requirements)
    {
        return;
    }

    const std::string canonical_source = toLowerCopy(canonical_source_raw);
    if (canonical_source == "reference_motion")
    {
        requirements->reference_motion = true;
    }
    else if (canonical_source == "reference_joint_pos")
    {
        requirements->reference_joint_pos = true;
    }
    else if (canonical_source == "reference_joint_vel")
    {
        requirements->reference_joint_vel = true;
    }
    else if (canonical_source == "reference_body_pos_w")
    {
        requirements->reference_body_pos_w = true;
    }
    else if (canonical_source == "reference_body_quat_w")
    {
        requirements->reference_body_quat_w = true;
    }
    else if (canonical_source == "motion_anchor_pos_b" ||
             canonical_source == "motion_ref_pos_b" ||
             canonical_source == "motion_anchor_ori_b" ||
             canonical_source == "motion_ref_ori_b" ||
             canonical_source == "motion_body_pos_b" ||
             canonical_source == "motion_body_ori_b")
    {
        requirements->reference_body_pos_w = true;
        requirements->reference_body_quat_w = true;
        requirements->named_body_layout = true;
    }
    else if (canonical_source == "robot_body_pos" ||
             canonical_source == "robot_body_ori")
    {
        requirements->named_body_layout = true;
    }
}

ReferenceFeatureRequirements collectRequiredReferenceFeatures(const ObservationManifest &manifest)
{
    ReferenceFeatureRequirements requirements;
    for (const auto &term : manifest.terms())
    {
        if (!term.enabled)
        {
            continue;
        }

        if (term.name == "reference_motion")
        {
            requirements.reference_motion = true;
            continue;
        }

        if (term.name == "reference_joint_pos")
        {
            markRequiredReferenceSource(
                term.source.empty() ? "reference_joint_pos" : term.source,
                &requirements);
            continue;
        }

        if (term.name == "reference_joint_vel")
        {
            markRequiredReferenceSource(
                term.source.empty() ? "reference_joint_vel" : term.source,
                &requirements);
            continue;
        }

        if (term.name == "motion_anchor_pos_b" ||
            term.name == "motion_ref_pos_b" ||
            term.name == "motion_anchor_ori_b" ||
            term.name == "motion_ref_ori_b" ||
            term.name == "motion_body_pos_b" ||
            term.name == "motion_body_ori_b")
        {
            markRequiredReferenceSource(
                term.source.empty() ? term.name : term.source,
                &requirements);
            continue;
        }

        if ((term.name == "feature" || term.name == "external_sensor") && !term.source.empty())
        {
            markRequiredReferenceSource(term.source, &requirements);
        }
        if (term.name == "robot_body_pos" || term.name == "robot_body_ori")
        {
            requirements.named_body_layout = true;
        }
    }
    return requirements;
}

void collectRequiredReferenceFeatures(
    const std::vector<ComputedFeatureCfg> &features,
    ReferenceFeatureRequirements *requirements)
{
    if (!requirements)
    {
        return;
    }
    for (const auto &feature : features)
    {
        for (const auto &part : feature.parts)
        {
            if (part.source == "reference_joint_pos")
            {
                requirements->reference_joint_pos = true;
            }
            else if (part.source == "reference_joint_vel")
            {
                requirements->reference_joint_vel = true;
            }
            else if (part.source == "reference_anchor_ori6d")
            {
                requirements->reference_body_quat_w = true;
            }
            else if (part.source == "feature" && !part.feature_name.empty())
            {
                markRequiredReferenceSource(part.feature_name, requirements);
            }
        }
    }
}

std::vector<ComputedFeatureCfg> mergedComputedFeatures(
    const ObservationManifest &manifest,
    const Sim2realCfg &cfg)
{
    std::vector<ComputedFeatureCfg> features = manifest.computedFeatures();
    features.insert(features.end(), cfg.computed_features.begin(), cfg.computed_features.end());
    return features;
}

void augmentRequiredReferenceFeaturesForPolicy(
    const Sim2realCfg &cfg,
    ReferenceFeatureRequirements *requirements)
{
    if (!requirements)
    {
        return;
    }
    if (toLowerCopy(cfg.policy_family) == "sonic_tracker")
    {
        requirements->reference_joint_pos = true;
        requirements->reference_joint_vel = true;
        requirements->reference_body_pos_w = true;
        requirements->reference_body_quat_w = true;
    }
}

std::vector<float> selectIndices(
    const std::vector<float> &values,
    const std::vector<int> &indices)
{
    if (values.empty() || indices.empty())
    {
        return {};
    }

    std::vector<float> out;
    out.reserve(indices.size());
    for (const int idx : indices)
    {
        if (idx >= 0 && static_cast<size_t>(idx) < values.size())
        {
            out.push_back(values[static_cast<size_t>(idx)]);
        }
        else
        {
            out.push_back(0.0f);
        }
    }
    return out;
}

void requireNonEmptyReferenceKey(
    const std::string &key_value,
    const std::string &tag,
    const char *contract_scope,
    const char *field_name)
{
    if (!key_value.empty())
    {
        return;
    }
    throw std::runtime_error(
        "[RL_controller][" + tag + "] " + contract_scope + "." + field_name +
        " must be non-empty because the active observation manifest requires that reference feature.");
}

void validateRequiredReferenceSourceContract(
    const Sim2realCfg &cfg,
    const ReferenceFeatureRequirements &requirements,
    const std::string &tag)
{
    if (!cfg.enable_reference_motion || !requirements.sourceAny())
    {
        return;
    }

    const std::string source = toLowerCopy(cfg.reference_motion_source);
    if (source != "policy_outputs")
    {
        if (requirements.reference_motion)
        {
            requireNonEmptyReferenceKey(
                cfg.source_contract.reference_file.reference_motion_key,
                tag,
                "source_contract.reference_file",
                "reference_motion_key");
        }
        if (requirements.reference_joint_pos)
        {
            requireNonEmptyReferenceKey(
                cfg.source_contract.reference_file.reference_joint_pos_key,
                tag,
                "source_contract.reference_file",
                "reference_joint_pos_key");
        }
        if (requirements.reference_joint_vel)
        {
            requireNonEmptyReferenceKey(
                cfg.source_contract.reference_file.reference_joint_vel_key,
                tag,
                "source_contract.reference_file",
                "reference_joint_vel_key");
        }
        if (requirements.reference_body_pos_w)
        {
            requireNonEmptyReferenceKey(
                cfg.source_contract.reference_file.reference_body_pos_w_key,
                tag,
                "source_contract.reference_file",
                "reference_body_pos_w_key");
        }
        if (requirements.reference_body_quat_w)
        {
            requireNonEmptyReferenceKey(
                cfg.source_contract.reference_file.reference_body_quat_w_key,
                tag,
                "source_contract.reference_file",
                "reference_body_quat_w_key");
        }
    }

    if (source != "file")
    {
        if (requirements.reference_motion)
        {
            requireNonEmptyReferenceKey(
                cfg.source_contract.policy_extra_outputs.reference_motion_key,
                tag,
                "source_contract.policy_extra_outputs",
                "reference_motion_key");
        }
        if (requirements.reference_joint_pos)
        {
            requireNonEmptyReferenceKey(
                cfg.source_contract.policy_extra_outputs.reference_joint_pos_key,
                tag,
                "source_contract.policy_extra_outputs",
                "reference_joint_pos_key");
        }
        if (requirements.reference_joint_vel)
        {
            requireNonEmptyReferenceKey(
                cfg.source_contract.policy_extra_outputs.reference_joint_vel_key,
                tag,
                "source_contract.policy_extra_outputs",
                "reference_joint_vel_key");
        }
        if (requirements.reference_body_pos_w)
        {
            requireNonEmptyReferenceKey(
                cfg.source_contract.policy_extra_outputs.reference_body_pos_w_key,
                tag,
                "source_contract.policy_extra_outputs",
                "reference_body_pos_w_key");
        }
        if (requirements.reference_body_quat_w)
        {
            requireNonEmptyReferenceKey(
                cfg.source_contract.policy_extra_outputs.reference_body_quat_w_key,
                tag,
                "source_contract.policy_extra_outputs",
                "reference_body_quat_w_key");
        }
    }
}

std::vector<std::string> effectiveReferenceBodyNames(
    const Sim2realCfg &cfg,
    const ReferenceMotionProvider *provider)
{
    std::vector<std::string> body_names = cfg.reference_body_names;
    if (provider && provider->available())
    {
        const auto &metadata = provider->metadata();
        if (!metadata.body_names.empty())
        {
            body_names = metadata.body_names;
        }
    }
    return body_names;
}

std::string effectiveReferenceAnchorBody(
    const Sim2realCfg &cfg,
    const ReferenceMotionProvider *provider)
{
    std::string anchor_body = cfg.reference_anchor_body;
    if (provider && provider->available())
    {
        const auto &metadata = provider->metadata();
        if (!metadata.anchor_body.empty())
        {
            anchor_body = metadata.anchor_body;
        }
    }
    return anchor_body;
}

void validateRequiredNamedBodyLayout(
    const Sim2realCfg &cfg,
    const ReferenceFeatureRequirements &requirements,
    const ReferenceMotionProvider *provider,
    const std::string &tag)
{
    if (!requirements.named_body_layout)
    {
        return;
    }

    const std::vector<std::string> body_names = effectiveReferenceBodyNames(cfg, provider);
    const std::string anchor_body = effectiveReferenceAnchorBody(cfg, provider);
    if (body_names.empty())
    {
        throw std::runtime_error(
            "[RL_controller][" + tag +
            "] active observation manifest requires body-name-based features, "
            "but no explicit body_names are available from reference_body_names or reference file metadata.");
    }
    if (anchor_body.empty())
    {
        throw std::runtime_error(
            "[RL_controller][" + tag +
            "] active observation manifest requires body-name-based features, "
            "but anchor_body is empty.");
    }
    const auto it = std::find(body_names.begin(), body_names.end(), anchor_body);
    if (it == body_names.end())
    {
        throw std::runtime_error(
            "[RL_controller][" + tag +
            "] active observation manifest requires body-name-based features, "
            "but anchor_body '" + anchor_body + "' is not present in the effective body_names.");
    }
}

std::vector<float> convertQuatVectorWxyzToXyzw(const std::vector<float> &wxyz)
{
    if (wxyz.size() % 4 != 0)
    {
        return {};
    }
    std::vector<float> out(wxyz.size(), 0.0f);
    for (size_t i = 0; i < wxyz.size(); i += 4)
    {
        out[i + 0] = wxyz[i + 1];
        out[i + 1] = wxyz[i + 2];
        out[i + 2] = wxyz[i + 3];
        out[i + 3] = wxyz[i + 0];
    }
    return out;
}

std::vector<float> convertQuatVectorToXyzw(
    const std::vector<float> &values,
    const std::string &source_order_raw)
{
    const std::string source_order = toLowerCopy(source_order_raw);
    if (source_order.empty() || source_order == "xyzw")
    {
        return values;
    }
    if (source_order == "wxyz")
    {
        return convertQuatVectorWxyzToXyzw(values);
    }
    return {};
}

std::vector<float> remapJointVectorToCanonical(
    const std::vector<float> &values,
    const std::vector<std::string> &source_joint_order,
    const std::vector<std::string> &canonical_joint_order)
{
    std::vector<float> out(canonical_joint_order.size(), 0.0f);
    if (values.empty() || source_joint_order.empty() || canonical_joint_order.empty())
    {
        return out;
    }

    std::unordered_map<std::string, size_t> source_index;
    source_index.reserve(source_joint_order.size());
    for (size_t i = 0; i < source_joint_order.size(); ++i)
    {
        source_index[source_joint_order[i]] = i;
    }

    for (size_t canonical_idx = 0; canonical_idx < canonical_joint_order.size(); ++canonical_idx)
    {
        const auto it = source_index.find(canonical_joint_order[canonical_idx]);
        if (it == source_index.end() || it->second >= values.size())
        {
            continue;
        }
        out[canonical_idx] = values[it->second];
    }
    return out;
}

const std::vector<float> *findNamedFeature(
    const std::unordered_map<std::string, std::vector<float>> &features,
    const std::string &name)
{
    const auto it = features.find(name);
    if (it == features.end())
    {
        return nullptr;
    }
    return &it->second;
}

const std::vector<float> *findExtraOutputByName(
    const std::unordered_map<std::string, std::vector<float>> &extra_outputs,
    const std::string &preferred_prefix,
    const std::string &output_name)
{
    const std::string preferred_key = preferred_prefix + output_name;
    const auto preferred_it = extra_outputs.find(preferred_key);
    if (preferred_it != extra_outputs.end())
    {
        return &preferred_it->second;
    }

    const std::string suffix = "/" + output_name;
    for (const auto &[key, value] : extra_outputs)
    {
        if (key.size() >= suffix.size() &&
            key.compare(key.size() - suffix.size(), suffix.size(), suffix) == 0)
        {
            return &value;
        }
    }
    return nullptr;
}

void setFeatureIfNonEmpty(
    ObservationFeatureContext *feature_context,
    const std::string &name,
    const std::vector<float> &values)
{
    if (!feature_context || values.empty())
    {
        return;
    }
    feature_context->named_features[name] = values;
}

void setFeatureIfNonEmptyWithContract(
    ObservationFeatureContext *feature_context,
    const std::string &name,
    const std::vector<float> &values,
    const ObservationFeatureContract &contract)
{
    if (!feature_context || values.empty())
    {
        return;
    }
    feature_context->named_features[name] = values;
    feature_context->named_feature_contracts[name] = contract;
}

const std::vector<float> *findPolicyOutputByName(
    const std::unordered_map<std::string, std::vector<float>> &prefetched_extra_outputs,
    const std::unordered_map<std::string, std::vector<float>> &latest_extra_outputs,
    const std::string &preferred_prefix,
    const std::string &output_name)
{
    if (const auto *prefetched =
            findExtraOutputByName(prefetched_extra_outputs, preferred_prefix, output_name))
    {
        return prefetched;
    }
    return findExtraOutputByName(latest_extra_outputs, preferred_prefix, output_name);
}

std::vector<float> convertQuatVectorToCanonical(
    const std::vector<float> &values,
    const std::string &source_order,
    const std::string &canonical_order)
{
    const std::string normalized_canonical = toLowerCopy(canonical_order);
    if (normalized_canonical != "xyzw")
    {
        throw std::runtime_error(
            "Unsupported canonical quaternion order: " + canonical_order +
            ". Current implementation only supports xyzw.");
    }
    return convertQuatVectorToXyzw(values, source_order);
}

std::vector<float> gatherByIndicesOrZeros(
    const std::vector<float> &values,
    const std::vector<int> &indices)
{
    std::vector<float> out;
    out.reserve(indices.size());
    for (const int index : indices)
    {
        if (index >= 0 && static_cast<size_t>(index) < values.size())
        {
            out.push_back(values[static_cast<size_t>(index)]);
        }
        else
        {
            out.push_back(0.0f);
        }
    }
    return out;
}


} // namespace rl_master::controller_internal
