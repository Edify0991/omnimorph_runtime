#ifndef RL_MASTER_RL_CONTROLLER_INTERNAL_HPP
#define RL_MASTER_RL_CONTROLLER_INTERNAL_HPP

/*
onnxruntime:
https://blog.csdn.net/yangyu0515/article/details/142093965
https://blog.csdn.net/m0_57254760/article/details/138304321
*/
#include "rl_master/RL_controller.h"

#include <algorithm>
#include <cctype>
#include <cstddef>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <map>
#include <sstream>
#include <string>
#include <stdexcept>
#include <unordered_map>
#include <utility>

#include <yaml-cpp/yaml.h>

#include "rl_master/pinocchio_motion_features.h"
#include "rl_master/runtime/safety_utils.h"
#include "rl_master/rl_protocol.h"


namespace rl_master::controller_internal
{

std::string toLowerCopy(std::string text);

std::vector<float> fitDim(const std::vector<float> &values, size_t dim);

inline constexpr int kJingchu01B2ModeId = 9;

inline constexpr int kJingchu01B3ModeId = 10;

inline constexpr size_t kJingchu01PolicyFrameDim = 51;

inline constexpr size_t kJingchu01ProprioFrameDim = 47;

inline constexpr size_t kJingchu01MassComDim = 4;

inline constexpr size_t kJingchu01ActorHistory = 15;

inline constexpr size_t kJingchu01EstimatorHistory = 50;

inline constexpr size_t kJingchu01MassComOffset = 47;

inline const char *kJingchu01EstimatorHistoryFeature = "jingchu01_estimator_proprio_history";

inline const char *kJingchu01B2EstimatorActionSuffix = "b2_estimator/action";

std::vector<std::string> jointOrderByAlias(
    const Sim2realCfg &cfg,
    const std::vector<std::string> &robot_global_joint_order,
    const std::string &alias,
    const std::string &label);

std::vector<int> buildIndexMapFromJointOrders(
    const std::vector<std::string> &source_order,
    const std::vector<std::string> &target_order,
    const std::string &label);

std::vector<int> buildIndexMapFromJointOrderAliases(
    const Sim2realCfg &cfg,
    const std::vector<std::string> &robot_global_joint_order,
    const std::string &source_order_alias,
    const std::string &target_order_alias,
    const std::string &label);

bool parsePositiveIntValue(const std::string &text, int *out);

float applyDcMotorTorqueSpeedClip(
    float effort,
    float joint_vel,
    float saturation_effort,
    float effort_limit,
    float velocity_limit);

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
    float zero_velocity_epsilon);

std::array<float, 3> rotateVectorByQuat(
    const std::array<float, 3> &vec,
    const std::array<float, 4> &quat_xyzw);

std::array<float, 3> rotateWorldVectorToBodyFrame(
    const std::array<float, 3> &vec_world,
    const std::array<float, 4> &body_quat_xyzw);

float vectorNorm3(const std::array<float, 3> &vec);

std::array<float, 4> normalizedQuatXyzw(std::array<float, 4> quat);

std::array<float, 4> multiplyQuatXyzw(
    const std::array<float, 4> &a,
    const std::array<float, 4> &b);

std::array<float, 4> conjugateQuatXyzw(const std::array<float, 4> &quat);

float yawFromQuatXyzw(const std::array<float, 4> &quat_raw);

std::array<float, 4> yawQuatXyzw(float yaw);

std::vector<float> quatXyzwToRot6(const std::array<float, 4> &quat_raw);

std::vector<float> referenceAnchorOri6dFromBodyQuat(
    const std::vector<float> &reference_body_quat_w_xyzw,
    const std::vector<float> &robot_base_quat_xyzw,
    size_t body_quat_index);

std::vector<float> referenceAnchorOri6dFromBodyQuatWithReferenceYawTransform(
    const std::vector<float> &reference_body_quat_w_xyzw,
    const std::vector<float> &robot_base_quat_xyzw,
    size_t body_quat_index,
    const std::array<float, 4> &reference_yaw_transform_xyzw);

void markRequiredReferenceSource(
    const std::string &canonical_source_raw,
    ReferenceFeatureRequirements *requirements);

ReferenceFeatureRequirements collectRequiredReferenceFeatures(const ObservationManifest &manifest);

void collectRequiredReferenceFeatures(
    const std::vector<ComputedFeatureCfg> &features,
    ReferenceFeatureRequirements *requirements);

std::vector<ComputedFeatureCfg> mergedComputedFeatures(
    const ObservationManifest &manifest,
    const Sim2realCfg &cfg);

inline constexpr size_t kSonicJointDim = 29;

inline constexpr size_t kSonicTokenDim = 64;

inline constexpr size_t kSonicHistoryFrameDim = 93;

inline constexpr int kSonicHistoryFrames = 10;

inline constexpr int kSonicFutureFrames = 10;

inline constexpr int kSonicFutureStep = 5;

const std::array<int, 12> kSonicLowerBodyIsaaclabIndices = {
    0, 1, 3, 4, 6, 7, 9, 10, 13, 14, 17, 18};

const std::array<int, 6> kSonicWristIsaaclabIndices = {
    23, 24, 25, 26, 27, 28};

void augmentRequiredReferenceFeaturesForPolicy(
    const Sim2realCfg &cfg,
    ReferenceFeatureRequirements *requirements);

std::vector<float> selectIndices(
    const std::vector<float> &values,
    const std::vector<int> &indices);

void requireNonEmptyReferenceKey(
    const std::string &key_value,
    const std::string &tag,
    const char *contract_scope,
    const char *field_name);

void validateRequiredReferenceSourceContract(
    const Sim2realCfg &cfg,
    const ReferenceFeatureRequirements &requirements,
    const std::string &tag);

std::vector<std::string> effectiveReferenceBodyNames(
    const Sim2realCfg &cfg,
    const ReferenceMotionProvider *provider);

std::string effectiveReferenceAnchorBody(
    const Sim2realCfg &cfg,
    const ReferenceMotionProvider *provider);

void validateRequiredNamedBodyLayout(
    const Sim2realCfg &cfg,
    const ReferenceFeatureRequirements &requirements,
    const ReferenceMotionProvider *provider,
    const std::string &tag);

std::vector<float> convertQuatVectorWxyzToXyzw(const std::vector<float> &wxyz);

std::vector<float> convertQuatVectorToXyzw(
    const std::vector<float> &values,
    const std::string &source_order_raw);

std::vector<float> remapJointVectorToCanonical(
    const std::vector<float> &values,
    const std::vector<std::string> &source_joint_order,
    const std::vector<std::string> &canonical_joint_order);

const std::vector<float> *findNamedFeature(
    const std::unordered_map<std::string, std::vector<float>> &features,
    const std::string &name);

const std::vector<float> *findExtraOutputByName(
    const std::unordered_map<std::string, std::vector<float>> &extra_outputs,
    const std::string &preferred_prefix,
    const std::string &output_name);

void setFeatureIfNonEmpty(
    ObservationFeatureContext *feature_context,
    const std::string &name,
    const std::vector<float> &values);

void setFeatureIfNonEmptyWithContract(
    ObservationFeatureContext *feature_context,
    const std::string &name,
    const std::vector<float> &values,
    const ObservationFeatureContract &contract);

const std::vector<float> *findPolicyOutputByName(
    const std::unordered_map<std::string, std::vector<float>> &prefetched_extra_outputs,
    const std::unordered_map<std::string, std::vector<float>> &latest_extra_outputs,
    const std::string &preferred_prefix,
    const std::string &output_name);

std::vector<float> convertQuatVectorToCanonical(
    const std::vector<float> &values,
    const std::string &source_order,
    const std::string &canonical_order);

std::vector<float> gatherByIndicesOrZeros(
    const std::vector<float> &values,
    const std::vector<int> &indices);

} // namespace rl_master::controller_internal

#endif // RL_MASTER_RL_CONTROLLER_INTERNAL_HPP
