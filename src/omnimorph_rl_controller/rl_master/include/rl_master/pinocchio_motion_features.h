#ifndef RL_MASTER_PINOCCHIO_MOTION_FEATURES_H
#define RL_MASTER_PINOCCHIO_MOTION_FEATURES_H

#include <memory>
#include <string>
#include <vector>

class RobotState;

namespace rl_master
{

class PinocchioMotionFeatures
{
public:
    explicit PinocchioMotionFeatures(
        const std::string &urdf_path,
        const std::vector<std::string> &installed_joint_names);
    ~PinocchioMotionFeatures();

    PinocchioMotionFeatures(const PinocchioMotionFeatures &) = delete;
    PinocchioMotionFeatures &operator=(const PinocchioMotionFeatures &) = delete;
    PinocchioMotionFeatures(PinocchioMotionFeatures &&) noexcept;
    PinocchioMotionFeatures &operator=(PinocchioMotionFeatures &&) noexcept;

    bool available() const;
    const std::string &lastError() const;
    void resetAlignment();

    bool buildMotionLocalFeatures(
        const RobotState &robot,
        const std::vector<std::string> &body_names,
        const std::string &anchor_body,
        const std::string &reference_alignment_mode,
        const std::vector<float> &reference_body_pos_w,
        const std::vector<float> &reference_body_quat_w_xyzw,
        std::vector<float> *motion_anchor_pos_b,
        std::vector<float> *motion_anchor_ori_b,
        std::vector<float> *motion_body_pos_b,
        std::vector<float> *motion_body_ori_b);

    bool buildRobotBodyLocalFeatures(
        const RobotState &robot,
        const std::vector<std::string> &body_names,
        const std::string &anchor_body,
        std::vector<float> *robot_body_pos_b,
        std::vector<float> *robot_body_ori_b);

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace rl_master

#endif // RL_MASTER_PINOCCHIO_MOTION_FEATURES_H
