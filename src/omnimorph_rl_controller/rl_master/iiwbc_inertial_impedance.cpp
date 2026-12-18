#include "rl_master/iiwbc_inertial_impedance.h"

#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/algorithm/rnea.hpp>
#include <pinocchio/parsers/urdf.hpp>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <stdexcept>
#include <unordered_map>

namespace rl_master
{
namespace
{

constexpr double kPi = 3.14159265358979323846;

const std::array<const char *, IIWbcInertialImpedance::kArmJointCount> kRightArmJointNames = {
    "right_shoulder_pitch_joint",
    "right_shoulder_roll_joint",
    "right_shoulder_yaw_joint",
    "right_elbow_joint",
    "right_wrist_roll_joint",
    "right_wrist_pitch_joint",
    "right_wrist_yaw_joint",
};

Eigen::Quaterniond normalizeQuatXyzw(const std::array<float, 4> &q_xyzw)
{
    Eigen::Quaterniond q(
        static_cast<double>(q_xyzw[3]),
        static_cast<double>(q_xyzw[0]),
        static_cast<double>(q_xyzw[1]),
        static_cast<double>(q_xyzw[2]));
    const double n = q.norm();
    if (!std::isfinite(n) || n < 1.0e-8)
    {
        return Eigen::Quaterniond::Identity();
    }
    q.coeffs() /= n;
    return q;
}

// Exact match to mjlab.utils.lab_api.math.yaw_quat: normalize([w, 0, 0, z]).
Eigen::Quaterniond extractYawQuat(const Eigen::Quaterniond &q_wb)
{
    const double n = std::hypot(q_wb.w(), q_wb.z());
    if (!std::isfinite(n) || n < 1.0e-8)
    {
        return Eigen::Quaterniond::Identity();
    }
    return Eigen::Quaterniond(q_wb.w() / n, 0.0, 0.0, q_wb.z() / n);
}

double extractYawRad(const Eigen::Quaterniond &q_wb)
{
    return 2.0 * std::atan2(q_wb.z(), q_wb.w());
}

// Exact match to mjlab.utils.lab_api.math.compute_pose_error (world-frame axis-angle).
Eigen::Vector3d computeRotErrorWorld(
    const Eigen::Matrix3d &R_cur,
    const Eigen::Matrix3d &R_des)
{
    Eigen::Quaterniond q_cur(R_cur);
    Eigen::Quaterniond q_des(R_des);
    q_cur.normalize();
    q_des.normalize();
    Eigen::Quaterniond q_err = q_des * q_cur.conjugate();
    if (q_err.w() < 0.0)
    {
        q_err.coeffs() *= -1.0;
    }
    const double v_norm = q_err.vec().norm();
    if (v_norm < 1.0e-8)
    {
        return 2.0 * q_err.vec();
    }
    const double angle = 2.0 * std::atan2(v_norm, std::clamp(q_err.w(), -1.0, 1.0));
    return (angle / v_norm) * q_err.vec();
}

} // namespace

struct IIWbcInertialImpedance::Impl
{
    IIWbcConfig cfg;
    bool configured = false;
    bool initialized = false;
    int decimation = 10;
    int substep_idx = 0;

    pinocchio::Model model;
    pinocchio::Data data;
    pinocchio::FrameIndex tray_frame_id = 0;
    pinocchio::FrameIndex left_foot_frame_id = 0;
    pinocchio::FrameIndex right_foot_frame_id = 0;

    std::vector<int> global_to_pin_q;
    std::vector<int> global_to_pin_v;

    std::array<int, kArmJointCount> arm_global_idx = {-1, -1, -1, -1, -1, -1, -1};
    std::array<int, kArmJointCount> arm_pin_v = {-1, -1, -1, -1, -1, -1, -1};
    Eigen::Matrix<double, kArmJointCount, 1> q_nom_arm = Eigen::Matrix<double, kArmJointCount, 1>::Zero();
    Eigen::Matrix<double, kArmJointCount, 1> effort_limits = Eigen::Matrix<double, kArmJointCount, 1>::Zero();
    Eigen::Matrix<double, kArmJointCount, 1> passive_damping = Eigen::Matrix<double, kArmJointCount, 1>::Zero();

    Eigen::VectorXd q_pin;
    Eigen::VectorXd v_pin;
    pinocchio::Data::Matrix6x J_full;
    Eigen::Matrix<double, 6, kArmJointCount> J_arm = Eigen::Matrix<double, 6, kArmJointCount>::Zero();

    Eigen::Matrix<double, kArmJointCount, 1> prev_tau_ff = Eigen::Matrix<double, kArmJointCount, 1>::Zero();
    Eigen::Matrix<double, kArmJointCount, 1> target_tau_ff = Eigen::Matrix<double, kArmJointCount, 1>::Zero();
    Eigen::Matrix<double, 6, 1> prev_kp = Eigen::Matrix<double, 6, 1>::Zero();
    Eigen::Matrix<double, 6, 1> target_kp = Eigen::Matrix<double, 6, 1>::Zero();
    Eigen::Matrix<double, 6, 1> prev_kd = Eigen::Matrix<double, 6, 1>::Zero();
    Eigen::Matrix<double, 6, 1> target_kd = Eigen::Matrix<double, 6, 1>::Zero();

    Eigen::Matrix<double, 6, 1> int_wrench = Eigen::Matrix<double, 6, 1>::Zero();
    Eigen::Matrix<double, 6, 1> ki_vec = Eigen::Matrix<double, 6, 1>::Zero();
    Eigen::Matrix<double, 6, 1> int_clip = Eigen::Matrix<double, 6, 1>::Zero();

    Eigen::Vector2d odom_xy = Eigen::Vector2d::Zero();
    Eigen::Vector2d anchor_xy = Eigen::Vector2d::Zero();
    double target_yaw = 0.0;
    double ground_z_filt = 0.0;
    Eigen::Vector3d target_pos_w = Eigen::Vector3d(0.27, -0.175, 0.905);
    Eigen::Matrix3d target_rot_w = Eigen::Matrix3d::Identity();
    Eigen::Matrix<double, 6, 1> target_vel_w = Eigen::Matrix<double, 6, 1>::Zero();
    double gait_time_s = 0.0;
    double soft_start_elapsed_s = 0.0;
    Eigen::Vector3d reset_ee_pos_w = Eigen::Vector3d(0.27, -0.175, 0.905);
    Eigen::Matrix3d reset_ee_rot_w = Eigen::Matrix3d::Identity();
    bool force_zero_mocap = false;

    IIWbcTelemetry telemetry;

    void setDefaultGains()
    {
        const double kp_xy = 0.5 * (cfg.kp_xy_min + cfg.kp_xy_max);
        const double kp_z = 0.5 * (cfg.kp_z_min + cfg.kp_z_max);
        const double kp_o = 0.5 * (cfg.kp_ori_min + cfg.kp_ori_max);
        const double kd_xy = 0.5 * (cfg.kd_xy_min + cfg.kd_xy_max);
        const double kd_z = 0.5 * (cfg.kd_z_min + cfg.kd_z_max);
        const double kd_o = 0.5 * (cfg.kd_ori_min + cfg.kd_ori_max);
        target_kp << kp_xy, kp_xy, kp_z, kp_o, kp_o, kp_o;
        target_kd << kd_xy, kd_xy, kd_z, kd_o, kd_o, kd_o;
        prev_kp = target_kp;
        prev_kd = target_kd;
    }

    void updateKinematics(
        double dt_odom,
        const std::vector<float> &q_global,
        const std::vector<float> &dq_global,
        const std::array<float, 3> &base_pos_w,
        const std::array<float, 4> &base_quat_xyzw,
        const std::array<float, 3> &base_lin_vel_b,
        const std::array<float, 3> &base_ang_vel_b,
        Eigen::Vector3d *out_root_pos_w,
        Eigen::Quaterniond *out_root_quat_wb,
        double *out_foot_ground_z,
        double *out_pelvis_h)
    {
        const Eigen::Quaterniond q_wb = normalizeQuatXyzw(base_quat_xyzw);
        const Eigen::Matrix3d R_wb = q_wb.toRotationMatrix();
        const Eigen::Vector3d v_lin_b(
            static_cast<double>(base_lin_vel_b[0]),
            static_cast<double>(base_lin_vel_b[1]),
            static_cast<double>(base_lin_vel_b[2]));
        const Eigen::Vector3d v_ang_b(
            static_cast<double>(base_ang_vel_b[0]),
            static_cast<double>(base_ang_vel_b[1]),
            static_cast<double>(base_ang_vel_b[2]));

        q_pin.setZero();
        v_pin.setZero();
        q_pin[3] = q_wb.x();
        q_pin[4] = q_wb.y();
        q_pin[5] = q_wb.z();
        q_pin[6] = q_wb.w();

        const size_t n_map = std::min(global_to_pin_q.size(), q_global.size());
        for (size_t i = 0; i < n_map; ++i)
        {
            const int iq = global_to_pin_q[i];
            const int iv = global_to_pin_v[i];
            if (iq >= 0 && iq < q_pin.size())
            {
                q_pin[iq] = static_cast<double>(q_global[i]);
            }
            if (iv >= 0 && iv < v_pin.size() && i < dq_global.size())
            {
                v_pin[iv] = static_cast<double>(dq_global[i]);
            }
        }
        // Pinocchio JointModelFreeFlyer generalized velocity v[0..5] is in LOCAL (body) frame.
        v_pin.segment<3>(0) = v_lin_b;
        v_pin.segment<3>(3) = v_ang_b;

        const bool has_world_root_pos =
            !force_zero_mocap &&
            std::isfinite(base_pos_w[0]) && std::isfinite(base_pos_w[1]) && std::isfinite(base_pos_w[2]) &&
            std::fabs(static_cast<double>(base_pos_w[2])) > 0.1;

        Eigen::Vector3d p_root = Eigen::Vector3d::Zero();
        double foot_ground_z = 0.0;
        double pelvis_h = cfg.nominal_pelvis_height;

        if (has_world_root_pos)
        {
            p_root = Eigen::Vector3d(
                static_cast<double>(base_pos_w[0]),
                static_cast<double>(base_pos_w[1]),
                static_cast<double>(base_pos_w[2]));
            q_pin.head<3>() = p_root;
            pinocchio::forwardKinematics(model, data, q_pin, v_pin);
            pinocchio::updateFramePlacements(model, data);
            const double z_lf = data.oMf[left_foot_frame_id].translation().z();
            const double z_rf = data.oMf[right_foot_frame_id].translation().z();
            foot_ground_z = std::min(z_lf, z_rf);
            pelvis_h = p_root.z() - foot_ground_z;
        }
        else
        {
            // Zero-mocap onboard mode for real Unitree G1 hardware.
            q_pin.head<3>().setZero();
            pinocchio::forwardKinematics(model, data, q_pin, v_pin);
            pinocchio::updateFramePlacements(model, data);
            const double z_lf_rel = data.oMf[left_foot_frame_id].translation().z();
            const double z_rf_rel = data.oMf[right_foot_frame_id].translation().z();
            pelvis_h = -std::min(z_lf_rel, z_rf_rel);
            foot_ground_z = 0.0;

            if (dt_odom > 0.0 && dt_odom < 0.05)
            {
                const Eigen::Vector3d v_lin_w = R_wb * v_lin_b;
                odom_xy += v_lin_w.head<2>() * dt_odom;
            }
            p_root = Eigen::Vector3d(odom_xy.x(), odom_xy.y(), pelvis_h);
            q_pin.head<3>() = p_root;
            pinocchio::forwardKinematics(model, data, q_pin, v_pin);
            pinocchio::updateFramePlacements(model, data);
        }

        if (out_root_pos_w)
        {
            *out_root_pos_w = p_root;
        }
        if (out_root_quat_wb)
        {
            *out_root_quat_wb = q_wb;
        }
        if (out_foot_ground_z)
        {
            *out_foot_ground_z = foot_ground_z;
        }
        if (out_pelvis_h)
        {
            *out_pelvis_h = pelvis_h;
        }
    }

    Eigen::Vector2d nominalXyFromPelvis(const Eigen::Vector3d &p_root, double yaw) const
    {
        const double cy = std::cos(yaw);
        const double sy = std::sin(yaw);
        const double rx = cfg.nominal_rel_pos[0];
        const double ry = cfg.nominal_rel_pos[1];
        return Eigen::Vector2d(
            p_root.x() + cy * rx - sy * ry,
            p_root.y() + sy * rx + cy * ry);
    }
};

IIWbcInertialImpedance::IIWbcInertialImpedance() : impl_(std::make_unique<Impl>()) {}
IIWbcInertialImpedance::~IIWbcInertialImpedance() = default;

void IIWbcInertialImpedance::configure(
    const std::string &urdf_path,
    const std::vector<std::string> &joint_order,
    const std::vector<float> &default_joint_angles,
    int solver_hz,
    int policy_hz,
    const IIWbcConfig &cfg)
{
    if (urdf_path.empty())
    {
        throw std::runtime_error("IIWbcInertialImpedance: pinocchio_urdf_path is empty");
    }

    impl_->cfg = cfg;
    impl_->decimation = std::max(1, static_cast<int>(std::lround(
        static_cast<double>(std::max(1, solver_hz)) / static_cast<double>(std::max(1, policy_hz)))));

    impl_->model = pinocchio::Model();
    pinocchio::urdf::buildModel(urdf_path, pinocchio::JointModelFreeFlyer(), impl_->model);

    if (!impl_->model.existFrame("right_wrist_yaw_link"))
    {
        throw std::runtime_error("IIWbcInertialImpedance: URDF missing frame right_wrist_yaw_link");
    }
    if (!impl_->model.existFrame("left_ankle_roll_link") || !impl_->model.existFrame("right_ankle_roll_link"))
    {
        throw std::runtime_error("IIWbcInertialImpedance: URDF missing ankle_roll_link frames");
    }

    auto addVirtualFrame = [&](const std::string &parent_name,
                               const std::string &child_name,
                               const std::array<double, 3> &pos,
                               const std::array<double, 4> &quat_wxyz) -> pinocchio::FrameIndex {
        const pinocchio::FrameIndex parent_fid = impl_->model.getFrameId(parent_name);
        const pinocchio::Frame &parent_frame = impl_->model.frames[parent_fid];
        Eigen::Quaterniond q(quat_wxyz[0], quat_wxyz[1], quat_wxyz[2], quat_wxyz[3]);
        q.normalize();
        const pinocchio::SE3 local_placement(q.toRotationMatrix(), Eigen::Vector3d(pos[0], pos[1], pos[2]));
        const pinocchio::SE3 joint_to_child = parent_frame.placement * local_placement;
        return impl_->model.addFrame(pinocchio::Frame(
            child_name,
            parent_frame.parentJoint,
            parent_fid,
            joint_to_child,
            pinocchio::OP_FRAME));
    };

    impl_->tray_frame_id = addVirtualFrame(
        "right_wrist_yaw_link",
        "iiwbc_tray_center",
        cfg.tray_site_pos,
        cfg.tray_site_quat_wxyz);
    impl_->left_foot_frame_id = addVirtualFrame(
        "left_ankle_roll_link",
        "iiwbc_left_foot",
        cfg.foot_site_pos,
        {1.0, 0.0, 0.0, 0.0});
    impl_->right_foot_frame_id = addVirtualFrame(
        "right_ankle_roll_link",
        "iiwbc_right_foot",
        cfg.foot_site_pos,
        {1.0, 0.0, 0.0, 0.0});

    impl_->data = pinocchio::Data(impl_->model);
    impl_->q_pin = Eigen::VectorXd::Zero(impl_->model.nq);
    impl_->v_pin = Eigen::VectorXd::Zero(impl_->model.nv);
    impl_->J_full = pinocchio::Data::Matrix6x::Zero(6, impl_->model.nv);

    impl_->global_to_pin_q.assign(joint_order.size(), -1);
    impl_->global_to_pin_v.assign(joint_order.size(), -1);
    std::unordered_map<std::string, size_t> global_name_to_idx;
    for (size_t i = 0; i < joint_order.size(); ++i)
    {
        global_name_to_idx[joint_order[i]] = i;
        if (impl_->model.existJointName(joint_order[i]))
        {
            const pinocchio::JointIndex jid = impl_->model.getJointId(joint_order[i]);
            impl_->global_to_pin_q[i] = impl_->model.joints[jid].idx_q();
            impl_->global_to_pin_v[i] = impl_->model.joints[jid].idx_v();
        }
    }

    for (size_t k = 0; k < kArmJointCount; ++k)
    {
        const std::string jname(kRightArmJointNames[k]);
        const auto it = global_name_to_idx.find(jname);
        if (it == global_name_to_idx.end())
        {
            throw std::runtime_error("IIWbcInertialImpedance: missing right arm joint in joint_order: " + jname);
        }
        if (!impl_->model.existJointName(jname))
        {
            throw std::runtime_error("IIWbcInertialImpedance: missing right arm joint in URDF: " + jname);
        }
        impl_->arm_global_idx[k] = static_cast<int>(it->second);
        const pinocchio::JointIndex jid = impl_->model.getJointId(jname);
        impl_->arm_pin_v[k] = impl_->model.joints[jid].idx_v();
        impl_->q_nom_arm[static_cast<Eigen::Index>(k)] =
            it->second < default_joint_angles.size() ? static_cast<double>(default_joint_angles[it->second]) : 0.0;
        impl_->effort_limits[static_cast<Eigen::Index>(k)] = cfg.arm_effort_limits[k];
        impl_->passive_damping[static_cast<Eigen::Index>(k)] = cfg.arm_passive_damping[k];
    }

    impl_->ki_vec << cfg.ki_pos[0], cfg.ki_pos[1], cfg.ki_pos[2], cfg.ki_ori[0], cfg.ki_ori[1], cfg.ki_ori[2];
    impl_->int_clip << cfg.integral_force_clip, cfg.integral_force_clip, cfg.integral_force_clip,
        cfg.integral_torque_clip, cfg.integral_torque_clip, cfg.integral_torque_clip;
    impl_->setDefaultGains();
    impl_->prev_tau_ff.setZero();
    impl_->target_tau_ff.setZero();
    impl_->int_wrench.setZero();
    const char *zenv = std::getenv("IIWBC_FORCE_ZERO_MOCAP");
    impl_->force_zero_mocap = (zenv != nullptr && std::string(zenv) == "1");
    impl_->configured = true;
    impl_->initialized = false;
}

bool IIWbcInertialImpedance::isConfigured() const
{
    return impl_->configured;
}

const std::array<int, IIWbcInertialImpedance::kArmJointCount> &IIWbcInertialImpedance::armGlobalIndices() const
{
    return impl_->arm_global_idx;
}

void IIWbcInertialImpedance::reset(
    const std::vector<float> &q_global,
    const std::vector<float> &dq_global,
    const std::array<float, 3> &base_pos_w,
    const std::array<float, 4> &base_quat_xyzw,
    const std::array<float, 3> &base_lin_vel_b,
    const std::array<float, 3> &base_ang_vel_b)
{
    if (!impl_->configured)
    {
        throw std::runtime_error("IIWbcInertialImpedance::reset called before configure()");
    }
    impl_->odom_xy.setZero();
    impl_->prev_tau_ff.setZero();
    impl_->target_tau_ff.setZero();
    impl_->int_wrench.setZero();
    impl_->setDefaultGains();
    impl_->substep_idx = 0;
    impl_->gait_time_s = 0.0;

    Eigen::Vector3d p_root = Eigen::Vector3d::Zero();
    Eigen::Quaterniond q_wb = Eigen::Quaterniond::Identity();
    double foot_ground_z = 0.0;
    double pelvis_h = impl_->cfg.nominal_pelvis_height;
    impl_->updateKinematics(
        0.0, q_global, dq_global, base_pos_w, base_quat_xyzw, base_lin_vel_b, base_ang_vel_b,
        &p_root, &q_wb, &foot_ground_z, &pelvis_h);

    impl_->target_yaw = extractYawRad(q_wb);
    impl_->anchor_xy = impl_->nominalXyFromPelvis(p_root, impl_->target_yaw);
    impl_->ground_z_filt = foot_ground_z;
    impl_->target_pos_w = Eigen::Vector3d(
        impl_->anchor_xy.x(),
        impl_->anchor_xy.y(),
        impl_->ground_z_filt + impl_->cfg.nominal_ee_above_ground);
    impl_->target_rot_w = Eigen::AngleAxisd(impl_->target_yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    impl_->target_vel_w.setZero();
    impl_->reset_ee_pos_w = impl_->data.oMf[impl_->tray_frame_id].translation();
    impl_->reset_ee_rot_w = impl_->data.oMf[impl_->tray_frame_id].rotation();
    impl_->soft_start_elapsed_s = 0.0;
    if (impl_->cfg.soft_start_duration_sec > 1.0e-3)
    {
        impl_->target_pos_w = impl_->reset_ee_pos_w;
        impl_->target_rot_w = impl_->reset_ee_rot_w;
    }
    impl_->initialized = true;
}

void IIWbcInertialImpedance::updatePolicyTick(
    double dt_policy,
    const std::vector<float> &q_global,
    const std::vector<float> &dq_global,
    const std::array<float, 3> &base_pos_w,
    const std::array<float, 4> &base_quat_xyzw,
    const std::array<float, 3> &base_lin_vel_b,
    const std::array<float, 3> &base_ang_vel_b,
    float cmd_vx,
    float cmd_vy,
    float cmd_wz,
    std::vector<float> *out_imu_lin_vel_b,
    std::vector<float> *out_tray_obs_19)
{
    if (!impl_->configured)
    {
        throw std::runtime_error("IIWbcInertialImpedance::updatePolicyTick called before configure()");
    }
    if (!impl_->initialized)
    {
        reset(q_global, dq_global, base_pos_w, base_quat_xyzw, base_lin_vel_b, base_ang_vel_b);
    }

    const double dt = (std::isfinite(dt_policy) && dt_policy > 0.0) ? std::min(dt_policy, 0.1) : 0.02;

    Eigen::Vector3d p_root = Eigen::Vector3d::Zero();
    Eigen::Quaterniond q_wb = Eigen::Quaterniond::Identity();
    double foot_ground_z = 0.0;
    double pelvis_h = impl_->cfg.nominal_pelvis_height;
    impl_->updateKinematics(
        0.0, q_global, dq_global, base_pos_w, base_quat_xyzw, base_lin_vel_b, base_ang_vel_b,
        &p_root, &q_wb, &foot_ground_z, &pelvis_h);

    const double vx = static_cast<double>(cmd_vx);
    const double vy = static_cast<double>(cmd_vy);
    const double wz = static_cast<double>(cmd_wz);
    const double cmd_speed = std::hypot(vx, vy) + std::fabs(wz);
    const bool moving = cmd_speed >= impl_->cfg.stationary_cmd_threshold;

    const double pelvis_yaw = extractYawRad(q_wb);
    const double yaw_err = std::atan2(
        std::sin(pelvis_yaw - impl_->target_yaw),
        std::cos(pelvis_yaw - impl_->target_yaw));
    if (moving)
    {
        impl_->target_yaw += wz * dt + 0.02 * std::clamp(yaw_err, -0.3, 0.3);
    }

    const double cy = std::cos(impl_->target_yaw);
    const double sy = std::sin(impl_->target_yaw);
    const double v_world_x = cy * vx - sy * vy;
    const double v_world_y = sy * vx + cy * vy;

    Eigen::Vector2d next_xy = impl_->anchor_xy;
    if (moving)
    {
        next_xy.x() += v_world_x * dt;
        next_xy.y() += v_world_y * dt;
    }

    const Eigen::Vector2d nom_xy = impl_->nominalXyFromPelvis(p_root, impl_->target_yaw);
    const Eigen::Vector2d diff_xy = next_xy - nom_xy;
    const double dist_xy = diff_xy.norm();
    if (dist_xy > impl_->cfg.max_horizontal_anchor_drift && dist_xy > 1.0e-8)
    {
        impl_->anchor_xy = nom_xy + diff_xy * (impl_->cfg.max_horizontal_anchor_drift / dist_xy);
    }
    else
    {
        impl_->anchor_xy = next_xy;
    }

    const double alpha_g = std::clamp(dt / std::max(impl_->cfg.ground_z_tau, 1.0e-3), 0.0, 1.0);
    impl_->ground_z_filt += alpha_g * (foot_ground_z - impl_->ground_z_filt);

    const Eigen::Vector3d nominal_target_pos(
        impl_->anchor_xy.x(),
        impl_->anchor_xy.y(),
        impl_->ground_z_filt + impl_->cfg.nominal_ee_above_ground);
    const Eigen::Matrix3d nominal_target_rot =
        Eigen::AngleAxisd(impl_->target_yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();

    impl_->soft_start_elapsed_s += dt;
    if (impl_->cfg.soft_start_duration_sec > 1.0e-3 &&
        impl_->soft_start_elapsed_s < impl_->cfg.soft_start_duration_sec)
    {
        const double frac = std::clamp(impl_->soft_start_elapsed_s / impl_->cfg.soft_start_duration_sec, 0.0, 1.0);
        const double s = 0.5 * (1.0 - std::cos(kPi * frac));
        impl_->target_pos_w = (1.0 - s) * impl_->reset_ee_pos_w + s * nominal_target_pos;
        const Eigen::Quaterniond q0(impl_->reset_ee_rot_w);
        const Eigen::Quaterniond q1(nominal_target_rot);
        impl_->target_rot_w = q0.slerp(s, q1).toRotationMatrix();
    }
    else
    {
        impl_->target_pos_w = nominal_target_pos;
        impl_->target_rot_w = nominal_target_rot;
    }

    if (moving)
    {
        const double rx = cy * impl_->cfg.nominal_rel_pos[0] - sy * impl_->cfg.nominal_rel_pos[1];
        const double ry = sy * impl_->cfg.nominal_rel_pos[0] + cy * impl_->cfg.nominal_rel_pos[1];
        impl_->target_vel_w << (v_world_x - wz * ry), (v_world_y + wz * rx), 0.0, 0.0, 0.0, wz;
    }
    else
    {
        impl_->target_vel_w.setZero();
    }

    if (out_imu_lin_vel_b)
    {
        const Eigen::Vector3d v_lin_b(
            static_cast<double>(base_lin_vel_b[0]),
            static_cast<double>(base_lin_vel_b[1]),
            static_cast<double>(base_lin_vel_b[2]));
        const Eigen::Vector3d v_ang_b(
            static_cast<double>(base_ang_vel_b[0]),
            static_cast<double>(base_ang_vel_b[1]),
            static_cast<double>(base_ang_vel_b[2]));
        const Eigen::Vector3d r_imu(
            impl_->cfg.imu_in_pelvis_pos[0],
            impl_->cfg.imu_in_pelvis_pos[1],
            impl_->cfg.imu_in_pelvis_pos[2]);
        const Eigen::Vector3d v_imu_b = v_lin_b + v_ang_b.cross(r_imu);
        out_imu_lin_vel_b->assign({
            static_cast<float>(v_imu_b.x()),
            static_cast<float>(v_imu_b.y()),
            static_cast<float>(v_imu_b.z()),
        });
    }

    const pinocchio::SE3 &ee_pose = impl_->data.oMf[impl_->tray_frame_id];
    const Eigen::Vector3d ee_pos_w = ee_pose.translation();
    const Eigen::Matrix3d ee_rot_w = ee_pose.rotation();
    const pinocchio::Motion ee_vel_lwa = pinocchio::getFrameVelocity(
        impl_->model, impl_->data, impl_->tray_frame_id, pinocchio::LOCAL_WORLD_ALIGNED);

    const Eigen::Vector3d pos_err_w = impl_->target_pos_w - ee_pos_w;
    const Eigen::Vector3d rot_err_w = computeRotErrorWorld(ee_rot_w, impl_->target_rot_w);
    const Eigen::Vector3d vel_lin_err_w = ee_vel_lwa.linear() - impl_->target_vel_w.head<3>();
    const Eigen::Vector3d vel_ang_err_w = ee_vel_lwa.angular() - impl_->target_vel_w.tail<3>();

    const Eigen::Matrix3d R_yaw_inv = extractYawQuat(q_wb).conjugate().toRotationMatrix();
    const Eigen::Vector3d pos_err_h = R_yaw_inv * pos_err_w;
    const Eigen::Vector3d ori_err_h = R_yaw_inv * rot_err_w;
    const Eigen::Vector3d vel_lin_err_h = R_yaw_inv * vel_lin_err_w;
    const Eigen::Vector3d vel_ang_err_h = R_yaw_inv * vel_ang_err_w;

    const double phi = std::fmod(impl_->gait_time_s / std::max(impl_->cfg.gait_period_sec, 1.0e-3), 1.0);
    const bool gait_moving = cmd_speed > impl_->cfg.gait_moving_threshold;
    const double gait_s = gait_moving ? std::sin(2.0 * kPi * phi) : 0.0;
    const double gait_c = gait_moving ? std::cos(2.0 * kPi * phi) : 0.0;
    impl_->gait_time_s += dt;

    if (out_tray_obs_19)
    {
        out_tray_obs_19->resize(kTrayObsDim);
        (*out_tray_obs_19)[0] = static_cast<float>(gait_s);
        (*out_tray_obs_19)[1] = static_cast<float>(gait_c);
        (*out_tray_obs_19)[2] = static_cast<float>(impl_->cfg.nominal_pelvis_height);
        (*out_tray_obs_19)[3] = static_cast<float>(pelvis_h - impl_->cfg.nominal_pelvis_height);
        (*out_tray_obs_19)[4] = 0.0f;
        (*out_tray_obs_19)[5] = 0.0f;
        (*out_tray_obs_19)[6] = 0.0f;
        (*out_tray_obs_19)[7] = static_cast<float>(pos_err_h.x());
        (*out_tray_obs_19)[8] = static_cast<float>(pos_err_h.y());
        (*out_tray_obs_19)[9] = static_cast<float>(pos_err_h.z());
        (*out_tray_obs_19)[10] = static_cast<float>(ori_err_h.x());
        (*out_tray_obs_19)[11] = static_cast<float>(ori_err_h.y());
        (*out_tray_obs_19)[12] = static_cast<float>(ori_err_h.z());
        (*out_tray_obs_19)[13] = static_cast<float>(vel_lin_err_h.x());
        (*out_tray_obs_19)[14] = static_cast<float>(vel_lin_err_h.y());
        (*out_tray_obs_19)[15] = static_cast<float>(vel_lin_err_h.z());
        (*out_tray_obs_19)[16] = static_cast<float>(vel_ang_err_h.x());
        (*out_tray_obs_19)[17] = static_cast<float>(vel_ang_err_h.y());
        (*out_tray_obs_19)[18] = static_cast<float>(vel_ang_err_h.z());
    }

    impl_->telemetry.ee_pos_w = {ee_pos_w.x(), ee_pos_w.y(), ee_pos_w.z()};
    impl_->telemetry.target_pos_w = {impl_->target_pos_w.x(), impl_->target_pos_w.y(), impl_->target_pos_w.z()};
    impl_->telemetry.pos_err_mm = pos_err_w.norm() * 1000.0;
    impl_->telemetry.z_err_mm = std::fabs(pos_err_w.z()) * 1000.0;
    const double tray_z_world_z = std::clamp(ee_rot_w(2, 2), -1.0, 1.0);
    impl_->telemetry.tilt_deg = std::acos(tray_z_world_z) * (180.0 / kPi);
    impl_->telemetry.pelvis_height = pelvis_h;
}

void IIWbcInertialImpedance::processUpperActions(const std::vector<float> &policy_action_33)
{
    if (!impl_->configured)
    {
        throw std::runtime_error("IIWbcInertialImpedance::processUpperActions called before configure()");
    }
    if (policy_action_33.size() < kPolicyActionDim)
    {
        throw std::runtime_error("IIWbcInertialImpedance: expected 33D policy action");
    }

    impl_->prev_tau_ff = impl_->target_tau_ff;
    impl_->prev_kp = impl_->target_kp;
    impl_->prev_kd = impl_->target_kd;
    impl_->substep_idx = 0;

    Eigen::Matrix<double, kArmJointCount, 1> raw_ff;
    for (size_t k = 0; k < kArmJointCount; ++k)
    {
        const double a_k = std::tanh(static_cast<double>(policy_action_33[kLowerActionDim + k]));
        raw_ff[static_cast<Eigen::Index>(k)] =
            a_k * impl_->cfg.ff_torque_scale * impl_->effort_limits[static_cast<Eigen::Index>(k)];
    }
    const double ff_ema = impl_->cfg.ff_ema_alpha;
    impl_->target_tau_ff = (1.0 - ff_ema) * impl_->prev_tau_ff + ff_ema * raw_ff;

    std::array<double, 4> g{};
    for (size_t j = 0; j < 4; ++j)
    {
        g[j] = 0.5 * (std::tanh(static_cast<double>(policy_action_33[kLowerActionDim + kArmJointCount + j])) + 1.0);
    }
    const double kp_xy = impl_->cfg.kp_xy_min + g[0] * (impl_->cfg.kp_xy_max - impl_->cfg.kp_xy_min);
    const double kp_z = impl_->cfg.kp_z_min + g[0] * (impl_->cfg.kp_z_max - impl_->cfg.kp_z_min);
    const double kp_o = impl_->cfg.kp_ori_min + g[1] * (impl_->cfg.kp_ori_max - impl_->cfg.kp_ori_min);
    const double kd_xy = impl_->cfg.kd_xy_min + g[2] * (impl_->cfg.kd_xy_max - impl_->cfg.kd_xy_min);
    const double kd_z = impl_->cfg.kd_z_min + g[2] * (impl_->cfg.kd_z_max - impl_->cfg.kd_z_min);
    const double kd_o = impl_->cfg.kd_ori_min + g[3] * (impl_->cfg.kd_ori_max - impl_->cfg.kd_ori_min);

    Eigen::Matrix<double, 6, 1> raw_kp;
    Eigen::Matrix<double, 6, 1> raw_kd;
    raw_kp << kp_xy, kp_xy, kp_z, kp_o, kp_o, kp_o;
    raw_kd << kd_xy, kd_xy, kd_z, kd_o, kd_o, kd_o;

    const double g_ema = impl_->cfg.gain_ema_alpha;
    impl_->target_kp = (1.0 - g_ema) * impl_->prev_kp + g_ema * raw_kp;
    impl_->target_kd = (1.0 - g_ema) * impl_->prev_kd + g_ema * raw_kd;
}

std::array<float, IIWbcInertialImpedance::kArmJointCount> IIWbcInertialImpedance::computeSubstepTorques(
    double dt_substep,
    const std::vector<float> &q_global,
    const std::vector<float> &dq_global,
    const std::array<float, 3> &base_pos_w,
    const std::array<float, 4> &base_quat_xyzw,
    const std::array<float, 3> &base_lin_vel_b,
    const std::array<float, 3> &base_ang_vel_b)
{
    if (!impl_->configured)
    {
        throw std::runtime_error("IIWbcInertialImpedance::computeSubstepTorques called before configure()");
    }
    if (!impl_->initialized)
    {
        reset(q_global, dq_global, base_pos_w, base_quat_xyzw, base_lin_vel_b, base_ang_vel_b);
    }

    const double sub_dt = (std::isfinite(dt_substep) && dt_substep > 0.0) ? std::min(dt_substep, 0.02) : 0.002;

    ++impl_->substep_idx;
    const double alpha = impl_->cfg.interpolate_substeps
        ? std::min(static_cast<double>(impl_->substep_idx) / static_cast<double>(impl_->decimation), 1.0)
        : 1.0;

    const Eigen::Matrix<double, kArmJointCount, 1> tau_ff =
        (1.0 - alpha) * impl_->prev_tau_ff + alpha * impl_->target_tau_ff;
    const Eigen::Matrix<double, 6, 1> kp_vec =
        (1.0 - alpha) * impl_->prev_kp + alpha * impl_->target_kp;
    const Eigen::Matrix<double, 6, 1> kd_vec =
        (1.0 - alpha) * impl_->prev_kd + alpha * impl_->target_kd;

    impl_->updateKinematics(
        sub_dt, q_global, dq_global, base_pos_w, base_quat_xyzw, base_lin_vel_b, base_ang_vel_b,
        nullptr, nullptr, nullptr, nullptr);

    impl_->J_full.setZero();
    pinocchio::computeJointJacobians(impl_->model, impl_->data, impl_->q_pin);
    pinocchio::getFrameJacobian(
        impl_->model, impl_->data, impl_->tray_frame_id, pinocchio::LOCAL_WORLD_ALIGNED, impl_->J_full);

    for (size_t k = 0; k < kArmJointCount; ++k)
    {
        impl_->J_arm.col(static_cast<Eigen::Index>(k)) = impl_->J_full.col(impl_->arm_pin_v[k]);
    }

    const pinocchio::SE3 &ee_pose = impl_->data.oMf[impl_->tray_frame_id];
    const pinocchio::Motion ee_vel_lwa = pinocchio::getFrameVelocity(
        impl_->model, impl_->data, impl_->tray_frame_id, pinocchio::LOCAL_WORLD_ALIGNED);

    Eigen::Matrix<double, 6, 1> pose_err;
    pose_err.head<3>() = impl_->target_pos_w - ee_pose.translation();
    pose_err.tail<3>() = computeRotErrorWorld(ee_pose.rotation(), impl_->target_rot_w);

    Eigen::Matrix<double, 6, 1> ee_vel_w;
    ee_vel_w.head<3>() = ee_vel_lwa.linear();
    ee_vel_w.tail<3>() = ee_vel_lwa.angular();
    const Eigen::Matrix<double, 6, 1> vel_err = ee_vel_w - impl_->target_vel_w;

    Eigen::Matrix<double, 6, 1> wrench = kp_vec.cwiseProduct(pose_err) - kd_vec.cwiseProduct(vel_err);
    if (impl_->cfg.use_leaky_integral)
    {
        const double decay = std::max(0.0, 1.0 - impl_->cfg.integral_leak_rate * sub_dt);
        impl_->int_wrench = decay * impl_->int_wrench + impl_->ki_vec.cwiseProduct(pose_err) * sub_dt;
        for (Eigen::Index r = 0; r < 6; ++r)
        {
            impl_->int_wrench[r] = std::clamp(impl_->int_wrench[r], -impl_->int_clip[r], impl_->int_clip[r]);
        }
        wrench += impl_->int_wrench;
    }

    Eigen::Matrix<double, kArmJointCount, 1> tau = impl_->J_arm.transpose() * wrench + tau_ff;

    if (impl_->cfg.use_nominal_arm_gravity)
    {
        const Eigen::VectorXd &g_full = pinocchio::computeGeneralizedGravity(impl_->model, impl_->data, impl_->q_pin);
        for (size_t k = 0; k < kArmJointCount; ++k)
        {
            tau[static_cast<Eigen::Index>(k)] += g_full[impl_->arm_pin_v[k]];
        }
    }

    Eigen::Matrix<double, kArmJointCount, 1> q_a = Eigen::Matrix<double, kArmJointCount, 1>::Zero();
    Eigen::Matrix<double, kArmJointCount, 1> dq_a = Eigen::Matrix<double, kArmJointCount, 1>::Zero();
    for (size_t k = 0; k < kArmJointCount; ++k)
    {
        const size_t gi = static_cast<size_t>(impl_->arm_global_idx[k]);
        if (gi < q_global.size())
        {
            q_a[static_cast<Eigen::Index>(k)] = static_cast<double>(q_global[gi]);
        }
        if (gi < dq_global.size())
        {
            dq_a[static_cast<Eigen::Index>(k)] = static_cast<double>(dq_global[gi]);
        }
    }

    if (impl_->cfg.nullspace_kp > 0.0 || impl_->cfg.nullspace_kd > 0.0)
    {
        const Eigen::Matrix<double, kArmJointCount, 1> tau_0 =
            impl_->cfg.nullspace_kp * (impl_->q_nom_arm - q_a) - impl_->cfg.nullspace_kd * dq_a;
        Eigen::Matrix<double, 6, 6> JJt = impl_->J_arm * impl_->J_arm.transpose();
        const double lam2 = impl_->cfg.nullspace_damping * impl_->cfg.nullspace_damping;
        JJt.diagonal().array() += lam2;
        const Eigen::Matrix<double, 6, 1> proj = JJt.ldlt().solve(impl_->J_arm * tau_0);
        tau += tau_0 - impl_->J_arm.transpose() * proj;
    }

    tau -= impl_->passive_damping.cwiseProduct(dq_a);

    std::array<float, kArmJointCount> out_tau{};
    for (size_t k = 0; k < kArmJointCount; ++k)
    {
        const double lim = impl_->effort_limits[static_cast<Eigen::Index>(k)];
        const double val = std::isfinite(tau[static_cast<Eigen::Index>(k)])
            ? std::clamp(tau[static_cast<Eigen::Index>(k)], -lim, lim)
            : 0.0;
        out_tau[k] = static_cast<float>(val);
    }
    return out_tau;
}

IIWbcTelemetry IIWbcInertialImpedance::latestTelemetry() const
{
    return impl_->telemetry;
}

} // namespace rl_master
