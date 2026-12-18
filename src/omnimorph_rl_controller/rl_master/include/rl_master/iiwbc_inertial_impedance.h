#ifndef RL_MASTER_IIWBC_INERTIAL_IMPEDANCE_H
#define RL_MASTER_IIWBC_INERTIAL_IMPEDANCE_H

#include <array>
#include <memory>
#include <string>
#include <vector>

namespace rl_master
{

struct IIWbcConfig
{
    // Exact converged II-WBC v4.1 parameters (hard_terrain_sota_cfg.py).
    double kp_xy_min = 45.0;
    double kp_xy_max = 140.0;
    double kp_z_min = 95.0;
    double kp_z_max = 210.0;
    double kp_ori_min = 7.0;
    double kp_ori_max = 15.0;

    double kd_xy_min = 9.0;
    double kd_xy_max = 20.0;
    double kd_z_min = 14.0;
    double kd_z_max = 26.0;
    double kd_ori_min = 0.48;
    double kd_ori_max = 0.92;

    double ff_torque_scale = 0.18;
    double ff_ema_alpha = 0.35;
    double gain_ema_alpha = 0.25;
    bool interpolate_substeps = true;

    bool use_leaky_integral = true;
    std::array<double, 3> ki_pos = {0.0, 0.0, 95.0};
    std::array<double, 3> ki_ori = {8.0, 8.0, 0.0};
    double integral_leak_rate = 2.0;
    double integral_force_clip = 16.0;
    double integral_torque_clip = 1.5;

    bool use_nominal_arm_gravity = true;
    double nullspace_kp = 4.0;
    double nullspace_kd = 0.65;
    double nullspace_damping = 0.05;

    // Passive motor viscous damping matching g1_tray.py IdealPdActuatorCfg(stiffness=0, damping=...).
    std::array<double, 7> arm_passive_damping = {0.15, 0.15, 0.15, 0.15, 0.15, 0.05, 0.05};
    std::array<double, 7> arm_effort_limits = {25.0, 25.0, 25.0, 25.0, 25.0, 5.0, 5.0};

    // World/heading anchor & gait clock parameters (StressTargetCommandCfg).
    std::array<double, 3> nominal_rel_pos = {0.270, -0.175, 0.145};
    double nominal_ee_above_ground = 0.905;
    double nominal_pelvis_height = 0.76;
    double ground_z_tau = 0.75;
    double max_horizontal_anchor_drift = 0.16;
    double stationary_cmd_threshold = 0.04;
    double gait_period_sec = 0.78;
    double gait_moving_threshold = 0.06;
    double soft_start_duration_sec = 0.8;

    // Tray site on right_wrist_yaw_link (exact match to g1_tray.py).
    std::array<double, 3> tray_site_pos = {0.095, 0.040, 0.0};
    std::array<double, 4> tray_site_quat_wxyz = {0.7071067811865476, -0.7071067811865476, 0.0, 0.0};

    // Foot sites on left/right_ankle_roll_link (exact match to mjlab g1.xml).
    std::array<double, 3> foot_site_pos = {0.04, 0.0, -0.037};
    // IMU site offset in pelvis body frame (exact match to mjlab g1.xml).
    std::array<double, 3> imu_in_pelvis_pos = {0.04525, 0.0, -0.08339};
};

struct IIWbcTelemetry
{
    std::array<double, 3> ee_pos_w = {0.0, 0.0, 0.0};
    std::array<double, 3> target_pos_w = {0.0, 0.0, 0.0};
    double pos_err_mm = 0.0;
    double z_err_mm = 0.0;
    double tilt_deg = 0.0;
    double pelvis_height = 0.0;
};

class IIWbcInertialImpedance
{
public:
    static constexpr size_t kArmJointCount = 7;
    static constexpr size_t kPolicyActionDim = 33;
    static constexpr size_t kLowerActionDim = 22;
    static constexpr size_t kTrayObsDim = 19;

    IIWbcInertialImpedance();
    ~IIWbcInertialImpedance();

    void configure(
        const std::string &urdf_path,
        const std::vector<std::string> &joint_order,
        const std::vector<float> &default_joint_angles,
        int solver_hz,
        int policy_hz,
        const IIWbcConfig &cfg = IIWbcConfig{});

    bool isConfigured() const;
    const std::array<int, kArmJointCount> &armGlobalIndices() const;

    void reset(
        const std::vector<float> &q_global,
        const std::vector<float> &dq_global,
        const std::array<float, 3> &base_pos_w,
        const std::array<float, 4> &base_quat_xyzw,
        const std::array<float, 3> &base_lin_vel_b,
        const std::array<float, 3> &base_ang_vel_b);

    // Called at policy rate (50 Hz) before ONNX inference.
    void updatePolicyTick(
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
        std::vector<float> *out_tray_obs_19);

    // Called at policy rate (50 Hz) right after ONNX inference returns 33D action.
    void processUpperActions(const std::vector<float> &policy_action_33);

    // Called at solver rate (500 Hz) to compute pure right-arm joint torques (Nm).
    std::array<float, kArmJointCount> computeSubstepTorques(
        double dt_substep,
        const std::vector<float> &q_global,
        const std::vector<float> &dq_global,
        const std::array<float, 3> &base_pos_w,
        const std::array<float, 4> &base_quat_xyzw,
        const std::array<float, 3> &base_lin_vel_b,
        const std::array<float, 3> &base_ang_vel_b);

    IIWbcTelemetry latestTelemetry() const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace rl_master

#endif // RL_MASTER_IIWBC_INERTIAL_IMPEDANCE_H
