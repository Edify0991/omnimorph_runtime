#include "rl_master/iiwbc_inertial_impedance.h"

#include <cmath>
#include <iomanip>
#include <iostream>
#include <string>
#include <vector>

int main(int argc, char **argv)
{
    const std::string urdf_path = (argc > 1)
        ? argv[1]
        : "/home/user/wmd/omnimorph_runtime/artifacts/iiwbc_g1_tray/g1_rubber_hands.urdf";

    const std::vector<std::string> joint_order = {
        "left_hip_pitch_joint", "left_hip_roll_joint", "left_hip_yaw_joint",
        "left_knee_joint", "left_ankle_pitch_joint", "left_ankle_roll_joint",
        "right_hip_pitch_joint", "right_hip_roll_joint", "right_hip_yaw_joint",
        "right_knee_joint", "right_ankle_pitch_joint", "right_ankle_roll_joint",
        "waist_yaw_joint", "waist_roll_joint", "waist_pitch_joint",
        "left_shoulder_pitch_joint", "left_shoulder_roll_joint", "left_shoulder_yaw_joint",
        "left_elbow_joint", "left_wrist_roll_joint", "left_wrist_pitch_joint", "left_wrist_yaw_joint",
        "right_shoulder_pitch_joint", "right_shoulder_roll_joint", "right_shoulder_yaw_joint",
        "right_elbow_joint", "right_wrist_roll_joint", "right_wrist_pitch_joint", "right_wrist_yaw_joint",
    };

    std::vector<float> default_q(29, 0.0f);
    default_q[0] = -0.312f; default_q[3] = 0.669f; default_q[4] = -0.363f;
    default_q[6] = -0.312f; default_q[9] = 0.669f; default_q[10] = -0.363f;
    default_q[15] = 0.20f; default_q[16] = 0.20f; default_q[18] = 0.55f;
    default_q[22] = 0.12f; default_q[23] = -0.08f; default_q[25] = -0.12f; default_q[26] = 1.65f;

    rl_master::IIWbcInertialImpedance engine;
    rl_master::IIWbcConfig pcfg; pcfg.soft_start_duration_sec = 0.0;
    engine.configure(urdf_path, joint_order, default_q, 500, 50, pcfg);

    // Deterministic non-trivial test state
    std::vector<float> q = default_q;
    q[22] += 0.08f; q[23] -= 0.05f; q[24] += 0.04f; q[25] += 0.10f;
    q[26] -= 0.06f; q[27] += 0.03f; q[28] -= 0.04f;
    std::vector<float> dq(29, 0.0f);
    dq[22] = 0.15f; dq[23] = -0.12f; dq[24] = 0.08f; dq[25] = -0.20f;
    dq[26] = 0.10f; dq[27] = -0.05f; dq[28] = 0.07f;

    const std::array<float, 3> base_pos_w = {0.10f, -0.20f, 0.74f};
    const float qx = 0.02f, qy = -0.03f, qz = 0.25f;
    const float qw = std::sqrt(1.0f - qx * qx - qy * qy - qz * qz);
    const std::array<float, 4> base_quat_xyzw = {qx, qy, qz, qw};
    const std::array<float, 3> base_lin_vel_b = {0.42f, -0.08f, -0.12f};
    const std::array<float, 3> base_ang_vel_b = {0.06f, -0.11f, 0.18f};

    engine.reset(q, dq, base_pos_w, base_quat_xyzw, base_lin_vel_b, base_ang_vel_b);

    std::vector<float> imu_lin_vel_b, tray_obs_19;
    engine.updatePolicyTick(
        0.02, q, dq, base_pos_w, base_quat_xyzw, base_lin_vel_b, base_ang_vel_b,
        0.45f, 0.05f, 0.10f, &imu_lin_vel_b, &tray_obs_19);

    std::vector<float> act(33, 0.0f);
    act[22] = 0.30f; act[23] = -0.25f; act[24] = 0.15f; act[25] = -0.40f;
    act[26] = 0.10f; act[27] = -0.20f; act[28] = 0.05f;
    act[29] = 0.50f; act[30] = -0.20f; act[31] = 0.30f; act[32] = -0.10f;
    engine.processUpperActions(act);

    std::array<float, 7> tau_s1{}, tau_s10{};
    for (int s = 1; s <= 10; ++s)
    {
        auto tau = engine.computeSubstepTorques(
            0.002, q, dq, base_pos_w, base_quat_xyzw, base_lin_vel_b, base_ang_vel_b);
        if (s == 1) tau_s1 = tau;
        if (s == 10) tau_s10 = tau;
    }

    std::cout << std::fixed << std::setprecision(7);
    std::cout << "IMU_LIN_VEL";
    for (float v : imu_lin_vel_b) std::cout << " " << v;
    std::cout << "\nTRAY_OBS";
    for (float v : tray_obs_19) std::cout << " " << v;
    std::cout << "\nTAU_SUB1";
    for (float v : tau_s1) std::cout << " " << v;
    std::cout << "\nTAU_SUB10";
    for (float v : tau_s10) std::cout << " " << v;
    std::cout << "\n";
    return 0;
}
