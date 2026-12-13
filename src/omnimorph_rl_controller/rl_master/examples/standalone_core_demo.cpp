// Standalone Zero-ROS Pure-C++ Demo of OmniMorph Core
// Demonstrates: RobotHAL (12-DoF quadruped) + DepthHistoryPipeline +
// ObservationTermRegistry + AsyncPolicyExecutor + SafetySupervisor.

#include <chrono>
#include <cmath>
#include <iostream>
#include <thread>
#include <vector>

#include "rl_master/hal/robot_hal.h"
#include "rl_master/observation_term_registry.h"
#include "rl_master/perception/depth_pipeline.h"
#include "rl_master/rl_protocol.h"
#include "rl_master/runtime/async_policy_executor.h"
#include "rl_master/runtime/safety_supervisor.h"

int main()
{
    using namespace rl_master;

    // 1. Acquire a 12-DoF quadruped HAL from HalRegistry (no ROS required)
    auto hal = hal::HalRegistry::instance().create("mock", 12);
    hal->connect();
    std::cout << "[demo] Connected HAL='" << hal->halId()
              << "' actuators=" << hal->actuatorCount() << std::endl;

    // 2. Configure unified C++ depth preprocessing pipeline
    perception::DepthPreprocessConfig depth_cfg;
    depth_cfg.src_width = 64;
    depth_cfg.src_height = 36;
    depth_cfg.out_width = 32;
    depth_cfg.out_height = 18;
    depth_cfg.history_length = 4;
    perception::DepthHistoryPipeline depth_pipe(depth_cfg);

    std::vector<float> fake_depth(64 * 36, 1.25f);
    std::vector<float> depth_tensor(depth_pipe.stackedTensorElements(), 0.0f);

    // 3. Configure asynchronous policy executor (decouples inference from 500Hz RT loop)
    runtime::AsyncPolicyExecutor executor([](const runtime::AsyncStateSnapshot &snap) {
        std::vector<float> action(12, 0.0f);
        const float wave = 0.05f * std::sin(static_cast<float>(snap.seq) * 0.1f);
        for (size_t i = 0; i < action.size(); ++i)
        {
            action[i] = wave;
        }
        return action;
    });
    executor.start();

    // 4. Configure independent SafetySupervisor gate
    runtime::SafetySupervisorConfig safety_cfg;
    safety_cfg.estop_mode = "passive_damping";
    safety_cfg.default_damping_kd = 3.0f;
    safety_cfg.enable_tilt_cutoff = true;
    safety_cfg.max_tilt_rad = 1.0f;
    safety_cfg.imu_timeout_s = 0.25;
    safety_cfg.motor_feedback_timeout_s = 0.10;
    safety_cfg.max_delta_q_per_step = 0.1f;
    runtime::SafetySupervisor supervisor(safety_cfg);

    hal::RobotHardwareState state;
    hal::RobotHardwareCommand cmd;
    cmd.actuators.resize(12);
    runtime::AsyncActionPacket latest_action;

    // 5. Run 20 simulated control ticks (tick 15 injects a 90-deg fall to verify safety gate)
    for (uint64_t tick = 1; tick <= 20; ++tick)
    {
        const double now_s = monotonicTimeSec();
        hal->readState(&state);
        if (tick == 15)
        {
            const float s45 = std::sin(3.14159265f / 4.0f);
            state.imu.quat_xyzw = {s45, 0.0f, 0.0f, s45}; // 90 deg roll fault
        }

        // Feed depth frame every 5th tick
        if (tick % 5 == 1)
        {
            perception::DepthFrameView dv;
            dv.data_meters = fake_depth.data();
            dv.width = 64;
            dv.height = 36;
            dv.hardware_stamp_ns = state.stamp_ns;
            depth_pipe.pushFrame(dv);
            depth_pipe.copyStackedTensor(&depth_tensor);
        }

        executor.submitState({tick, now_s, {state.actuators[0].q}});
        executor.latestAction(&latest_action);

        for (size_t i = 0; i < 12; ++i)
        {
            cmd.actuators[i].q = (latest_action.valid && i < latest_action.action.size())
                                     ? latest_action.action[i]
                                     : 0.0f;
            cmd.actuators[i].dq = 0.0f;
            cmd.actuators[i].kp = 25.0f;
            cmd.actuators[i].kd = 0.5f;
            cmd.actuators[i].tau_ff = 0.0f;
            cmd.actuators[i].mode = hal::ActuatorMode::kMitPd;
        }

        const auto verdict = supervisor.supervise(now_s, state, now_s, now_s, now_s, &cmd);
        hal->writeCommand(cmd);

        if (tick == 1 || tick == 15 || tick == 20)
        {
            std::cout << "[demo] tick=" << tick
                      << " safe=" << (verdict.safe ? "true" : "false")
                      << " code=" << runtime::safetyViolationName(verdict.code)
                      << " actuator0_kp=" << cmd.actuators[0].kp
                      << " actuator0_kd=" << cmd.actuators[0].kd << std::endl;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }

    executor.stop();
    hal->disconnect();
    std::cout << "[demo] Completed cleanly. Inferences=" << executor.completedInferences() << std::endl;
    return supervisor.isLatchedEstop() ? 0 : 1;
}
