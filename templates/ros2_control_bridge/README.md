# Bridging `ros2_control` Robots to OmniMorph Runtime

If your robot already exposes a `ros2_control` hardware interface (`JointStateBroadcaster` +
`ForwardCommandController` or a custom `ControllerInterface`), you can host `omnimorph_core`
directly inside a single `ros2_control` controller plugin with **zero extra DDS hops**:

1. **Link `rl_master::omnimorph_core`** in your `ros2_control` controller package's `CMakeLists.txt`.
2. **In `on_configure()`**:
   - Load your `rl_master::PolicyBundle` (or legacy `ModeProfileRegistry`) and initialize `rl_master::runtime::SafetySupervisor` + `rl_master::runtime::AsyncPolicyExecutor`.
3. **In `update(time, period)`** (real-time `ros2_control` loop):
   - Read `state_interfaces_` (`position`, `velocity`, `effort`) and IMU sensor interfaces into a preallocated `rl_master::hal::RobotHardwareState`.
   - Call `executor.submitState(...)` and `executor.latestAction(&pkt)` (non-blocking, O(1)).
   - Run `supervisor.supervise(...)` on the resulting `RobotHardwareCommand` — guaranteeing automatic `PASSIVE_DAMPING` on tilt, NaN, or watchdog timeout.
   - Write sanitized targets into `command_interfaces_`.
4. **In `on_deactivate()`**:
   - Trigger `supervisor.triggerEstop("controller deactivated")` so motors smoothly enter passive damping instead of snapping or holding stiffly.
