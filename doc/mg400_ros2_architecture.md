---
status: plan
---

# MG400 ROS 2 Architecture

Each `MG400Node` connects one MG400 to ROS 2. The node hosts service and
action plugins and publishes feedback on topics. All plugins share the
node's `MG400Interface`.

The diagram shows how commands reach the MG400 Firmware and how feedback
returns to the driver. The dashed outline indicates that
`AdditionalCalculator` is optional.

<p align="center">
  <img src="./fig/mg400_ros2_architecture.svg" width="80%">
</p>

## Driver lifecycle

During configuration, `MG400Node` creates `MG400Interface` and loads the
selected plugins through `pluginlib`. Each plugin registers its own
service or action server.

Activation opens the TCP connections and starts periodic publication.
Deactivation closes the connections and ends the active control session.

## Commands and feedback

`MG400Interface` manages three TCP channels. Motion plugins and topic
publishers share the same feedback stream.

| Channel           | Data flow                                                                                   |
| ----------------- | ------------------------------------------------------------------------------------------- |
| Dashboard         | `DashboardCommander` sends requests and parses firmware replies.                            |
| Motion            | `MotionCommander` sends commands. Action servers use feedback to track progress.            |
| Realtime feedback | `RealtimeFeedbackTcpInterface` receives joint measurements, robot mode and other telemetry. |

The MG400 Firmware reports `RobotMode`. Within `MG400Interface`,
`ControlModeManager` determines `ControlMode` from the active session.
Before accepting a request, motion plugins ask `MG400Interface` to check
the connection, realtime feedback and both modes.
See _Robot Mode and Control Mode_ for the session rules and mode
transitions.

### Additional calculators

`MG400Node` registers optional calculators with
`RealtimeFeedbackTcpInterface`. Each `AdditionalCalculator` derives a
result from incoming feedback. Motion plugins and topic publishers can
use the original feedback and calculated results independently.

| Calculator               | Result                              | ROS 2 topic      |
| ------------------------ | ----------------------------------- | ---------------- |
| `ExternalForceEstimator` | Estimated external force and torque | `external_force` |

## Plugins

The `dashboard_api_plugins` and `motion_api_plugins` parameters select
which plugins `MG400Node` loads. The tables omit the `mg400_plugin::`
prefix from class names.

### Dashboard

Each dashboard plugin exposes a ROS 2 service. The node defaults select a
subset of these plugins.

| Plugin              | Service               | Loaded by default |
| ------------------- | --------------------- | ----------------- |
| `AccJ`              | `acc_j`               | No                |
| `AccL`              | `acc_l`               | No                |
| `Arch`              | `arch`                | No                |
| `ClearError`        | `clear_error`         | Yes               |
| `CP`                | `cp`                  | No                |
| `DI`                | `di`                  | No                |
| `DisableRobot`      | `disable_robot`       | Yes               |
| `DO`                | `do`                  | No                |
| `EmergencyStop`     | `emergency_stop`      | Yes               |
| `EnableRobot`       | `enable_robot`        | Yes               |
| `GetAngle`          | `get_angle`           | No                |
| `GetErrorID`        | `get_error_id`        | Yes               |
| `GetPose`           | `get_pose`            | No                |
| `InverseSolution`   | `inverse_solution`    | Yes               |
| `PayLoad`           | `pay_load`            | Yes               |
| `PositiveSolution`  | `positive_solution`   | Yes               |
| `ResetRobot`        | `reset_robot`         | Yes               |
| `RobotMode`         | `robot_mode`          | No                |
| `SetCollisionLevel` | `set_collision_level` | Yes               |
| `SpeedFactor`       | `speed_factor`        | Yes               |
| `SpeedJ`            | `speed_j`             | No                |
| `SpeedL`            | `speed_l`             | No                |
| `Tool`              | `tool`                | No                |
| `ToolDI`            | `tool_di`             | Yes               |
| `ToolDOExecute`     | `tool_do_execute`     | Yes               |
| `User`              | `user`                | No                |

### Motion

`MG400Node` loads all motion plugins by default.

| Plugin         | ROS 2 endpoint  | Type    |
| -------------- | --------------- | ------- |
| `CommandQueue` | `command_queue` | Action  |
| `JointMovJ`    | `joint_mov_j`   | Action  |
| `MoveJog`      | `move_jog`      | Service |
| `MovJ`         | `mov_j`         | Action  |
| `MovJIO`       | `mov_jio`       | Action  |
| `MovL`         | `mov_l`         | Action  |
| `MovLIO`       | `mov_lio`       | Action  |
