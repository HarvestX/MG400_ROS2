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
Deactivation closes the connections and invalidates any motion authority
held by a plugin.

## Commands and feedback

`MG400Interface` manages three TCP channels. Motion plugins and topic
publishers share the same feedback stream.

| Channel           | Data flow                                                                                   |
| ----------------- | ------------------------------------------------------------------------------------------- |
| Dashboard         | `DashboardCommander` sends requests and parses firmware replies.                            |
| Motion            | `MotionCommander` sends commands. Action servers use feedback to track progress.            |
| Realtime feedback | `RealtimeFeedbackTcpInterface` receives joint measurements, robot mode and other telemetry. |

### Additional calculators

`MG400Node` registers optional calculators with
`RealtimeFeedbackTcpInterface`. Each `AdditionalCalculator` derives a
result from incoming feedback. Motion plugins and topic publishers can
use the original feedback and calculated results independently.

| Calculator               | Result                              | ROS 2 topic      |
| ------------------------ | ----------------------------------- | ---------------- |
| `ExternalForceEstimator` | Estimated external force and torque | `external_force` |

## Motion Authority

**Motion authority** is the exclusive right to send motion commands to
the MG400 through the driver. Each `MG400Interface` grants this right to
one operation at a time. Dashboard commands do not require motion authority.

Clients request moves and jogs through ROS 2 actions and services. The
motion plugins acquire and release authority and manage the authority ID
on the client's behalf.

### Motion types

`MotionType` groups operations by how plugins acquire, hold, and release
authority. The table lists the motion types and their commands.

| MotionType | Meaning                       | Commands                                                        |
| ---------- | ----------------------------- | --------------------------------------------------------------- |
| `NONE`     | No operation holds authority. | —                                                               |
| `MOVE`     | Move to one or more targets.  | `MovJ`, `MovL`, `JointMovJ`, `MovJIO`, `MovLIO`, `CommandQueue` |
| `JOG`      | Jog the robot.                | `MoveJog`                                                       |
| `SERVO_J`  | Stream joint targets.         | `ServoJ`                                                        |

The diagram shows how the active motion type changes when a plugin
acquires or releases authority. A plugin cannot request `NONE`.
While a plugin holds authority, the driver rejects other requests to
acquire it, even for the same motion type.

<p align="center">
  <img src="./fig/motion_authority.svg" width="60%">
</p>

### Acquiring, holding, and releasing authority

The table shows how long a plugin holds authority for each motion type.

| MotionType | Acquire            | Hold                                                           | Release                                             |
| ---------- | ------------------ | -------------------------------------------------------------- | --------------------------------------------------- |
| `MOVE`     | At goal acceptance | For the entire action, including the wait for motion to finish | When the goal succeeds, aborts, or is canceled      |
| `JOG`      | At jog start       | Throughout the jog, including after the service returns        | When the plugin successfully sends the stop command |
| `SERVO_J`  | On client request  | Across all targets, including the intervals between them       | When the client requests release with the same ID   |

**The plugin acquires authority before accepting a `MOVE` goal.**
In `handle_goal()`, it validates the goal and tries to acquire authority.
If acquisition fails, the plugin returns `REJECT`. Otherwise, it binds
the authority to the goal and returns `ACCEPT_AND_EXECUTE`.

**The `ServoJ` plugin holds `SERVO_J` authority between targets.**
When the robot is in `ENABLE`, the client calls `acquire_servo_j_authority`.
On success, the service returns the authority UUID in `id`. The client
uses the same `id` for each `servo_j` target and for `release_servo_j_authority`.
The plugin rejects mismatched IDs and retains authority.

### Identifying motion authority

A `JointMovJ` goal and a subsequent `CommandQueue` goal both use `MOVE`.
The driver assigns a new ID each time it grants authority. This prevents
a late release request from the first goal from affecting the second.

Each `MotionAuthority` has two fields.

| Field  | Type         | Meaning                                           |
| ------ | ------------ | ------------------------------------------------- |
| `id`   | `UUID`       | A UUIDv4 that identifies this grant of authority. |
| `type` | `MotionType` | The motion type, excluding `NONE`.                |

Plugins acquire and release authority through `MG400Interface`.

1. To **acquire** authority, the plugin specifies a `MotionType`.
   Once it verifies the connection and realtime feedback, `MG400Interface`
   calls `MotionAuthorityManager::tryAcquire()`. The manager checks
   availability and grants authority in one atomic operation. On success,
   the plugin receives a `MotionAuthority`.
2. While **holding** authority, the plugin keeps its `MotionAuthority`
   for the entire operation and sends commands directly through
   `MotionCommander`. The manager rejects competing requests for authority.
3. To **release** authority, the plugin supplies the same `MotionAuthority`.
   `MG400Interface` calls `MotionAuthorityManager::release()`, which
   releases authority only if both `id` and `type` match the active grant.

Deactivating the driver invalidates the active grant. After reconnecting,
the plugin must acquire authority again before resuming motion.

## Plugins

### Action goal acceptance

When a motion plugin receives a `MOVE` goal, it takes the following
steps in `handle_goal()`.

1. It validates the goal and checks that `RobotMode` is `ENABLE`.
   If either check fails, it returns `REJECT`.
2. It requests `MOVE` authority from `MG400Interface`.
   If it cannot acquire authority, it returns `REJECT`.
3. It binds the authority to the goal and returns `ACCEPT_AND_EXECUTE`.

### Action success criteria

After accepting a `MOVE` goal, the motion plugin takes the following steps.

1. It retains motion authority while sending the commands required for the goal.
2. It uses realtime feedback to check whether its completion criteria are met.
3. Once all motions are complete, it marks the goal as `SUCCEEDED` and
   releases motion authority.

### Available plugins

The `dashboard_api_plugins` and `motion_api_plugins` parameters select
which plugins `MG400Node` loads. The tables omit the `mg400_plugin::`
prefix from class names.

#### Dashboard

| Plugin              | ROS 2 endpoint        | Type    | Loaded by default |
| ------------------- | --------------------- | ------- | ----------------- |
| `AccJ`              | `acc_j`               | Service | No                |
| `AccL`              | `acc_l`               | Service | No                |
| `Arch`              | `arch`                | Service | No                |
| `ClearError`        | `clear_error`         | Service | Yes               |
| `CP`                | `cp`                  | Service | No                |
| `DI`                | `di`                  | Service | No                |
| `DisableRobot`      | `disable_robot`       | Service | Yes               |
| `DO`                | `do`                  | Service | No                |
| `EmergencyStop`     | `emergency_stop`      | Service | Yes               |
| `EnableRobot`       | `enable_robot`        | Service | Yes               |
| `GetAngle`          | `get_angle`           | Service | No                |
| `GetErrorID`        | `get_error_id`        | Service | Yes               |
| `GetPose`           | `get_pose`            | Service | No                |
| `InverseSolution`   | `inverse_solution`    | Service | Yes               |
| `PayLoad`           | `pay_load`            | Service | Yes               |
| `PositiveSolution`  | `positive_solution`   | Service | Yes               |
| `ResetRobot`        | `reset_robot`         | Service | Yes               |
| `RobotMode`         | `robot_mode`          | Service | No                |
| `SetCollisionLevel` | `set_collision_level` | Service | Yes               |
| `SpeedFactor`       | `speed_factor`        | Service | Yes               |
| `SpeedJ`            | `speed_j`             | Service | No                |
| `SpeedL`            | `speed_l`             | Service | No                |
| `Tool`              | `tool`                | Service | No                |
| `ToolDI`            | `tool_di`             | Service | Yes               |
| `ToolDOExecute`     | `tool_do_execute`     | Service | Yes               |
| `User`              | `user`                | Service | No                |

#### Motion

| Plugin         | ROS 2 endpoint              | Type    | Loaded by default |
| -------------- | --------------------------- | ------- | ----------------- |
| `CommandQueue` | `command_queue`             | Action  | Yes               |
| `JointMovJ`    | `joint_mov_j`               | Action  | Yes               |
| `MoveJog`      | `move_jog`                  | Service | Yes               |
| `MovJ`         | `mov_j`                     | Action  | Yes               |
| `MovJIO`       | `mov_jio`                   | Action  | Yes               |
| `MovL`         | `mov_l`                     | Action  | Yes               |
| `MovLIO`       | `mov_lio`                   | Action  | Yes               |
| `ServoJ`       | `acquire_servo_j_authority` | Service | Yes               |
| `ServoJ`       | `servo_j`                   | Topic   | Yes               |
| `ServoJ`       | `release_servo_j_authority` | Service | Yes               |
