# MG400 Specifications

The [Dobot MG400](https://www.dobot-robots.com/products/desktop-four-axis/mg400.html)
is a four-axis robot with a working radius of 440 mm.
MG400_ROS2 requires firmware version 1.7 or later.

## TCP/IP interface

The driver's `ip_address` parameter defaults to `192.168.1.6`, the fixed
address of LAN1. LAN2 has a configurable address that defaults to
`192.168.2.6`.

MG400_ROS2 uses three ports from Dobot's
[four-axis TCP/IP protocol](https://github.com/Dobot-Arm/TCP-IP-Protocol-4AXis).

| Port    | Channel           | Purpose                                                         |
| ------- | ----------------- | --------------------------------------------------------------- |
| `29999` | Dashboard         | Configure the robot, query its status, and control digital I/O. |
| `30003` | Motion            | Send motion commands to the robot.                              |
| `30004` | Realtime feedback | Receive robot mode, joint angles, currents, and I/O states.     |

## Robot mode

The MG400 firmware reports its operating mode in each realtime feedback
frame. The `robot_mode` topic publishes the numeric value of `RobotMode`.
The table lists the modes recognized by MG400_ROS2.

| RobotMode                    | Meaning                                               | Value |
| ---------------------------- | ----------------------------------------------------- | ----: |
| `INIT`                       | The robot is initializing.                            |     1 |
| `BRAKE_OPEN` (feedback only) | The firmware reports brake release.                   |     2 |
| `DISABLED`                   | The robot is disabled.                                |     4 |
| `ENABLE`                     | The robot is enabled and idle.                        |     5 |
| `BACKDRIVE` (feedback only)  | The arm is in hand-guiding (drag) mode.               |     6 |
| `RUNNING`                    | The robot is executing a motion or running a project. |     7 |
| `RECORDING` (feedback only)  | The robot is recording a trajectory.                  |     8 |
| `ERROR`                      | One or more alarms remain active.                     |     9 |
| `PAUSE` (feedback only)      | A motion or project is paused.                        |    10 |
| `JOG`                        | The robot is moving under a jog command.              |    11 |

The driver reports modes marked **feedback only** but provides no ROS 2
commands to enter or leave them. The MG400 handles these modes locally,
including through scripts running on the robot.

The diagram shows the typical startup sequence and the two motion paths
from `ENABLE`. The robot returns to `ENABLE` when a move or jog ends.
An alarm can interrupt either path or occur during startup.

<p align="center">
  <img src="./fig/robot_modes.svg" width="60%">
</p>

### Alarms

An active alarm takes priority over all other modes. When `RobotMode`
is `ERROR`, call `get_error_id` to read the alarm codes. The response
groups firmware alarms in `error_ids.controller` and `error_ids.servo`.
The separate `error_id` field reports whether the query succeeded.

## Joint angles

Joint commands and feedback use four angles in the order J1, J2, J3, J4.
The TCP/IP protocol uses degrees. The `JointMovJ` action and the
`joint_states` topic use radians.

The ROS 2 model uses eight joint positions to represent the parallel
linkage. To recover the four physical angles from `joint_states`, look
up the joint names in the table. The names omit the optional prefix.

| Axis | Nominal travel | Joint name   |
| ---- | -------------- | ------------ |
| J1   | −160° to 160°  | `mg400_j1`   |
| J2   | −25° to 85°    | `mg400_j2_1` |
| J3   | −25° to 105°   | `mg400_j4_2` |
| J4   | −360° to 360°  | `mg400_j5`   |

MG400_ROS2 applies additional limits when checking whether a target
is reachable. It limits `J3 − J2` to ±60° and raises the lower limit
of J2 to −19° when J3 is zero or negative. It wraps J4 to the range
−180° to 180° and checks it against ±160°. These checks apply a margin
of 1.05° inside each limit.

## Cartesian poses

The MG400 represents a pose as `(X, Y, Z, R)`. In the base coordinate
system, positive X points forward, positive Y points left, and positive
Z points up. The fourth coordinate, `R`, is rotation about Z.

The driver transforms a `PoseStamped` goal into `mg400_origin_link`.
In the ROS 2 model, this frame has the same orientation as
`mg400_base_link` and an offset of (−5, 0, 224) mm. The driver converts
the position from meters to millimeters and sends the quaternion's yaw
in degrees. Roll and pitch are fixed.

The optional `end_pose` topic reports the flange pose in
`mg400_origin_link`. The driver computes it from the measured joint
angles. Flange yaw is the sum of J1 and J4.

The **user frame** defines the reference for the target pose. The
**tool frame** defines the point on the tool that moves to that pose.
User frame 0 uses the robot base and tool frame 0 uses the flange.
MG400_ROS2 sends Cartesian moves without frame indices, so the firmware
uses the active frames. Changing either frame can change where the
same ROS 2 goal moves the tool.

## Motion commands

The table shows the target and path for each motion command used by
the ROS 2 actions and services.

| Command          | Target             | Motion                                             |
| ---------------- | ------------------ | -------------------------------------------------- |
| `JointMovJ`      | Four joint angles  | Move the joints together to their target angles.   |
| `MovJ`, `MovJIO` | Cartesian pose     | Move the joints together. The tool path may curve. |
| `MovL`, `MovLIO` | Cartesian pose     | Move the tool center point along a straight line.  |
| `MoveJog`        | Axis and direction | Jog along the selected axis until stopped.         |

The firmware queues point-to-point and linear moves. It can acknowledge
a command before motion starts. The driver uses realtime feedback to
determine when motion has finished.

`SpeedJ` and `SpeedL` specify speed as a percentage for joint and linear
moves, respectively. The firmware scales the configured playback speed
by this percentage and the global `SpeedFactor`. The `CP` parameter
controls how the robot blends consecutive moves at a waypoint.

The C++ interface also sends `ServoJ` commands for streamed joint
targets. Each command carries four angles in degrees and the execution
time `t` for that target.

`MoveJog()` with no argument stops jogging. The `move_jog` service sends
this command when `jog.jog_mode` is empty. `ResetRobot()` requests a stop
and clears the pending motion queue.

## Digital I/O

The base and tool connectors have separate channel numbers. The table
lists the physical channels and the commands used by MG400_ROS2.

| Connector | Inputs | Outputs | Read input | Set output      |
| --------- | ------ | ------- | ---------- | --------------- |
| Base      | 1–16   | 1–16    | `DI`       | `DO`            |
| Tool      | 1–2    | 1–2     | `ToolDI`   | `ToolDOExecute` |

The firmware queues `DO` and executes `ToolDOExecute` immediately.
`MovJIO` and `MovLIO` trigger a digital output at a specified distance
or percentage along the move.
