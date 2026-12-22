---
status: plan
---

# Robot Mode and Control Mode

The MG400 firmware reports **RobotMode**, which describes what the robot
is doing. The ROS2 driver tracks **ControlMode**, which determines how it
accepts motion commands.

## Robot Modes

The MG400 reports its operating mode in each realtime feedback frame.
The table lists each mode, its meaning, and its numeric value.

| RobotMode                    | Meaning                                                    | Value |
| ---------------------------- | ---------------------------------------------------------- | ----: |
| `INIT`                       | The controller is in its initial state.                    |     1 |
| `BRAKE_OPEN` (feedback only) | The controller reports brake release.                      |     2 |
| `DISABLED`                   | The robot is disabled.                                     |     4 |
| `ENABLE`                     | The robot is enabled and idle.                             |     5 |
| `BACKDRIVE` (feedback only)  | The arm is in hand-guiding (drag) mode.                    |     6 |
| `RUNNING`                    | The controller is executing a motion or running a project. |     7 |
| `RECORDING` (feedback only)  | The controller is recording a trajectory.                  |     8 |
| `ERROR`                      | One or more alarms remain active.                          |     9 |
| `PAUSE` (feedback only)      | The controller has paused a motion or project.             |    10 |
| `JOG`                        | The robot is moving under a jog command.                   |    11 |

The driver reports modes marked **feedback only** but provides no ROS 2
commands to enter or leave them. The MG400 handles these modes locally,
for example through a script running on the mg400 internal computer.

The diagram shows the typical startup sequence and the two motion paths
from `ENABLE`. The robot returns to `ENABLE` when a move or jog ends.
An alarm can interrupt either path or occur during startup.

<p align="center">
  <img src="./fig/robot_modes.svg" width="60%">
</p>

## Control Modes

The driver starts in `DEFAULT`. The table below shows how the driver
handles motion commands in each control mode.

| ControlMode | Meaning                                                       | Value |
| ----------- | ------------------------------------------------------------- | ----: |
| `DEFAULT`   | Applies the usual robot mode checks to each motion request.   |     0 |
| `SERVO_J`   | Accepts ServoJ commands and rejects standard motion requests. |     1 |

A **session** lets one client reserve motion control through the driver.
The diagram shows how the control mode changes when a session starts or ends.

<p align="center">
  <img src="./fig/control_modes.svg" width="60%">
</p>

During a ServoJ session, `ControlMode` stays in `SERVO_J` even as
`RobotMode` changes between `ENABLE` and `RUNNING`.
