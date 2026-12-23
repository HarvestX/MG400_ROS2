---
status: plan
---

# ServoJ

The `ServoJ` plugin streams joint targets to the MG400. The client
requests `SERVO_J` motion authority before publishing targets and
releases it when finished. The plugin holds authority between targets.

## ROS 2 interfaces

`MG400Node` loads `mg400_plugin::ServoJ` by default. All three names
are relative to the node namespace.

| Name                        | Type                                    | Client operation          |
| --------------------------- | --------------------------------------- | ------------------------- |
| `acquire_servo_j_authority` | `mg400_msgs/srv/AcquireServoJAuthority` | Acquire motion authority. |
| `servo_j`                   | `mg400_msgs/msg/ServoJ`                 | Publish a joint target.   |
| `release_servo_j_authority` | `mg400_msgs/srv/ReleaseServoJAuthority` | Release motion authority. |

## Acquiring authority

The client calls `acquire_servo_j_authority` with an empty request.
The plugin accepts it when the driver is connected, realtime feedback
reports `ENABLE`, and motion authority is free.

On success, the response contains `success = true` and the motion authority
UUID in `id`. The client uses this same `id` for every target and for the
release request. A rejected request returns `success = false` and leaves
any existing grant unchanged.

## Streaming targets

Each `servo_j` message describes one target.

| Field          | Type                          | Meaning                                          |
| -------------- | ----------------------------- | ------------------------------------------------ |
| `id`           | `unique_identifier_msgs/UUID` | UUID returned by `acquire_servo_j_authority`.    |
| `joint_angles` | `float64[4]`                  | J1, J2, J3, J4 in radians. J3 is absolute.       |
| `t`            | `float64`                     | Execution time in seconds, 0.004–3600 inclusive. |

The client controls the publication rate. The subscription uses best
effort delivery, volatile durability, and a history depth of one. A newer
target replaces any target still waiting in the subscription queue.

The plugin sends a target once on receipt if all of the following hold.

- The `id` matches the active `SERVO_J` authority.
- The driver is connected and realtime feedback reports `ENABLE` or `RUNNING`.
- All four angles are finite, within ±2π radians, and satisfy the MG400
  joint limits, including the constraint on J3 − J2.
- `t` is finite and within the specified range.

The plugin discards rejected targets. It never repeats the last target
when the client stops publishing.

## Releasing authority

The first of the following events releases `SERVO_J` authority.

| Event               | Release condition                                                     |
| ------------------- | --------------------------------------------------------------------- |
| Client request      | The client calls `release_servo_j_authority` with the active `id`.    |
| Inactivity timeout  | The timeout expires before the plugin sends the first or next target. |
| Robot mode change   | The plugin observes a mode other than `ENABLE` or `RUNNING`.          |
| Driver deactivation | The driver deactivates and invalidates the active grant.              |

The release service returns `success = true` when it releases authority.
An unknown or expired `id` returns `success = false` and leaves any
existing grant unchanged.

The plugin periodically checks the latest robot mode and the timeout,
even when no targets arrive.

After release, the client must acquire authority again and use the new
`id`. Returning to `ENABLE` does not restore the previous `id`. The MG400
may still execute commands it received before release.

### Inactivity timeout

The plugin has **5 seconds** after acquiring authority to send the first
target to the MG400. Each successful send starts a **1-second** timeout
for the next target.

The plugin measures both intervals with `std::chrono::steady_clock`.
Rejected targets, failed sends, and the execution time `t` do not change
the deadline.
