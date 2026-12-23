# Stop motion when a MOVE goal is canceled

## Current behavior

The `MOVE` action plugins accept cancellation requests. Two things can
still happen after the request is accepted.

- **Commands already sent to the MG400.** The current motion can continue,
  and the firmware can execute commands still in its queue. These commands
  require no further transmission from ROS 2.
- **Commands still held by `CommandQueue`.** The plugin does not check
  for cancellation before sending the next batch. When the robot returns
  to `ENABLE`, the plugin can send commands that the MG400 has not yet
  received.

## Proposed behavior

The motion plugin should handle an accepted cancellation in this order.

1. Stop sending motion commands for that goal.
2. Hold motion authority while sending `ResetRobot()` to stop the current
   motion and clear the queue on the MG400.
3. If the command cannot be sent, log a warning.
4. Mark the goal as `CANCELED` and release motion authority even if
   `ResetRobot()` could not be sent.

The plugin would not wait for feedback confirming a stop. The robot may
still be moving when the client receives the `CANCELED` result.
