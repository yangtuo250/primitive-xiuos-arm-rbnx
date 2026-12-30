# XiUOS arm capability semantics

Provider id: `xiuos_arm`. Primary namespace: `robonix/primitive/arm`.
All transports are gRPC. No ROS/ROS2 package is required.

## Standard arm contracts

### `joint_states` (`topic_out`)

Seven measured joints in the order returned by the SDK calibration file:

- `position`: radians;
- `velocity`: radians/second, converted from SDK feedback RPM;
- `effort`: omitted because `xs_sdk` has no calibrated joint-torque feedback;
- `header.frame_id`: configured `base_frame`, default `base_link`;
- `header.stamp`: provider publication time.

Activation requires one valid, fresh feedback sample covering all seven axes.
A frame is not published when any joint is invalid or older than the SDK
watchdog timeout. Cached values are not republished as fresh telemetry.

### `end_pose` (`topic_out`)

Measured TCP pose in the configured `base_frame`:

- position: metres;
- orientation: unit quaternion in `xyzw` order.

The pose is computed from the same joint snapshot as the corresponding
`joint_states` sample. The v1 `Pose` contract has no frame or timestamp field.

### `joint_command` (`topic_in`)

- Accepts `sensor_msgs/JointState`.
- `name` must contain all seven configured joint names exactly once.
- `position` must contain seven finite radians values inside SDK soft limits.
- `velocity` and `effort` must be empty.
- The stream is a **latest-value** servo command; no unbounded queue is used.
- The provider consumes the latest target at the SDK's 8 ms period (125 Hz).
- Provider-side slew limiting uses the tighter of the SDK planner velocity cap
  and safety velocity cap.
- No valid message for `joint_command_timeout_ms` calls `motion_abort` and exits
  the servo stream.
- No command implicitly enables the arm. If motion is disabled, the arm is not
  enabled, or a fault is latched, commands are rejected.

`topic_in` has no per-message response. Rejections are logged and reflected by
`status.fault` only when the SDK latches a fault.

### `pos_command` (`topic_in`)

- Each client stream must contain exactly one `geometry_msgs/Pose` and then
  close. Zero or multiple poses are rejected before motion.
- Position is metres in the configured `base_frame`; orientation is a finite
  unit quaternion in `xyzw` order.
- The provider converts to millimetres and SDK RPY degrees using the SDK's own
  conversion helpers.
- The SDK performs IK, soft-limit checks and configured URDF/FCL collision
  checks for the sampled path.
- The command is accepted only when `motion_enabled`, the arm is enabled, no
  joint stream or Pose move owns the arm, and both `pose_linear_speed_mm_s` and
  `pose_linear_accel_mm_s2` are positive with `motion_timeout_ms > 0`.
- Success means `xs_sdk::linear_move` completed and reported in-position.
- A timeout aborts the SDK motion; an uncertain stop latches a provider fault.
- Collision, IK and soft-limit failures are returned to the gRPC caller and are
  never retried automatically.

## Package-specific control contracts

### `enable` (`rpc`)

Request: `bool enabled`.

- `enabled=true` requires `motion_enabled=true`, active provider, non-estop
  state and no latched fault. It invokes `enable_robot` and reports
  `confirmed=true` only if a subsequent state readback says enabled.
- `enabled=false` first aborts motion and exits the servo stream, then invokes
  `disable_robot`. Disabling removes holding torque; the arm may fall under
  gravity. It is not an emergency stop.
- `ok` describes request handling; `confirmed` describes measured state
  agreement.

### `stop` (`rpc`)

Aborts the active motion, clears the servo stream and samples joint positions
before/after a short settle interval. It reports:

- `accepted`: the controller accepted the abort request;
- `queue_cleared`: the SDK reports zero queued servo points;
- `stationary_confirmed`: measured joints changed less than 3 mrad over the
  check interval;
- `stopped`: both conditions above.

If the SDK abort call fails, the provider latches a fault and rejects further
motion until the underlying condition is cleared and the provider is reactivated. `stop` does not disable the
drives and is not a hardware emergency stop.

### `status` (`rpc`)

Reads, without enabling or moving:

- provider active/connected/powered/enabled/estop/in-position state;
- whether joint streaming or Pose motion currently owns the arm;
- collision latch and configured backend;
- latched provider fault text;
- `motion_enabled` deployment gate.

## Not provided

- `power_on` / `power_off`;
- end-effector, gripper or dexterous-hand protocols;
- raw CAN/CAN FD frames;
- joint-current, drag, zeroing or calibration writes;
- path planning, MoveL/MoveC planning service, or environment perception;
- a claim that geometric FCL collision checks replace drive torque detection or
  a hardware emergency stop.
