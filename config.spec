# SPDX-License-Identifier: MulanPSL-2.0
specVersion: 1
description: >-
  Configuration for the XiUOS seven-axis arm provider. The referenced
  sdk_config is the single source for backend selection, calibration, soft
  limits, kinematics, collision geometry and SDK safety values.
required: [sdk_config]
properties:
  sdk_config:
    type: string
    description: Absolute path to the deployment's xs_sdk JSON configuration. It must reference valid calibration, kinematics and any enabled collision resources.
  motion_enabled:
    type: boolean
    default: false
    description: Safety gate. False keeps feedback available but rejects enable and all motion commands. True requires sdk_config.collision.enabled=true.
  enable_on_activate:
    type: boolean
    default: false
    description: If true and motion_enabled is true, activate requests drive enable once. Default is false; activation never enables implicitly otherwise.
  return_home_on_deactivate:
    type: boolean
    default: false
    description: If true and the drives are enabled, deactivate sends the explicit home_joints_rad target before disabling. Never enabled by default.
  home_joints_rad:
    type: array
    default: []
    description: Optional seven-joint park pose in radians. It is required when return_home_on_deactivate is true and must lie inside SDK soft limits.
    items:
      type: number
  base_frame:
    type: string
    default: base_link
    description: Frame label used in joint_states headers and as the declared reference frame for end_pose. It must match the deployment URDF/Soma and is not passed to xs_sdk.
  state_publish_hz:
    type: number
    default: 50.0
    minimum: 1.0
    maximum: 100.0
    description: Feedback publication frequency for joint_states and end_pose.
  joint_command_timeout_ms:
    type: integer
    default: 500
    minimum: 1
    description: If no valid joint_command arrives for this duration, the 125 Hz servo stream is aborted and the arm is held.
  pose_linear_speed_mm_s:
    type: number
    default: 0.0
    minimum: 0.0
    description: Deployment speed cap for pos_command. Zero disables pos_command; this is a policy value, not a robot specification.
  pose_linear_accel_mm_s2:
    type: number
    default: 0.0
    minimum: 0.0
    description: Deployment acceleration cap for pos_command. Must be positive together with pose_linear_speed_mm_s or both must be zero.
  motion_timeout_ms:
    type: integer
    default: 0
    minimum: 0
    description: Maximum wait for pos_command completion. Must be positive when pos_command is enabled.
  enable_timeout_ms:
    type: integer
    default: 5000
    minimum: 1
    description: Timeout passed to xs_sdk enable_robot.
  disable_timeout_ms:
    type: integer
    default: 5000
    minimum: 1
    description: Timeout passed to xs_sdk disable_robot.
