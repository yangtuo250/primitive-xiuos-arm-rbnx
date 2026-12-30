# SPDX-License-Identifier: MulanPSL-2.0
"""Thin Python adapter around the xs_sdk pybind11 module.

Only this module translates between Robonix-facing radians/metres/quaternions
and xs_sdk-facing degrees/millimetres. It does not implement kinematics or
collision checking; those stay inside the C++ SDK.
"""

from __future__ import annotations

import math
import re
import time
from collections.abc import Mapping
from dataclasses import dataclass
from typing import Any

from .settings import SdkRuntimeConfig


class AdapterError(RuntimeError):
    """An xs_sdk call failed before a higher-level Robonix result was formed."""

    def __init__(self, message: str, *, code: int | None = None) -> None:
        super().__init__(message)
        self.code = code


@dataclass(frozen=True)
class RobotState:
    connected: bool
    powered: bool
    enabled: bool
    estop: bool
    in_pos: bool
    collision_latched: bool


@dataclass(frozen=True)
class FeedbackSample:
    positions_rad: tuple[float, ...]
    velocities_rad_s: tuple[float, ...]
    pose_position_m: tuple[float, float, float]
    pose_quaternion_xyzw: tuple[float, float, float, float]
    health: tuple[dict[str, Any], ...]
    received_at: float


def _parse_error_code(message: str) -> int | None:
    match = re.search(r"err\((-?\d+)\)", message)
    if match:
        return int(match.group(1))
    return None


def _finite_float(value: Any, label: str) -> float:
    try:
        result = float(value)
    except (TypeError, ValueError, OverflowError) as error:
        raise AdapterError(f"{label} is not numeric") from error
    if not math.isfinite(result):
        raise AdapterError(f"{label} is not finite")
    return result


class SdkAdapter:
    """Own one ``xs_robot.Robot`` instance for the lifetime of an activation."""

    def __init__(self, sdk_config: str, sdk: SdkRuntimeConfig, *, sdk_module: Any | None = None):
        self._sdk_config = sdk_config
        self._sdk = sdk
        self._sdk_module = sdk_module
        self._robot: Any | None = None
        self._opened = False

    @property
    def robot(self) -> Any:
        if self._robot is None:
            raise AdapterError("xs_sdk is not open")
        return self._robot

    def _load_module(self) -> Any:
        if self._sdk_module is None:
            try:
                import xs_robot as sdk_module  # type: ignore[import-not-found]
            except Exception as error:  # noqa: BLE001 - report build/runtime dependency clearly
                raise AdapterError(
                    "cannot import xs_robot Python binding; rebuild xs_sdk with XS_BUILD_PYTHON=ON"
                ) from error
            self._sdk_module = sdk_module
        return self._sdk_module

    def _call(self, function: Any, *args: Any) -> Any:
        try:
            return function(*args)
        except Exception as error:  # noqa: BLE001 - xs_sdk raises its pybind exception type
            message = str(error) or error.__class__.__name__
            code = getattr(error, "code", None)
            if code is None:
                code = _parse_error_code(message)
            raise AdapterError(message, code=code) from error

    def open(self) -> None:
        if self._opened:
            return
        module = self._load_module()
        try:
            robot = module.Robot(self._sdk_config)
        except Exception as error:  # noqa: BLE001
            raise AdapterError(f"cannot construct xs_sdk Robot: {error}") from error
        self._robot = robot
        try:
            self._call(self.robot.login_in, "")
            count = self._call(self.robot.get_axis_count)
            if count != 7:
                raise AdapterError(f"xs_sdk reported {count} axes; expected 7")
            state = self.state()
            if state.estop:
                raise AdapterError("xs_sdk is in protective stop")
        except Exception:
            self._close_robot(suppress_errors=True)
            raise
        self._opened = True

    def _close_robot(self, *, suppress_errors: bool) -> None:
        robot = self._robot
        self._robot = None
        self._opened = False
        if robot is None:
            return
        try:
            robot.login_out()
        except Exception as error:  # noqa: BLE001
            if not suppress_errors:
                raise AdapterError(f"xs_sdk login_out failed: {error}") from error

    def close(self) -> None:
        self._close_robot(suppress_errors=False)

    def state(self) -> RobotState:
        raw = self._call(self.robot.get_robot_state)
        if isinstance(raw, Mapping):
            try:
                estop = raw["estop"]
                powered = raw["powered"]
                enabled = raw["enabled"]
            except KeyError as error:
                raise AdapterError(f"xs_sdk robot state is missing {error.args[0]}") from error
        elif isinstance(raw, (tuple, list)) and len(raw) == 3:
            estop, powered, enabled = raw
        else:
            raise AdapterError("xs_sdk returned malformed robot state")

        in_pos = bool(self._call(self.robot.is_in_pos))
        collision = bool(self._call(self.robot.get_collision_latched))
        connected = bool(self._call(self.robot.is_logged_in))
        return RobotState(
            connected=connected,
            powered=bool(powered),
            enabled=bool(enabled),
            estop=bool(estop),
            in_pos=in_pos,
            collision_latched=collision,
        )

    def actual_joint_positions_rad(self) -> tuple[float, ...]:
        raw = self._call(self.robot.get_actual_joint_position)
        try:
            positions_deg = [_finite_float(value, "actual joint position") for value in raw]
        except TypeError as error:
            raise AdapterError("xs_sdk returned invalid actual joint positions") from error
        if len(positions_deg) != 7:
            raise AdapterError("xs_sdk returned invalid actual joint positions")
        return tuple(math.radians(value) for value in positions_deg)

    def feedback(self) -> FeedbackSample:
        raw_health = self._call(self.robot.get_all_joint_health)
        try:
            health = list(raw_health)
        except TypeError as error:
            raise AdapterError("xs_sdk returned malformed joint health") from error
        if len(health) != 7:
            raise AdapterError(f"xs_sdk returned {len(health)} joint health rows; expected 7")
        positions_deg: list[float] = []
        velocities_rad_s: list[float] = []
        for index, row in enumerate(health):
            if not isinstance(row, dict):
                raise AdapterError(f"xs_sdk returned malformed health row {index}")
            if not bool(row.get("valid")):
                raise AdapterError(f"joint {index + 1} feedback is invalid")
            if "updated" in row and not bool(row.get("updated")):
                raise AdapterError(f"joint {index + 1} feedback was not updated")
            axis_id = row.get("axis_id")
            if axis_id is not None:
                try:
                    axis_id = int(axis_id)
                except (TypeError, ValueError) as error:
                    raise AdapterError(f"joint {index + 1} feedback axis_id is invalid") from error
                if axis_id != index:
                    raise AdapterError(
                        f"joint feedback order mismatch: expected axis {index}, got {axis_id}"
                    )
            age_raw = row.get("timestamp_ms")
            if age_raw is None:
                raise AdapterError(f"joint {index + 1} feedback age is invalid")
            age = _finite_float(age_raw, f"joint {index + 1} feedback age")
            if age > self._sdk.feedback_timeout_s * 1000.0:
                raise AdapterError(f"joint {index + 1} feedback is stale: {age} ms")
            position = _finite_float(row.get("position_deg"), f"joint {index + 1} position")
            velocity_rpm = _finite_float(row.get("velocity_rpm"), f"joint {index + 1} velocity")
            positions_deg.append(position)
            velocities_rad_s.append(velocity_rpm * (2.0 * math.pi / 60.0))

        raw_pose = self._call(self.robot.kine_forward, positions_deg)
        try:
            pose_mm_deg = [_finite_float(value, "end-effector pose") for value in raw_pose]
        except TypeError as error:
            raise AdapterError("xs_sdk returned invalid end-effector pose") from error
        if len(pose_mm_deg) != 6:
            raise AdapterError("xs_sdk returned invalid end-effector pose")
        rotation = self._call(
            self._sdk_module.Robot.rpy_to_rotation, pose_mm_deg[3:6]
        )
        quaternion = self._call(self._sdk_module.Robot.rotation_to_quaternion, rotation)
        try:
            quaternion_values = [_finite_float(value, "end-effector quaternion") for value in quaternion]
        except TypeError as error:
            raise AdapterError("xs_sdk returned invalid end-effector quaternion") from error
        if len(quaternion_values) != 4:
            raise AdapterError("xs_sdk returned invalid end-effector quaternion")
        return FeedbackSample(
            positions_rad=tuple(math.radians(value) for value in positions_deg),
            velocities_rad_s=tuple(velocities_rad_s),
            pose_position_m=(
                float(pose_mm_deg[0]) / 1000.0,
                float(pose_mm_deg[1]) / 1000.0,
                float(pose_mm_deg[2]) / 1000.0,
            ),
            pose_quaternion_xyzw=tuple(quaternion_values),
            health=tuple(health),
            received_at=time.time(),
        )

    def enable_robot(self, timeout_ms: int) -> RobotState:
        self._call(self.robot.enable_robot, int(timeout_ms))
        return self.state()

    def disable_robot(self, timeout_ms: int) -> RobotState:
        self._call(self.robot.disable_robot, int(timeout_ms))
        return self.state()

    def motion_abort(self) -> None:
        self._call(self.robot.motion_abort)

    def start_joint_stream(self) -> None:
        self._call(self.robot.enable_servo_stream, True)
        try:
            self._call(self.robot.start_servo_trajectory)
        except Exception as error:
            try:
                self._call(self.robot.enable_servo_stream, False)
            except Exception as disable_error:
                raise AdapterError(
                    f"start servo trajectory failed: {error}; servo disable failed: {disable_error}"
                ) from error
            raise

    def send_joint_target(self, positions_rad: tuple[float, ...]) -> None:
        if len(positions_rad) != 7:
            raise AdapterError("servo target must contain seven joints")
        positions_deg = [math.degrees(float(value)) for value in positions_rad]
        self._call(self.robot.servo_joint_move_extended, positions_deg, 0, 1)

    def stop_joint_stream(self) -> None:
        first_error: Exception | None = None
        try:
            self._call(self.robot.motion_abort)
        except Exception as error:  # noqa: BLE001
            first_error = error
        try:
            self._call(self.robot.enable_servo_stream, False)
        except Exception as error:  # noqa: BLE001
            if first_error is None:
                first_error = error
        if first_error is not None:
            raise first_error

    def servo_status(self) -> dict[str, Any]:
        value = self._call(self.robot.get_servo_trajectory_status)
        if not isinstance(value, dict):
            raise AdapterError("xs_sdk returned malformed servo trajectory status")
        return value

    def move_linear(
        self,
        position_m: tuple[float, float, float],
        quaternion_xyzw: tuple[float, float, float, float],
        *,
        speed_mm_s: float,
        accel_mm_s2: float,
        timeout_ms: int,
    ) -> None:
        rotation = self._call(
            self._sdk_module.Robot.quaternion_to_rotation, [float(v) for v in quaternion_xyzw]
        )
        rpy_deg = self._call(self._sdk_module.Robot.rotation_to_rpy, rotation)
        if len(rpy_deg) != 3 or any(not math.isfinite(float(v)) for v in rpy_deg):
            raise AdapterError("xs_sdk returned invalid RPY conversion")
        cart_mm_deg = [
            float(position_m[0]) * 1000.0,
            float(position_m[1]) * 1000.0,
            float(position_m[2]) * 1000.0,
            float(rpy_deg[0]),
            float(rpy_deg[1]),
            float(rpy_deg[2]),
        ]
        self._call(self.robot.set_motion_wait_timeout, int(timeout_ms))
        self._call(self.robot.linear_move, cart_mm_deg, 0, float(speed_mm_s), float(accel_mm_s2), True)

    def move_joints(self, positions_rad: tuple[float, ...]) -> None:
        if len(positions_rad) != 7:
            raise AdapterError("joint target must contain seven joints")
        positions_deg = [math.degrees(float(value)) for value in positions_rad]
        max_velocity_deg_s = max(0.01, math.degrees(self._sdk.max_velocity_rad_s))
        max_accel_deg_s2 = max(0.01, math.degrees(self._sdk.max_acceleration_rad_s2))
        self._call(
            self.robot.joint_move,
            positions_deg,
            0,
            max_velocity_deg_s,
            max_accel_deg_s2,
            True,
        )
