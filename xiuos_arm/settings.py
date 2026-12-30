# SPDX-License-Identifier: MulanPSL-2.0
"""Static configuration loading and validation for the XiUOS arm provider.

This module never opens a device. It validates the provider config and the
referenced xs_sdk configuration, then freezes the values used by the
controller and feedback loop.
"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Mapping


class ConfigError(ValueError):
    """The deployment supplied an invalid provider or SDK configuration."""


@dataclass(frozen=True)
class SdkRuntimeConfig:
    backend_uri: str
    control_period_s: float
    joint_names: tuple[str, ...]
    lower_rad: tuple[float, ...]
    upper_rad: tuple[float, ...]
    max_velocity_rad_s: float
    max_acceleration_rad_s2: float
    feedback_timeout_s: float
    collision_enabled: bool


@dataclass(frozen=True)
class Settings:
    sdk_config: Path
    sdk: SdkRuntimeConfig
    motion_enabled: bool = False
    enable_on_activate: bool = False
    return_home_on_deactivate: bool = False
    home_joints_rad: tuple[float, ...] = ()
    base_frame: str = "base_link"
    state_publish_hz: float = 50.0
    joint_command_timeout_ms: int = 500
    pose_linear_speed_mm_s: float = 0.0
    pose_linear_accel_mm_s2: float = 0.0
    motion_timeout_ms: int = 0
    enable_timeout_ms: int = 5000
    disable_timeout_ms: int = 5000


def _mapping(value: Any, name: str) -> dict[str, Any]:
    if not isinstance(value, dict):
        raise ConfigError(f"{name} must be an object")
    return value


def _bool(value: Any, name: str) -> bool:
    if type(value) is not bool:
        raise ConfigError(f"{name} must be a boolean")
    return value


def _integer(value: Any, name: str, *, minimum: int | None = None) -> int:
    if type(value) is not int:
        raise ConfigError(f"{name} must be an integer")
    if minimum is not None and value < minimum:
        raise ConfigError(f"{name} must be >= {minimum}")
    return value


def _number(value: Any, name: str, *, minimum: float | None = None, strictly_positive: bool = False) -> float:
    if type(value) is bool or not isinstance(value, (int, float)):
        raise ConfigError(f"{name} must be a number")
    result = float(value)
    if not math.isfinite(result):
        raise ConfigError(f"{name} must be finite")
    if strictly_positive and result <= 0.0:
        raise ConfigError(f"{name} must be > 0")
    if minimum is not None and result < minimum:
        raise ConfigError(f"{name} must be >= {minimum}")
    return result


def _nonempty_string(value: Any, name: str) -> str:
    if not isinstance(value, str) or not value.strip():
        raise ConfigError(f"{name} must be a non-empty string")
    return value.strip()


def _absolute_existing(value: Any, name: str) -> Path:
    text = _nonempty_string(value, name)
    path = Path(text).expanduser()
    if not path.is_absolute():
        raise ConfigError(f"{name} must be an absolute path: {text}")
    if not path.is_file():
        raise ConfigError(f"{name} does not exist or is not a file: {path}")
    return path.resolve()


def _load_json(path: Path, name: str) -> dict[str, Any]:
    try:
        with path.open("r", encoding="utf-8") as stream:
            value = json.load(stream)
    except (OSError, json.JSONDecodeError) as error:
        raise ConfigError(f"cannot read {name} ({path}): {error}") from error
    return _mapping(value, name)


def _shape_array(value: Any, name: str, *, minimum: float | None = None) -> tuple[float, ...]:
    if not isinstance(value, list) or len(value) != 7:
        raise ConfigError(f"{name} must contain exactly 7 numbers")
    return tuple(_number(item, f"{name}[{index}]", minimum=minimum) for index, item in enumerate(value))


def _load_sdk_runtime(sdk_path: Path, motion_enabled: bool) -> SdkRuntimeConfig:
    sdk = _load_json(sdk_path, "sdk config")
    backend = _mapping(sdk.get("backend"), "sdk_config.backend")
    uri = _nonempty_string(backend.get("uri"), "sdk_config.backend.uri")
    if not uri.startswith(("usbcanfd://", "canfd://", "mujoco://", "loopback://")):
        raise ConfigError(f"unsupported xs_sdk backend URI: {uri}")
    period_ms = _number(backend.get("period_ms", 8), "sdk_config.backend.period_ms", strictly_positive=True)
    if abs(period_ms - 8.0) > 1e-9:
        raise ConfigError("xs_sdk currently requires backend.period_ms == 8")

    safety = _mapping(sdk.get("safety"), "sdk_config.safety")
    watchdog_ms = _integer(
        safety.get("watchdog_timeout_ms"), "sdk_config.safety.watchdog_timeout_ms", minimum=1
    )
    max_velocity_deg_s = _number(
        safety.get("max_velocity_deg_s"), "sdk_config.safety.max_velocity_deg_s", strictly_positive=True
    )
    max_accel_deg_s2 = _number(
        safety.get("max_acceleration_deg_s2"),
        "sdk_config.safety.max_acceleration_deg_s2",
        strictly_positive=True,
    )

    kinematics = _mapping(sdk.get("kinematics"), "sdk_config.kinematics")
    _absolute_existing(kinematics.get("path"), "sdk_config.kinematics.path")

    collision = _mapping(sdk.get("collision"), "sdk_config.collision")
    collision_enabled = _bool(collision.get("enabled", False), "sdk_config.collision.enabled")
    if collision_enabled:
        collision_source = _nonempty_string(
            collision.get("source"), "sdk_config.collision.source"
        )
        if collision_source != "urdf_fcl":
            raise ConfigError("xs_sdk collision.source must be urdf_fcl")
        _absolute_existing(collision.get("urdf_path"), "sdk_config.collision.urdf_path")
    if motion_enabled and not collision_enabled:
        raise ConfigError("motion_enabled requires sdk_config.collision.enabled=true")

    calibration_path = _absolute_existing(sdk.get("calibration_file"), "sdk_config.calibration_file")
    calibration = _load_json(calibration_path, "calibration file")
    joints = calibration.get("joints")
    if not isinstance(joints, list) or len(joints) != 7:
        raise ConfigError("calibration_file must contain exactly 7 joints")
    robot = _mapping(calibration.get("robot"), "calibration_file.robot")
    robot_max_velocity = _number(
        robot.get("max_velocity_rad_s"),
        "calibration_file.robot.max_velocity_rad_s",
        strictly_positive=True,
    )
    lower: list[float] = []
    upper: list[float] = []
    names: list[str] = []
    for index, joint_raw in enumerate(joints):
        joint = _mapping(joint_raw, f"calibration_file.joints[{index}]")
        names.append(_nonempty_string(joint.get("name"), f"calibration_file.joints[{index}].name"))
        lo_raw = joint.get("lower_rad")
        hi_raw = joint.get("upper_rad")
        if lo_raw is None or hi_raw is None:
            raise ConfigError(
                f"calibration_file.joints[{index}] must define lower_rad and upper_rad"
            )
        lo = _number(lo_raw, f"calibration_file.joints[{index}].lower_rad")
        hi = _number(hi_raw, f"calibration_file.joints[{index}].upper_rad")
        if lo >= hi:
            raise ConfigError(f"calibration_file.joints[{index}] lower_rad must be < upper_rad")
        lower.append(lo)
        upper.append(hi)
    if len(set(names)) != 7:
        raise ConfigError("calibration joint names must be seven unique non-empty names")

    # The SDK has both a planner velocity cap and a safety velocity cap. Use
    # their tighter value; this is derived from the existing config, not a new
    # duplicated robot constant.
    max_velocity_rad_s = min(robot_max_velocity, math.radians(max_velocity_deg_s))
    return SdkRuntimeConfig(
        backend_uri=uri,
        control_period_s=period_ms / 1000.0,
        joint_names=tuple(names),
        lower_rad=tuple(lower),
        upper_rad=tuple(upper),
        max_velocity_rad_s=max_velocity_rad_s,
        max_acceleration_rad_s2=math.radians(max_accel_deg_s2),
        feedback_timeout_s=watchdog_ms / 1000.0,
        collision_enabled=collision_enabled,
    )


def settings_from_config(config: Mapping[str, Any] | None) -> Settings:
    cfg = dict(config or {})
    sdk_config = _absolute_existing(cfg.get("sdk_config"), "sdk_config")
    motion_enabled = _bool(cfg.get("motion_enabled", False), "motion_enabled")
    sdk = _load_sdk_runtime(sdk_config, motion_enabled)

    enable_on_activate = _bool(cfg.get("enable_on_activate", False), "enable_on_activate")
    if enable_on_activate and not motion_enabled:
        raise ConfigError("enable_on_activate=true requires motion_enabled=true")

    return_home_on_deactivate = _bool(
        cfg.get("return_home_on_deactivate", False), "return_home_on_deactivate"
    )
    home_raw = cfg.get("home_joints_rad", [])
    if not isinstance(home_raw, list):
        raise ConfigError("home_joints_rad must be an array")
    if home_raw:
        home = _shape_array(home_raw, "home_joints_rad")
        for index, value in enumerate(home):
            if value < sdk.lower_rad[index] or value > sdk.upper_rad[index]:
                raise ConfigError(f"home_joints_rad[{index}] is outside the SDK soft limits")
    else:
        home = ()
    if return_home_on_deactivate:
        if not motion_enabled:
            raise ConfigError("return_home_on_deactivate=true requires motion_enabled=true")
        if len(home) != 7:
            raise ConfigError("return_home_on_deactivate=true requires home_joints_rad with 7 values")

    base_frame = _nonempty_string(cfg.get("base_frame", "base_link"), "base_frame")
    state_publish_hz = _number(
        cfg.get("state_publish_hz", 50.0), "state_publish_hz", strictly_positive=True
    )
    if state_publish_hz > 100.0:
        raise ConfigError("state_publish_hz must be <= 100")

    joint_command_timeout_ms = _integer(
        cfg.get("joint_command_timeout_ms", 500), "joint_command_timeout_ms", minimum=1
    )
    pose_speed = _number(
        cfg.get("pose_linear_speed_mm_s", 0.0), "pose_linear_speed_mm_s", minimum=0.0
    )
    pose_accel = _number(
        cfg.get("pose_linear_accel_mm_s2", 0.0), "pose_linear_accel_mm_s2", minimum=0.0
    )
    motion_timeout_ms = _integer(cfg.get("motion_timeout_ms", 0), "motion_timeout_ms", minimum=0)
    if (pose_speed > 0.0) != (pose_accel > 0.0):
        raise ConfigError("pose_linear_speed_mm_s and pose_linear_accel_mm_s2 must both be > 0 or both 0")
    if pose_speed > 0.0 and motion_timeout_ms <= 0:
        raise ConfigError("pose commands require motion_timeout_ms > 0")

    enable_timeout_ms = _integer(
        cfg.get("enable_timeout_ms", 5000), "enable_timeout_ms", minimum=1
    )
    disable_timeout_ms = _integer(
        cfg.get("disable_timeout_ms", 5000), "disable_timeout_ms", minimum=1
    )

    return Settings(
        sdk_config=sdk_config,
        sdk=sdk,
        motion_enabled=motion_enabled,
        enable_on_activate=enable_on_activate,
        return_home_on_deactivate=return_home_on_deactivate,
        home_joints_rad=home,
        base_frame=base_frame,
        state_publish_hz=state_publish_hz,
        joint_command_timeout_ms=joint_command_timeout_ms,
        pose_linear_speed_mm_s=pose_speed,
        pose_linear_accel_mm_s2=pose_accel,
        motion_timeout_ms=motion_timeout_ms,
        enable_timeout_ms=enable_timeout_ms,
        disable_timeout_ms=disable_timeout_ms,
    )
