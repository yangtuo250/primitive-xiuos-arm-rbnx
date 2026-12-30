# SPDX-License-Identifier: MulanPSL-2.0
"""State machine for the XiUOS arm provider.

The controller is the only owner of command ordering and motion gating. It
never enables the arm implicitly. ``joint_command`` is a latest-value
125 Hz servo stream; ``pos_command`` is a serialized, collision-checked SDK
``linear_move`` operation.
"""

from __future__ import annotations

import math
import threading
import time
from dataclasses import dataclass
from enum import Enum
from typing import Any, Callable

from .sdk_adapter import AdapterError, SdkAdapter
from .settings import Settings


class ControllerError(RuntimeError):
    """Base error for command rejection."""


class InvalidCommand(ControllerError):
    """The message is malformed, non-finite or outside SDK soft limits."""


class Precondition(ControllerError):
    """The provider is not active/enabled or motion is deliberately gated off."""


class Busy(ControllerError):
    """Another mutually-exclusive motion owns the arm."""


class MotionFailed(ControllerError):
    """The SDK rejected or failed a dispatched motion."""


class MotionTimeout(MotionFailed):
    """A motion did not reach its target within the configured timeout."""


class MotionCancelled(MotionFailed):
    """A concurrent stop/disable cancelled the motion."""


class MotionMode(Enum):
    IDLE = "idle"
    JOINT_STREAM = "joint_stream"
    POSE_MOVE = "pose_move"


@dataclass(frozen=True)
class EnableOutcome:
    ok: bool
    message: str
    confirmed: bool


@dataclass(frozen=True)
class StopOutcome:
    ok: bool
    message: str
    accepted: bool
    stopped: bool
    stationary_confirmed: bool
    queue_cleared: bool


@dataclass(frozen=True)
class StatusOutcome:
    ok: bool
    message: str
    active: bool
    connected: bool
    powered: bool
    enabled: bool
    estop: bool
    in_pos: bool
    motion_enabled: bool
    joint_stream_active: bool
    pose_motion_active: bool
    collision_latched: bool
    backend: str
    fault: str
    joint_names: tuple[str, ...]
    lower_rad: tuple[float, ...]
    upper_rad: tuple[float, ...]


def _finite_tuple(values: tuple[float, ...], name: str) -> tuple[float, ...]:
    try:
        converted = tuple(float(value) for value in values)
    except (TypeError, ValueError, OverflowError) as error:
        raise InvalidCommand(f"{name} must contain numeric values") from error
    if any(not math.isfinite(value) for value in converted):
        raise InvalidCommand(f"{name} must contain finite numbers")
    return converted


class XiuosArmController:
    def __init__(
        self,
        settings: Settings,
        *,
        adapter: Any | None = None,
        clock: Callable[[], float] = time.monotonic,
        sleep: Callable[[float], None] = time.sleep,
    ) -> None:
        self.settings = settings
        self._adapter_injected = adapter
        self._adapter: Any | None = None
        self._clock = clock
        self._sleep = sleep
        self._lock = threading.RLock()
        self._stop_event = threading.Event()
        self._worker: threading.Thread | None = None
        self._active = False
        self._enabled = False
        self._motion_mode = MotionMode.IDLE
        self._fault = ""
        self._motion_generation = 0
        self._latest_joint_target: tuple[float, ...] = ()
        self._latest_joint_time = 0.0
        self._q_cmd: tuple[float, ...] | None = None

    @property
    def active(self) -> bool:
        with self._lock:
            return self._active

    @property
    def fault(self) -> str:
        with self._lock:
            return self._fault

    def _adapter_instance(self) -> Any:
        if self._adapter is None:
            if self._adapter_injected is not None:
                self._adapter = self._adapter_injected
            else:
                self._adapter = SdkAdapter(str(self.settings.sdk_config), self.settings.sdk)
        return self._adapter

    def activate(self) -> None:
        with self._lock:
            if self._active:
                return
            adapter = self._adapter_instance()
            try:
                adapter.open()
                state = adapter.state()
                if state.estop:
                    raise Precondition("xs_sdk reports protective stop")
                try:
                    adapter.feedback()
                except Exception as error:  # noqa: BLE001 - activation needs fresh seven-axis feedback
                    raise Precondition(f"xs_sdk feedback is unavailable: {error}") from error
            except Exception:
                try:
                    adapter.close()
                except Exception:
                    pass
                raise

            self._active = True
            self._enabled = bool(state.enabled)
            self._fault = ""
            self._motion_mode = MotionMode.IDLE
            self._q_cmd = None
            self._latest_joint_target = ()
            self._stop_event.clear()
            self._worker = threading.Thread(
                target=self._control_loop, name="xiuos-arm-joint-stream", daemon=True
            )
            self._worker.start()

        if self.settings.enable_on_activate:
            outcome = self.set_enabled(True)
            if not outcome.ok or not outcome.confirmed:
                self._best_effort_cleanup()
                raise Precondition(outcome.message or "enable_on_activate was not confirmed")

    def _best_effort_cleanup(self) -> list[str]:
        errors: list[str] = []
        with self._lock:
            self._active = False
            self._stop_event.set()
            worker = self._worker
            self._worker = None
            self._motion_generation += 1
            self._motion_mode = MotionMode.IDLE
            self._q_cmd = None
        if worker is not None and worker is not threading.current_thread():
            worker.join(timeout=1.0)
        adapter = self._adapter
        if adapter is None:
            return errors
        try:
            adapter.stop_joint_stream()
        except Exception as error:  # noqa: BLE001
            errors.append(f"stop failed: {error}")
        if (
            self.settings.return_home_on_deactivate
            and self.settings.motion_enabled
            and self._enabled
            and len(self.settings.home_joints_rad) == 7
        ):
            try:
                adapter.move_joints(self.settings.home_joints_rad)
            except Exception as error:  # noqa: BLE001
                errors.append(f"home move failed: {error}")
        try:
            adapter.disable_robot(self.settings.disable_timeout_ms)
        except Exception as error:  # noqa: BLE001
            errors.append(f"disable failed: {error}")
        try:
            adapter.close()
        except Exception as error:  # noqa: BLE001
            errors.append(f"logout failed: {error}")
        self._enabled = False
        return errors

    def deactivate(self) -> list[str]:
        with self._lock:
            if not self._active and self._worker is None:
                return []
        return self._best_effort_cleanup()

    def shutdown(self) -> list[str]:
        return self.deactivate()

    def get_feedback(self) -> Any:
        with self._lock:
            if not self._active:
                raise Precondition("XiUOS arm provider is not active")
            adapter = self._adapter_instance()
        try:
            return adapter.feedback()
        except Exception as error:  # noqa: BLE001 - keep feedback failures out of the provider loop
            raise ControllerError(str(error)) from error

    def _validate_joint_command(
        self, names: tuple[str, ...], positions: tuple[float, ...]
    ) -> tuple[float, ...]:
        expected = self.settings.sdk.joint_names
        if len(names) != 7 or len(set(names)) != 7 or set(names) != set(expected):
            raise InvalidCommand(
                "JointState.name must contain each configured joint exactly once: "
                + ", ".join(expected)
            )
        if len(positions) != 7:
            raise InvalidCommand("JointState.position must contain seven radians")
        positions = _finite_tuple(positions, "JointState.position")
        by_name = {name: value for name, value in zip(names, positions)}
        target = tuple(by_name[name] for name in expected)
        for index, value in enumerate(target):
            lower = self.settings.sdk.lower_rad[index]
            upper = self.settings.sdk.upper_rad[index]
            if value < lower or value > upper:
                raise InvalidCommand(
                    f"{expected[index]} target {value:.6f} rad outside [{lower:.6f}, {upper:.6f}]"
                )
        return target

    def submit_joint_command(self, names: tuple[str, ...], positions: tuple[float, ...]) -> None:
        target = self._validate_joint_command(names, positions)
        with self._lock:
            if not self._active:
                raise Precondition("XiUOS arm provider is not active")
            if not self.settings.motion_enabled:
                raise Precondition("motion_enabled is false")
            if not self._enabled:
                raise Precondition("arm is not enabled")
            if self._fault:
                raise Precondition(f"provider is fault-latched: {self._fault}")
            if self._motion_mode is MotionMode.POSE_MOVE:
                raise Busy("pos_command owns the arm; stop it before joint streaming")
            if self._motion_mode is MotionMode.IDLE:
                self._motion_mode = MotionMode.JOINT_STREAM
                self._q_cmd = None
            self._latest_joint_target = target
            self._latest_joint_time = self._clock()

    def _latch_fault_locked(self, message: str) -> None:
        self._fault = message
        self._motion_mode = MotionMode.IDLE
        self._q_cmd = None

    def _abort_stream_locked(self, *, latch: bool, reason: str) -> None:
        adapter = self._adapter
        if adapter is not None:
            try:
                adapter.stop_joint_stream()
            except Exception as error:  # noqa: BLE001
                if latch:
                    self._latch_fault_locked(f"{reason}; stop failed: {error}")
                    return
                raise AdapterError(str(error)) from error
        self._motion_mode = MotionMode.IDLE
        self._q_cmd = None
        if latch:
            self._latch_fault_locked(reason)

    def _control_loop(self) -> None:
        period = self.settings.sdk.control_period_s
        next_tick = self._clock()
        while not self._stop_event.is_set():
            with self._lock:
                if not self._active:
                    break
                if self._motion_mode is MotionMode.JOINT_STREAM:
                    now = self._clock()
                    timeout_s = self.settings.joint_command_timeout_ms / 1000.0
                    if now - self._latest_joint_time > timeout_s:
                        try:
                            self._abort_stream_locked(latch=False, reason="joint_command timeout")
                        except Exception as error:  # noqa: BLE001
                            self._latch_fault_locked(f"joint timeout abort failed: {error}")
                    else:
                        try:
                            adapter = self._adapter_instance()
                            if self._q_cmd is None:
                                self._q_cmd = adapter.actual_joint_positions_rad()
                                adapter.start_joint_stream()
                            step = self.settings.sdk.max_velocity_rad_s * period
                            current = self._q_cmd
                            target = self._latest_joint_target
                            self._q_cmd = tuple(
                                value + max(-step, min(step, desired - value))
                                for value, desired in zip(current, target, strict=True)
                            )
                            adapter.send_joint_target(self._q_cmd)
                        except Exception as error:  # noqa: BLE001
                            self._abort_stream_locked(latch=True, reason=f"joint stream failed: {error}")
            next_tick += period
            delay = next_tick - self._clock()
            if delay < 0.0:
                next_tick = self._clock()
                delay = period
            self._stop_event.wait(delay)

    def _require_motion_ready_locked(self) -> None:
        if not self._active:
            raise Precondition("XiUOS arm provider is not active")
        if not self.settings.motion_enabled:
            raise Precondition("motion_enabled is false")
        if not self._enabled:
            raise Precondition("arm is not enabled")
        if self._fault:
            raise Precondition(f"provider is fault-latched: {self._fault}")

    def set_enabled(self, enabled: bool) -> EnableOutcome:
        with self._lock:
            if not self._active:
                return EnableOutcome(False, "XiUOS arm provider is not active", False)
            adapter = self._adapter_instance()
            if enabled:
                if not self.settings.motion_enabled:
                    return EnableOutcome(False, "motion_enabled is false", False)
                if self._fault:
                    return EnableOutcome(False, f"provider is fault-latched: {self._fault}", False)
                try:
                    state = adapter.state()
                    if state.estop:
                        return EnableOutcome(False, "xs_sdk reports protective stop", False)
                    if not state.enabled:
                        state = adapter.enable_robot(self.settings.enable_timeout_ms)
                    self._enabled = bool(state.enabled)
                    return EnableOutcome(
                        True,
                        "" if state.enabled else "enable dispatch was not confirmed by state readback",
                        bool(state.enabled),
                    )
                except Exception as error:  # noqa: BLE001
                    self._enabled = False
                    return EnableOutcome(False, str(error), False)

            self._motion_generation += 1
            self._motion_mode = MotionMode.IDLE
            self._q_cmd = None
            try:
                adapter.stop_joint_stream()
            except Exception as error:  # noqa: BLE001
                self._latch_fault_locked(f"stop before disable failed: {error}")
                return EnableOutcome(False, f"stop before disable failed: {error}", False)
            try:
                state = adapter.disable_robot(self.settings.disable_timeout_ms)
            except Exception as error:  # noqa: BLE001
                return EnableOutcome(False, str(error), False)
            self._enabled = bool(state.enabled)
            return EnableOutcome(True, "" if not state.enabled else "disable not confirmed", not state.enabled)

    def stop(self) -> StopOutcome:
        with self._lock:
            self._motion_generation += 1
            self._motion_mode = MotionMode.IDLE
            self._q_cmd = None
            adapter = self._adapter if self._active else None
            if adapter is None:
                return StopOutcome(True, "already inactive", False, False, False, True)
            accepted = False
            errors: list[str] = []
            positions_before: tuple[float, ...] | None = None
            try:
                positions_before = adapter.actual_joint_positions_rad()
            except Exception as error:  # noqa: BLE001
                errors.append(f"position read failed: {error}")
            try:
                adapter.stop_joint_stream()
                accepted = True
            except Exception as error:  # noqa: BLE001
                errors.append(str(error))
                self._latch_fault_locked(f"stop failed: {error}")
            queue_cleared = False
            try:
                status = adapter.servo_status()
                queue_cleared = int(status.get("queued_points", 0)) == 0
            except Exception as error:  # noqa: BLE001
                errors.append(f"servo status failed: {error}")
            stationary = False
            if positions_before is not None:
                try:
                    self._sleep(0.1)
                    positions_after = adapter.actual_joint_positions_rad()
                    stationary = max(
                        (abs(a - b) for a, b in zip(positions_before, positions_after, strict=True)),
                        default=0.0,
                    ) <= 0.003
                except Exception as error:  # noqa: BLE001
                    errors.append(f"stationary check failed: {error}")
            stopped = accepted and queue_cleared and stationary
            message = "; ".join(errors)
            return StopOutcome(
                ok=accepted,
                message=message,
                accepted=accepted,
                stopped=stopped,
                stationary_confirmed=stationary,
                queue_cleared=queue_cleared,
            )

    def move_pose(
        self,
        position_m: tuple[float, float, float],
        quaternion_xyzw: tuple[float, float, float, float],
    ) -> None:
        if len(position_m) != 3 or len(quaternion_xyzw) != 4:
            raise InvalidCommand("pose must contain three position values and four quaternion values")
        position_m = _finite_tuple(position_m, "pose.position")
        quaternion_xyzw = _finite_tuple(quaternion_xyzw, "pose.orientation")
        norm = math.sqrt(sum(value * value for value in quaternion_xyzw))
        if not abs(norm - 1.0) <= 1e-6:
            raise InvalidCommand("pose.orientation must be a unit quaternion")

        with self._lock:
            self._require_motion_ready_locked()
            if self._motion_mode is MotionMode.JOINT_STREAM:
                raise Busy("joint_command stream owns the arm; stop it before pos_command")
            if self._motion_mode is MotionMode.POSE_MOVE:
                raise Busy("a pos_command is already active")
            if self.settings.pose_linear_speed_mm_s <= 0.0 or self.settings.pose_linear_accel_mm_s2 <= 0.0:
                raise Precondition(
                    "pos_command is disabled: set pose_linear_speed_mm_s, "
                    "pose_linear_accel_mm_s2 and motion_timeout_ms"
                )
            self._motion_generation += 1
            generation = self._motion_generation
            self._motion_mode = MotionMode.POSE_MOVE
            adapter = self._adapter_instance()

        try:
            adapter.move_linear(
                position_m,
                quaternion_xyzw,
                speed_mm_s=self.settings.pose_linear_speed_mm_s,
                accel_mm_s2=self.settings.pose_linear_accel_mm_s2,
                timeout_ms=self.settings.motion_timeout_ms,
            )
        except Exception as error:  # noqa: BLE001
            with self._lock:
                cancelled = generation != self._motion_generation
                if not cancelled:
                    collision = False
                    try:
                        collision = bool(adapter.state().collision_latched)
                    except Exception:
                        pass
                    code = getattr(error, "code", None)
                    if collision:
                        self._latch_fault_locked("collision latched by xs_sdk")
                    elif code in (-3, -8, -15):
                        self._motion_mode = MotionMode.IDLE
                    elif code == -4:
                        try:
                            adapter.stop_joint_stream()
                            status = adapter.servo_status()
                            if int(status.get("queued_points", 0)) != 0:
                                raise AdapterError("servo queue was not cleared")
                        except Exception as stop_error:  # noqa: BLE001
                            self._latch_fault_locked(f"motion timeout; stop failed: {stop_error}")
                        else:
                            self._motion_mode = MotionMode.IDLE
                    else:
                        try:
                            adapter.stop_joint_stream()
                        except Exception:
                            pass
                        self._latch_fault_locked(f"pose motion failed: {error}")
            if cancelled:
                raise MotionCancelled("pos_command was cancelled by stop/disable") from error
            code = getattr(error, "code", None)
            if code == -4:
                raise MotionTimeout(f"pos_command timed out: {error}") from error
            if code in (-3, -8, -15):
                raise InvalidCommand(str(error)) from error
            raise MotionFailed(str(error)) from error
        else:
            with self._lock:
                if generation != self._motion_generation:
                    raise MotionCancelled("pos_command was cancelled by stop/disable")
                self._motion_mode = MotionMode.IDLE

    def status(self) -> StatusOutcome:
        with self._lock:
            active = self._active
            adapter = self._adapter
            mode = self._motion_mode
            fault = self._fault
            enabled = self._enabled
        if not active or adapter is None:
            return StatusOutcome(
                ok=True,
                message="provider is inactive",
                active=False,
                connected=False,
                powered=False,
                enabled=False,
                estop=False,
                in_pos=False,
                motion_enabled=self.settings.motion_enabled,
                joint_stream_active=False,
                pose_motion_active=False,
                collision_latched=False,
                backend=self.settings.sdk.backend_uri,
                fault=fault,
                joint_names=self.settings.sdk.joint_names,
                lower_rad=self.settings.sdk.lower_rad,
                upper_rad=self.settings.sdk.upper_rad,
            )
        try:
            state = adapter.state()
        except Exception as error:  # noqa: BLE001
            return StatusOutcome(
                ok=False,
                message=str(error),
                active=True,
                connected=False,
                powered=False,
                enabled=enabled,
                estop=False,
                in_pos=False,
                motion_enabled=self.settings.motion_enabled,
                joint_stream_active=mode is MotionMode.JOINT_STREAM,
                pose_motion_active=mode is MotionMode.POSE_MOVE,
                collision_latched=False,
                backend=self.settings.sdk.backend_uri,
                fault=fault,
                joint_names=self.settings.sdk.joint_names,
                lower_rad=self.settings.sdk.lower_rad,
                upper_rad=self.settings.sdk.upper_rad,
            )
        return StatusOutcome(
            ok=True,
            message="",
            active=True,
            connected=state.connected,
            powered=state.powered,
            enabled=state.enabled,
            estop=state.estop,
            in_pos=state.in_pos,
            motion_enabled=self.settings.motion_enabled,
            joint_stream_active=mode is MotionMode.JOINT_STREAM,
            pose_motion_active=mode is MotionMode.POSE_MOVE,
            collision_latched=state.collision_latched,
            backend=self.settings.sdk.backend_uri,
            fault=fault,
            joint_names=self.settings.sdk.joint_names,
            lower_rad=self.settings.sdk.lower_rad,
            upper_rad=self.settings.sdk.upper_rad,
        )
