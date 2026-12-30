# SPDX-License-Identifier: MulanPSL-2.0
"""Robonix primitive for the seven-axis XiUOS arm over direct gRPC."""

from __future__ import annotations

import logging
import threading
import time

import geometry_msgs_pb2
import grpc
import sensor_msgs_pb2
import xiuos_arm_pb2
from google.protobuf.empty_pb2 import Empty
from robonix_api import Err, Ok, Primitive

from .controller import (
    Busy,
    InvalidCommand,
    MotionCancelled,
    MotionFailed,
    MotionTimeout,
    Precondition,
    XiuosArmController,
)
from .settings import ConfigError, settings_from_config

log = logging.getLogger("xiuos_arm")

provider = Primitive(id="xiuos_arm", namespace="robonix/primitive/arm")
joint_states_publisher = provider.grpc_publisher(
    "robonix/primitive/arm/joint_states", max_messages=4, max_bytes=1024 * 1024
)
end_pose_publisher = provider.grpc_publisher(
    "robonix/primitive/arm/end_pose", max_messages=4, max_bytes=1024 * 1024
)

_settings = None
_controller: XiuosArmController | None = None
_feedback_stop = threading.Event()
_feedback_thread: threading.Thread | None = None
_last_feedback_log = 0.0
_last_joint_command_log = 0.0


def _stamp_now(header) -> None:
    now_ns = time.time_ns()
    seconds, nanoseconds = divmod(now_ns, 1_000_000_000)
    header.stamp.sec = seconds
    header.stamp.nanosec = nanoseconds


def _feedback_loop() -> None:
    global _last_feedback_log
    while not _feedback_stop.is_set():
        controller = _controller
        settings = _settings
        if controller is None or settings is None:
            _feedback_stop.wait(0.1)
            continue
        period = 1.0 / settings.state_publish_hz
        try:
            sample = controller.get_feedback()

            state = sensor_msgs_pb2.JointState()
            _stamp_now(state.header)
            state.header.frame_id = settings.base_frame
            state.name.extend(settings.sdk.joint_names)
            state.position.extend(sample.positions_rad)
            state.velocity.extend(sample.velocities_rad_s)
            # xs_sdk has no calibrated torque feedback; leave effort empty.
            joint_states_publisher.publish(state)

            pose = geometry_msgs_pb2.Pose()
            pose.position.x, pose.position.y, pose.position.z = sample.pose_position_m
            (
                pose.orientation.x,
                pose.orientation.y,
                pose.orientation.z,
                pose.orientation.w,
            ) = sample.pose_quaternion_xyzw
            end_pose_publisher.publish(pose)
        except Exception as error:  # noqa: BLE001 - feedback loop must survive transient failures
            now = time.monotonic()
            if now - _last_feedback_log >= 5.0:
                log.warning("feedback unavailable; suppressing repeated errors: %s", error)
                _last_feedback_log = now
        _feedback_stop.wait(period)


def _abort(context, error: Exception) -> None:
    if isinstance(error, InvalidCommand):
        code = grpc.StatusCode.INVALID_ARGUMENT
    elif isinstance(error, Busy):
        code = grpc.StatusCode.RESOURCE_EXHAUSTED
    elif isinstance(error, Precondition):
        code = grpc.StatusCode.FAILED_PRECONDITION
    elif isinstance(error, MotionTimeout):
        code = grpc.StatusCode.DEADLINE_EXCEEDED
    elif isinstance(error, MotionCancelled):
        code = grpc.StatusCode.CANCELLED
    elif isinstance(error, MotionFailed):
        code = grpc.StatusCode.ABORTED
    else:
        code = grpc.StatusCode.ABORTED
    context.abort(code, str(error))


@provider.on_init
def initialize(config):
    global _settings
    try:
        _settings = settings_from_config(config)
    except ConfigError as error:
        return Err(str(error))
    return Ok()


@provider.on_activate
def activate():
    global _controller, _feedback_thread
    if _settings is None:
        return Err("provider was not initialized")
    if _controller is not None:
        return Ok()
    controller = XiuosArmController(_settings)
    try:
        controller.activate()
    except Exception as error:  # noqa: BLE001 - lifecycle must report a clear reason
        return Err(str(error))
    _controller = controller
    _feedback_stop.clear()
    _feedback_thread = threading.Thread(
        target=_feedback_loop, name="xiuos-arm-feedback", daemon=True
    )
    _feedback_thread.start()
    return Ok()


@provider.on_deactivate
def deactivate():
    global _controller, _feedback_thread
    _feedback_stop.set()
    thread, _feedback_thread = _feedback_thread, None
    if thread is not None and thread is not threading.current_thread():
        thread.join(timeout=2.0)
    controller, _controller = _controller, None
    if controller is None:
        return Ok()
    errors = controller.deactivate()
    if errors:
        return Err("; ".join(errors))
    return Ok()


@provider.on_shutdown
def shutdown():
    return deactivate()


@provider.grpc_topic_in("robonix/primitive/arm/joint_command")
def joint_command(state) -> None:
    """Receive named arm targets; latest target is consumed by the 125 Hz loop."""
    global _last_joint_command_log
    controller = _controller
    if controller is None:
        log.warning("joint_command rejected: provider is not active")
        return
    try:
        if state.velocity:
            raise InvalidCommand("joint_command velocity must be empty")
        if state.effort:
            raise InvalidCommand("joint_command effort must be empty")
        controller.submit_joint_command(tuple(state.name), tuple(state.position))
    except Exception as error:  # noqa: BLE001 - topic_in has no per-message reply
        now = time.monotonic()
        if now - _last_joint_command_log >= 1.0:
            log.warning("joint_command rejected: %s", error)
            _last_joint_command_log = now


@provider.grpc("robonix/primitive/arm/pos_command")
def pos_command(requests, context):
    """Accept exactly one Pose per stream and return after the SDK move."""
    controller = _controller
    if controller is None:
        context.abort(grpc.StatusCode.FAILED_PRECONDITION, "XiUOS arm provider is not active")
    try:
        iterator = iter(requests)
        pose = next(iterator, None)
        if pose is None:
            raise InvalidCommand("pos_command stream must contain exactly one Pose")
        try:
            next(iterator)
        except StopIteration:
            pass
        else:
            raise InvalidCommand("pos_command stream must contain exactly one Pose")
        controller.move_pose(
            (pose.position.x, pose.position.y, pose.position.z),
            (
                pose.orientation.x,
                pose.orientation.y,
                pose.orientation.z,
                pose.orientation.w,
            ),
        )
    except Exception as error:  # noqa: BLE001 - map into a gRPC status
        _abort(context, error)
    return Empty()


@provider.grpc("robonix/primitive/arm/enable")
def enable(request):
    controller = _controller
    if controller is None:
        return xiuos_arm_pb2.Enable_Response(
            ok=False, message="XiUOS arm provider is not active", confirmed=False
        )
    try:
        outcome = controller.set_enabled(bool(request.enabled))
    except Exception as error:  # noqa: BLE001
        return xiuos_arm_pb2.Enable_Response(ok=False, message=str(error), confirmed=False)
    return xiuos_arm_pb2.Enable_Response(
        ok=outcome.ok, message=outcome.message, confirmed=outcome.confirmed
    )


@provider.grpc("robonix/primitive/arm/stop")
def stop(_request):
    controller = _controller
    if controller is None:
        return xiuos_arm_pb2.Stop_Response(
            ok=False,
            message="XiUOS arm provider is not active",
            accepted=False,
            stopped=False,
            stationary_confirmed=False,
            queue_cleared=False,
        )
    try:
        outcome = controller.stop()
    except Exception as error:  # noqa: BLE001
        return xiuos_arm_pb2.Stop_Response(
            ok=False,
            message=str(error),
            accepted=False,
            stopped=False,
            stationary_confirmed=False,
            queue_cleared=False,
        )
    return xiuos_arm_pb2.Stop_Response(
        ok=outcome.ok,
        message=outcome.message,
        accepted=outcome.accepted,
        stopped=outcome.stopped,
        stationary_confirmed=outcome.stationary_confirmed,
        queue_cleared=outcome.queue_cleared,
    )


@provider.grpc("robonix/primitive/arm/status")
def status(_request):
    controller = _controller
    if controller is None:
        return xiuos_arm_pb2.Status_Response(
            ok=True,
            message="provider is inactive",
            active=False,
            connected=False,
            powered=False,
            enabled=False,
            estop=False,
            in_pos=False,
            motion_enabled=bool(_settings and _settings.motion_enabled),
            joint_stream_active=False,
            pose_motion_active=False,
            collision_latched=False,
            backend=str(_settings.sdk.backend_uri) if _settings else "",
            fault="",
            joint_names=list(_settings.sdk.joint_names) if _settings else [],
            lower_rad=list(_settings.sdk.lower_rad) if _settings else [],
            upper_rad=list(_settings.sdk.upper_rad) if _settings else [],
        )
    outcome = controller.status()
    return xiuos_arm_pb2.Status_Response(
        ok=outcome.ok,
        message=outcome.message,
        active=outcome.active,
        connected=outcome.connected,
        powered=outcome.powered,
        enabled=outcome.enabled,
        estop=outcome.estop,
        in_pos=outcome.in_pos,
        motion_enabled=outcome.motion_enabled,
        joint_stream_active=outcome.joint_stream_active,
        pose_motion_active=outcome.pose_motion_active,
        collision_latched=outcome.collision_latched,
        backend=outcome.backend,
        fault=outcome.fault,
        joint_names=list(outcome.joint_names),
        lower_rad=list(outcome.lower_rad),
        upper_rad=list(outcome.upper_rad),
    )


def main() -> int:
    provider.run()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
