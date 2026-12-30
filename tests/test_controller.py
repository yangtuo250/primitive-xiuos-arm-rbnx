# SPDX-License-Identifier: MulanPSL-2.0
import math
import threading
import time
import unittest
from dataclasses import dataclass
from pathlib import Path

from xiuos_arm.controller import (
    Busy,
    InvalidCommand,
    MotionTimeout,
    Precondition,
    XiuosArmController,
)
from xiuos_arm.sdk_adapter import AdapterError, RobotState
from xiuos_arm.settings import Settings, SdkRuntimeConfig


@dataclass
class FakeFeedback:
    positions_rad: tuple[float, ...]
    velocities_rad_s: tuple[float, ...]
    pose_position_m: tuple[float, float, float]
    pose_quaternion_xyzw: tuple[float, float, float, float]
    health: tuple[dict, ...] = ()
    received_at: float = 0.0


class FakeAdapter:
    def __init__(self) -> None:
        self.open_count = 0
        self.close_count = 0
        self.enable_calls = []
        self.disable_calls = []
        self.abort_calls = 0
        self.start_calls = 0
        self.sent: list[tuple[float, ...]] = []
        self.linear_calls = []
        self.home_calls = []
        self.enabled = False
        self.estop = False
        self.collision = False
        self.feedback_error: Exception | None = None
        self.stop_error: Exception | None = None
        self.move_error: Exception | None = None
        self.positions = (0.0,) * 7
        self.events = []

    def open(self):
        self.open_count += 1

    def close(self):
        self.close_count += 1

    def state(self):
        return RobotState(
            connected=True,
            powered=True,
            enabled=self.enabled,
            estop=self.estop,
            in_pos=True,
            collision_latched=self.collision,
        )

    def feedback(self):
        if self.feedback_error:
            raise self.feedback_error
        return FakeFeedback(
            self.positions,
            (0.0,) * 7,
            (0.2, 0.0, 0.3),
            (0.0, 0.0, 0.0, 1.0),
        )

    def actual_joint_positions_rad(self):
        return self.positions

    def enable_robot(self, timeout_ms):
        self.enable_calls.append(timeout_ms)
        self.events.append("enable")
        self.enabled = True
        return self.state()

    def disable_robot(self, timeout_ms):
        self.disable_calls.append(timeout_ms)
        self.events.append("disable")
        self.enabled = False
        return self.state()

    def motion_abort(self):
        self.abort_calls += 1
        self.events.append("abort")

    def start_joint_stream(self):
        self.start_calls += 1
        self.events.append("start_stream")

    def send_joint_target(self, target):
        self.sent.append(tuple(target))

    def stop_joint_stream(self):
        self.abort_calls += 1
        self.events.append("stop_stream")
        if self.stop_error:
            raise self.stop_error

    def servo_status(self):
        return {"queued_points": 0}

    def move_linear(self, position_m, quaternion_xyzw, *, speed_mm_s, accel_mm_s2, timeout_ms):
        self.linear_calls.append((position_m, quaternion_xyzw, speed_mm_s, accel_mm_s2, timeout_ms))
        if self.move_error:
            raise self.move_error

    def move_joints(self, positions_rad):
        self.home_calls.append(tuple(positions_rad))


def make_settings(**overrides) -> Settings:
    sdk = SdkRuntimeConfig(
        backend_uri="loopback://",
        control_period_s=0.008,
        joint_names=tuple(f"J{i}" for i in range(1, 8)),
        lower_rad=(-1.0,) * 7,
        upper_rad=(1.0,) * 7,
        max_velocity_rad_s=0.3,
        max_acceleration_rad_s2=0.5,
        feedback_timeout_s=0.1,
        collision_enabled=True,
    )
    values = dict(
        sdk_config=Path("xs_sdk.json"),
        sdk=sdk,
        motion_enabled=True,
        enable_on_activate=False,
        return_home_on_deactivate=False,
        home_joints_rad=(),
        base_frame="base_link",
        state_publish_hz=50.0,
        joint_command_timeout_ms=30,
        pose_linear_speed_mm_s=50.0,
        pose_linear_accel_mm_s2=100.0,
        motion_timeout_ms=1000,
        enable_timeout_ms=100,
        disable_timeout_ms=100,
    )
    values.update(overrides)
    return Settings(**values)


def names():
    return tuple(f"J{i}" for i in range(1, 8))


class ControllerTest(unittest.TestCase):
    def setUp(self) -> None:
        self.adapter = FakeAdapter()
        self.controller = XiuosArmController(
            make_settings(), adapter=self.adapter, sleep=lambda _: None
        )
        self.controller.activate()

    def tearDown(self) -> None:
        self.controller.deactivate()

    def test_activate_never_enables_implicitly(self) -> None:
        self.assertFalse(self.adapter.enable_calls)
        with self.assertRaises(Precondition):
            self.controller.submit_joint_command(names(), (0.0,) * 7)

    def test_explicit_enable_and_125_hz_latest_target(self) -> None:
        outcome = self.controller.set_enabled(True)
        self.assertTrue(outcome.ok and outcome.confirmed)
        self.controller.submit_joint_command(names(), (0.2,) * 7)
        self.controller.submit_joint_command(names(), (0.4,) * 7)
        deadline = time.monotonic() + 0.2
        while not self.adapter.sent and time.monotonic() < deadline:
            time.sleep(0.005)
        self.assertTrue(self.adapter.sent)
        self.assertLessEqual(max(abs(v) for v in self.adapter.sent[-1]), 0.1)

    def test_joint_stream_timeout_aborts_and_exits_stream(self) -> None:
        self.controller.set_enabled(True)
        self.controller.submit_joint_command(names(), (0.1,) * 7)
        time.sleep(0.12)
        self.assertGreater(self.adapter.abort_calls, 0)
        self.assertFalse(self.controller.status().joint_stream_active)

    def test_disable_aborts_before_disabling(self) -> None:
        self.controller.set_enabled(True)
        outcome = self.controller.set_enabled(False)
        self.assertTrue(outcome.ok and outcome.confirmed)
        self.assertFalse(self.adapter.enabled)
        self.assertLess(self.adapter.events.index("stop_stream"), self.adapter.events.index("disable"))

    def test_pose_uses_explicit_units_and_is_serialized(self) -> None:
        self.controller.set_enabled(True)
        self.controller.move_pose((0.2, 0.0, 0.3), (0.0, 0.0, 0.0, 1.0))
        self.assertEqual(len(self.adapter.linear_calls), 1)
        pos, quat, speed, accel, timeout = self.adapter.linear_calls[0]
        self.assertEqual(pos, (0.2, 0.0, 0.3))
        self.assertEqual(speed, 50.0)
        self.assertEqual(accel, 100.0)
        self.assertEqual(timeout, 1000)
        self.assertFalse(self.controller.status().pose_motion_active)

    def test_invalid_pose_quaternion_is_rejected_before_sdk(self) -> None:
        self.controller.set_enabled(True)
        with self.assertRaises(InvalidCommand):
            self.controller.move_pose((0.2, 0.0, 0.3), (0.0, 0.0, 0.0, 2.0))
        self.assertFalse(self.adapter.linear_calls)

    def test_pose_command_independent_of_joint_stream_mode(self) -> None:
        self.controller.set_enabled(True)
        self.controller.submit_joint_command(names(), (0.0,) * 7)
        with self.assertRaises(Busy):
            self.controller.move_pose((0.2, 0.0, 0.3), (0.0, 0.0, 0.0, 1.0))

    def test_collision_latch_becomes_provider_fault(self) -> None:
        self.controller.set_enabled(True)
        self.adapter.collision = True
        self.adapter.move_error = AdapterError("collision", code=-20)
        with self.assertRaises(Exception):
            self.controller.move_pose((0.2, 0.0, 0.3), (0.0, 0.0, 0.0, 1.0))
        self.assertIn("collision", self.controller.fault)

    def test_stop_reports_queue_and_stationary_state(self) -> None:
        self.controller.set_enabled(True)
        outcome = self.controller.stop()
        self.assertTrue(outcome.ok)
        self.assertTrue(outcome.accepted)
        self.assertTrue(outcome.queue_cleared)
        self.assertTrue(outcome.stationary_confirmed)
        self.assertTrue(outcome.stopped)

    def test_stop_failure_latches_fault(self) -> None:
        self.controller.set_enabled(True)
        self.adapter.stop_error = AdapterError("stop failed")
        outcome = self.controller.stop()
        self.assertFalse(outcome.ok)
        self.assertFalse(outcome.accepted)
        self.assertIn("stop failed", self.controller.fault)

    def test_activation_requires_valid_feedback(self) -> None:
        adapter = FakeAdapter()
        adapter.feedback_error = AdapterError("feedback invalid")
        controller = XiuosArmController(make_settings(), adapter=adapter, sleep=lambda _: None)
        with self.assertRaises(Precondition):
            controller.activate()
        self.assertFalse(controller.status().active)

    def test_pose_timeout_aborts_and_returns_to_idle(self) -> None:
        self.controller.set_enabled(True)
        self.adapter.move_error = AdapterError("err(-4)", code=-4)
        with self.assertRaises(MotionTimeout):
            self.controller.move_pose((0.2, 0.0, 0.3), (0.0, 0.0, 0.0, 1.0))
        self.assertFalse(self.controller.status().pose_motion_active)
        self.assertEqual(self.controller.fault, "")

    def test_enable_on_activate_is_opt_in(self) -> None:
        adapter = FakeAdapter()
        controller = XiuosArmController(
            make_settings(enable_on_activate=True), adapter=adapter, sleep=lambda _: None
        )
        try:
            controller.activate()
            self.assertTrue(adapter.enabled)
            self.assertTrue(controller.status().enabled)
        finally:
            controller.deactivate()

    def test_deactivate_homes_before_disable_when_configured(self) -> None:
        adapter = FakeAdapter()
        home = (0.01,) * 7
        controller = XiuosArmController(
            make_settings(return_home_on_deactivate=True, home_joints_rad=home),
            adapter=adapter,
            sleep=lambda _: None,
        )
        controller.activate()
        controller.set_enabled(True)
        self.assertEqual(controller.deactivate(), [])
        self.assertEqual(adapter.home_calls, [home])
        self.assertFalse(adapter.enabled)
        self.assertLess(adapter.events.index("stop_stream"), adapter.events.index("disable"))


if __name__ == "__main__":
    unittest.main()
