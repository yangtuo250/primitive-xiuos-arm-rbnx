# SPDX-License-Identifier: MulanPSL-2.0
import math
import unittest

from xiuos_arm.sdk_adapter import AdapterError, SdkAdapter
from xiuos_arm.settings import SdkRuntimeConfig


class FakeRobot:
    instances = []

    def __init__(self, config_path):
        self.config_path = config_path
        self.calls = []
        self.enabled = False
        self.positions_deg = list(range(0, 70, 10))
        self.health = [
            {
                "valid": True,
                "position_deg": float(i * 10),
                "velocity_rpm": 60.0,
                "timestamp_ms": 1.0,
            }
            for i in range(7)
        ]
        FakeRobot.instances.append(self)

    @staticmethod
    def rpy_to_rotation(rpy):
        return [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]

    @staticmethod
    def rotation_to_quaternion(rotation):
        return [0.0, 0.0, 0.0, 1.0]

    @staticmethod
    def quaternion_to_rotation(quat):
        return [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]

    @staticmethod
    def rotation_to_rpy(rotation):
        return [0.0, 0.0, 0.0]

    def login_in(self, endpoint):
        self.calls.append(("login_in", endpoint))

    def login_out(self):
        self.calls.append(("login_out",))

    def get_axis_count(self):
        return 7

    def get_robot_state(self):
        return (False, True, self.enabled)

    def is_in_pos(self):
        return True

    def get_collision_latched(self):
        return False

    def is_logged_in(self):
        return True

    def get_all_joint_health(self):
        return self.health

    def kine_forward(self, joints_deg):
        return [1000.0, 2000.0, 3000.0, 0.0, 0.0, 0.0]

    def get_actual_joint_position(self):
        return list(self.positions_deg)

    def enable_robot(self, timeout_ms):
        self.enabled = True

    def disable_robot(self, timeout_ms):
        self.enabled = False

    def motion_abort(self):
        pass

    def enable_servo_stream(self, enabled):
        pass

    def start_servo_trajectory(self):
        pass

    def servo_joint_move_extended(self, joints_deg, mode, count):
        self.calls.append(("servo", list(joints_deg), mode, count))

    def get_servo_trajectory_status(self):
        return {"queued_points": 0}

    def set_motion_wait_timeout(self, timeout_ms):
        self.calls.append(("wait_timeout", timeout_ms))

    def linear_move(self, pose, mode, speed, accel, block):
        self.calls.append(("linear", list(pose), mode, speed, accel, block))

    def joint_move(self, joints_deg, mode, velocity, accel, block):
        self.calls.append(("joint", list(joints_deg), mode, velocity, accel, block))


class FakeModule:
    Robot = FakeRobot


def make_sdk() -> SdkRuntimeConfig:
    return SdkRuntimeConfig(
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


class AdapterTest(unittest.TestCase):
    def setUp(self):
        FakeRobot.instances.clear()
        self.adapter = SdkAdapter("xs_sdk.json", make_sdk(), sdk_module=FakeModule)
        self.adapter.open()
        self.robot = FakeRobot.instances[0]

    def tearDown(self):
        self.adapter.close()

    def test_open_only_logs_in_and_never_enables(self):
        self.assertFalse(self.robot.enabled)
        self.assertIn(("login_in", ""), self.robot.calls)
        self.assertNotIn("enable_robot", self.robot.calls)

    def test_state_accepts_mapping_result(self):
        original = FakeRobot.get_robot_state
        FakeRobot.get_robot_state = lambda _self: {
            "estop": False,
            "powered": True,
            "enabled": False,
        }
        try:
            state = self.adapter.state()
        finally:
            FakeRobot.get_robot_state = original
        self.assertFalse(state.estop)
        self.assertTrue(state.powered)
        self.assertFalse(state.enabled)

    def test_feedback_converts_units_and_pose(self):
        sample = self.adapter.feedback()
        self.assertAlmostEqual(sample.positions_rad[1], math.radians(10.0))
        self.assertAlmostEqual(sample.velocities_rad_s[0], 2.0 * math.pi)
        self.assertEqual(sample.pose_position_m, (1.0, 2.0, 3.0))
        self.assertEqual(sample.pose_quaternion_xyzw, (0.0, 0.0, 0.0, 1.0))

    def test_feedback_rejects_unupdated_joint(self):
        self.robot.health[0]["updated"] = False
        with self.assertRaisesRegex(AdapterError, "not updated"):
            self.adapter.feedback()

    def test_servo_target_is_converted_to_degrees(self):
        self.adapter.start_joint_stream()
        self.adapter.send_joint_target((math.pi / 2.0,) * 7)
        call = self.robot.calls[-1]
        self.assertEqual(call[0], "servo")
        self.assertAlmostEqual(call[1][0], 90.0)

    def test_linear_move_converts_metres_to_millimetres(self):
        self.adapter.move_linear(
            (0.2, 0.0, 0.3),
            (0.0, 0.0, 0.0, 1.0),
            speed_mm_s=50.0,
            accel_mm_s2=100.0,
            timeout_ms=2000,
        )
        linear = [call for call in self.robot.calls if call[0] == "linear"][-1]
        self.assertEqual(linear[1][:3], [200.0, 0.0, 300.0])
        self.assertEqual(linear[3:], (50.0, 100.0, True))
        self.assertIn(("wait_timeout", 2000), self.robot.calls)

    def test_state_enable_disable_and_auxiliary_methods(self):
        self.assertFalse(self.adapter.state().enabled)
        self.assertTrue(self.adapter.enable_robot(250).enabled)
        self.assertTrue(self.adapter.state().enabled)
        self.assertFalse(self.adapter.disable_robot(250).enabled)
        self.assertEqual(self.adapter.actual_joint_positions_rad()[1], math.radians(10.0))
        self.assertEqual(self.adapter.servo_status()["queued_points"], 0)
        self.adapter.move_joints((0.1,) * 7)
        joint = [call for call in self.robot.calls if call[0] == "joint"][-1]
        self.assertAlmostEqual(joint[1][0], math.degrees(0.1))
        self.adapter.stop_joint_stream()

    def test_pybind_error_code_is_preserved(self):
        def fail(*_args):
            raise RuntimeError("err(-8)")

        with self.assertRaises(AdapterError) as caught:
            self.adapter._call(fail)
        self.assertEqual(caught.exception.code, -8)


if __name__ == "__main__":
    unittest.main()
