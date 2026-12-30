# SPDX-License-Identifier: MulanPSL-2.0
import copy
import json
import tempfile
import unittest
from pathlib import Path

from xiuos_arm.settings import ConfigError, settings_from_config


def _write_json(path: Path, value: dict) -> Path:
    path.write_text(json.dumps(value), encoding="utf-8")
    return path


class SettingsTest(unittest.TestCase):
    def setUp(self) -> None:
        self.tmp = tempfile.TemporaryDirectory()
        self.root = Path(self.tmp.name)
        self.calibration = self.root / "calibration.json"
        self.kinematics = self.root / "kinematics.json"
        self.urdf = self.root / "arm.urdf"
        self.urdf.write_text("<robot name='arm'/>", encoding="utf-8")
        self.kinematics.write_text("{}", encoding="utf-8")
        joints = []
        for i in range(1, 8):
            joints.append({
                "name": f"J{i}",
                "lower_rad": -0.5,
                "upper_rad": 0.5,
            })
        _write_json(self.calibration, {
            "robot": {"max_velocity_rad_s": 0.3},
            "joints": joints,
        })
        self.sdk = _write_json(self.root / "xs_sdk.json", {
            "backend": {"uri": "loopback://", "period_ms": 8},
            "safety": {
                "watchdog_timeout_ms": 100,
                "max_velocity_deg_s": 17.2,
                "max_acceleration_deg_s2": 28.65,
            },
            "kinematics": {"path": str(self.kinematics)},
            "collision": {
                "enabled": True,
                "source": "urdf_fcl",
                "urdf_path": str(self.urdf),
            },
            "calibration_file": str(self.calibration),
        })
        self.config = {
            "sdk_config": str(self.sdk),
            "motion_enabled": False,
            "state_publish_hz": 50.0,
        }

    def tearDown(self) -> None:
        self.tmp.cleanup()

    def test_valid_config_reads_calibration_and_sdk_limits(self) -> None:
        settings = settings_from_config(self.config)
        self.assertEqual(settings.sdk.joint_names, tuple(f"J{i}" for i in range(1, 8)))
        self.assertAlmostEqual(settings.sdk.control_period_s, 0.008)
        self.assertAlmostEqual(settings.sdk.feedback_timeout_s, 0.1)
        self.assertFalse(settings.motion_enabled)

    def test_relative_sdk_config_is_rejected(self) -> None:
        cfg = dict(self.config, sdk_config="xs_sdk.json")
        with self.assertRaisesRegex(ConfigError, "absolute path"):
            settings_from_config(cfg)

    def test_motion_requires_collision_checker(self) -> None:
        sdk = json.loads(self.sdk.read_text(encoding="utf-8"))
        sdk["collision"]["enabled"] = False
        _write_json(self.sdk, sdk)
        cfg = dict(self.config, motion_enabled=True)
        with self.assertRaisesRegex(ConfigError, "collision.enabled=true"):
            settings_from_config(cfg)

    def test_disabled_collision_does_not_require_a_source(self) -> None:
        sdk = json.loads(self.sdk.read_text(encoding="utf-8"))
        sdk["collision"] = {"enabled": False}
        _write_json(self.sdk, sdk)
        settings = settings_from_config(self.config)
        self.assertFalse(settings.sdk.collision_enabled)

    def test_home_requires_explicit_seven_radian_pose(self) -> None:
        cfg = dict(
            self.config,
            motion_enabled=True,
            return_home_on_deactivate=True,
            home_joints_rad=[],
        )
        with self.assertRaisesRegex(ConfigError, "home_joints_rad"):
            settings_from_config(cfg)

    def test_pose_requires_both_speed_and_accel(self) -> None:
        cfg = dict(self.config, pose_linear_speed_mm_s=10.0)
        with self.assertRaisesRegex(ConfigError, "must both be > 0"):
            settings_from_config(cfg)

    def test_enable_on_activate_requires_motion_gate(self) -> None:
        cfg = dict(self.config, enable_on_activate=True)
        with self.assertRaisesRegex(ConfigError, "motion_enabled=true"):
            settings_from_config(cfg)


if __name__ == "__main__":
    unittest.main()
