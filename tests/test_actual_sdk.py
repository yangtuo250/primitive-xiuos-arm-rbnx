# SPDX-License-Identifier: MulanPSL-2.0
"""Optional integration test against the real xs_sdk Python binding.

Set XS_SDK_CONFIG to an absolute xs_sdk config in an environment with
``xs_robot`` importable. The config may use loopback, MuJoCo or hardware.
When hardware is selected, the explicit XS_SDK_CONFIG is the operator's opt-in;
the test always attempts to return to zero and disable before logout.
"""

import json
import os
import time
import unittest
from pathlib import Path

from xiuos_arm.controller import XiuosArmController
from xiuos_arm.settings import settings_from_config

SDK_CONFIG = os.environ.get("XS_SDK_CONFIG", "")
try:
    import xs_robot  # noqa: F401
except Exception:  # pragma: no cover - optional native dependency
    xs_robot = None


@unittest.skipUnless(xs_robot is not None and SDK_CONFIG, "real xs_sdk binding/config not available")
class ActualSdkTest(unittest.TestCase):
    def test_joint_stream_zero_then_disable(self) -> None:
        config_path = Path(SDK_CONFIG).expanduser().resolve()
        raw = json.loads(config_path.read_text(encoding="utf-8"))
        backend = str(raw.get("backend", {}).get("uri", ""))
        if not backend.startswith(("loopback://", "mujoco://", "usbcanfd://", "canfd://")):
            self.skipTest(f"unsupported backend URI: {backend}")

        settings = settings_from_config({
            "sdk_config": str(config_path),
            "motion_enabled": True,
            "joint_command_timeout_ms": 500,
        })
        controller = XiuosArmController(settings)
        names = settings.sdk.joint_names
        zero = (0.0,) * 7
        arm_enabled = False

        def stream_until(target: tuple[float, ...], reached, timeout_s: float) -> None:
            deadline = time.monotonic() + timeout_s
            last_error = None
            while time.monotonic() < deadline:
                controller.submit_joint_command(names, target)
                try:
                    if reached(controller.get_feedback()):
                        return
                except Exception as error:  # noqa: BLE001 - retry until the motion deadline
                    last_error = error
                time.sleep(0.01)
            raise AssertionError(f"target was not reached before timeout; last feedback error: {last_error}")

        def safe_teardown() -> None:
            try:
                if controller.status().active:
                    if controller.status().enabled:
                        try:
                            stream_until(zero, lambda sample: max(abs(x) for x in sample.positions_rad) < 0.02, 5.0)
                        except Exception:
                            pass
                        controller.stop()
                    controller.set_enabled(False)
            finally:
                controller.deactivate()

        controller.activate()
        self.addCleanup(safe_teardown)
        try:
            self.assertFalse(controller.status().enabled)
            enable = controller.set_enabled(True)
            self.assertTrue(enable.confirmed)
            arm_enabled = True
            target = (0.0, 0.03, 0.0, 0.0, 0.0, 0.0, 0.0)
            stream_until(
                target,
                lambda sample: abs(sample.positions_rad[1] - 0.03) <= 0.015,
                3.0,
            )
            controller.stop()
            self.assertAlmostEqual(controller.get_feedback().positions_rad[1], 0.03, delta=0.015)

            # Required hardware teardown order: zero -> confirm -> disable.
            stream_until(
                zero,
                lambda sample: max(abs(value) for value in sample.positions_rad) < 0.02,
                5.0,
            )
            controller.stop()
            zero_sample = controller.get_feedback()
            self.assertLess(max(abs(value) for value in zero_sample.positions_rad), 0.02)
            disable = controller.set_enabled(False)
            self.assertTrue(disable.confirmed)
            arm_enabled = False
            self.assertFalse(controller.status().enabled)
        finally:
            if arm_enabled and controller.status().active:
                try:
                    stream_until(
                        zero,
                        lambda sample: max(abs(value) for value in sample.positions_rad) < 0.02,
                        5.0,
                    )
                    controller.stop()
                except Exception:
                    pass
                controller.set_enabled(False)


if __name__ == "__main__":
    unittest.main()
