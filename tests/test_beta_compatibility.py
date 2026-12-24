"""Catch library changes that would otherwise fail without an error."""

import unittest

import wpilib

from hardware.phoenix import new_cancoder_config, new_talon_fx_config
from robot import MyRobot


class BetaCompatibilityTests(unittest.TestCase):
    def test_device_configs_do_not_share_settings(self):
        steer = new_talon_fx_config()
        steer.feedback.feedback_remote_sensor_id = 13
        steer.slot0.k_p = 24.0
        drive = new_talon_fx_config()
        self.assertEqual(drive.feedback.feedback_remote_sensor_id, 0)
        self.assertEqual(drive.slot0.k_p, 0.0)

        first_encoder = new_cancoder_config()
        first_encoder.magnet_sensor.magnet_offset = 0.25
        self.assertEqual(new_cancoder_config().magnet_sensor.magnet_offset, 0.0)

    def test_robot_mode_methods_still_exist_in_wpilib(self):
        # A renamed callback, such as disabled_init, would never be called.
        suffixes = ("_init", "_exit", "_start", "_end", "_periodic")
        callbacks = [
            name for name in vars(MyRobot)
            if name.endswith(suffixes) and not name.startswith("_")
        ]
        self.assertIn("disabled_start", callbacks)
        for name in callbacks:
            with self.subTest(callback=name):
                self.assertTrue(hasattr(wpilib.TimedRobot, name))


if __name__ == "__main__":
    unittest.main()
