"""Verify that drive() and stop() coordinate all four modules."""

import math
import time
import unittest
from contextlib import ExitStack, contextmanager
from unittest.mock import patch

from wpilib.simulation import DriverStationSim

from config import swerve as swerve_config
from config import timing
from simulation.drivetrain_sim import DrivetrainSim
from subsystems.swerve.drivetrain import Drivetrain


class DrivetrainDriveTests(unittest.TestCase):
    def setUp(self):
        self.drivetrain = Drivetrain()
        self.addCleanup(self.drivetrain.gyro.close)
        # Name the corners here so a wrong order in Drivetrain.modules is caught.
        self.modules = (
            self.drivetrain.front_left,
            self.drivetrain.front_right,
            self.drivetrain.back_left,
            self.drivetrain.back_right,
        )
        for module in self.modules:
            self.addCleanup(module.drive_motor.close)
            self.addCleanup(module.steer_motor.close)
            self.addCleanup(module.encoder.close)
        self.sim = DrivetrainSim(self.drivetrain)

        self.addCleanup(self.disable_robot)
        DriverStationSim.set_ds_attached(True)
        DriverStationSim.set_enabled(True)

    def disable_robot(self):
        DriverStationSim.set_enabled(False)
        DriverStationSim.notify_new_data()
        DriverStationSim.reset_data()

    def drive_for(self, cycles, *command):
        for _ in range(cycles):
            DriverStationSim.notify_new_data()
            self.drivetrain.drive(*command)
            self.sim.update(timing.LOOP_PERIOD_S)
            time.sleep(timing.LOOP_PERIOD_S)

    def assert_wheel_motion(self, expected):
        """Compare (forward, left) wheel velocity, so a reversed wheel at 180 degrees matches."""
        for index, (module, (forward, left)) in enumerate(zip(self.modules, expected)):
            with self.subTest(module=index):
                speed = module.get_drive_velocity_mps()
                angle_rad = module.get_steer_angle_turns() * math.tau
                self.assertAlmostEqual(speed * math.cos(angle_rad), forward, delta=0.1)
                self.assertAlmostEqual(speed * math.sin(angle_rad), left, delta=0.1)

    def assert_all_drive_outputs_zero(self):
        for module in self.modules:
            self.assertEqual(module._drive_request.output, 0.0)

    def test_forward_strafe_and_spin_move_each_wheel_correctly(self):
        # Spin speed at each wheel is omega times its distance from the center on each axis.
        spin = 3.0
        x = spin * swerve_config.TEST_WHEELBASE_M / 2
        y = spin * swerve_config.TEST_TRACK_WIDTH_M / 2
        cases = (
            ("forward", (2.0, 0.0, 0.0), ((2.0, 0.0),) * 4),
            ("strafe left", (0.0, 2.0, 0.0), ((0.0, 2.0),) * 4),
            ("spin", (0.0, 0.0, spin), ((-y, x), (y, x), (-y, -x), (y, -x))),
        )
        for name, command, expected in cases:
            with self.subTest(motion=name):
                self.drive_for(50, *command)
                self.assert_wheel_motion(expected)

    def test_wheel_speeds_are_limited_together(self):
        vx, omega = 4.0, 5.0
        x = omega * swerve_config.TEST_WHEELBASE_M / 2
        y = omega * swerve_config.TEST_TRACK_WIDTH_M / 2
        raw = [(vx - y, x), (vx + y, x), (vx - y, -x), (vx + y, -x)]
        scale = swerve_config.MAX_DRIVE_SPEED_MPS / max(math.hypot(*wheel) for wheel in raw)
        self.assertLess(scale, 1.0)  # The request must exceed the limit to test it.

        with self.capture_targets() as mocks:
            self.drivetrain.drive(vx, 0.0, omega)
        targets = [mock.call_args.args[0] for mock in mocks]
        for target, (forward, left) in zip(targets, raw):
            self.assertLessEqual(target.velocity, swerve_config.MAX_DRIVE_SPEED_MPS + 1e-9)
            self.assertAlmostEqual(target.velocity * target.angle.cos(), forward * scale)
            self.assertAlmostEqual(target.velocity * target.angle.sin(), left * scale)

    @contextmanager
    def capture_targets(self):
        """Replace each corner's command with a mock that records its target."""
        with ExitStack() as patches:
            yield [
                patches.enter_context(patch.object(module, "set_desired_state"))
                for module in self.modules
            ]

    def test_lost_encoder_stops_every_module(self):
        self.drive_for(10, 2.0, 0.0, 0.0)
        with patch.object(self.drivetrain.back_left, "get_steer_angle_turns", return_value=None):
            self.drivetrain.drive(2.0, 0.0, 0.0)
        self.assert_all_drive_outputs_zero()

    def test_failed_command_stops_every_module_and_keeps_the_error(self):
        self.drive_for(10, 2.0, 0.0, 0.0)
        failure = RuntimeError("back left failed")
        with patch.object(self.drivetrain.back_left, "set_steer_angle_turns", side_effect=failure):
            with self.assertRaises(RuntimeError) as caught:
                self.drivetrain.drive(2.0, 0.0, 0.0)
        self.assertIs(caught.exception, failure)
        self.assert_all_drive_outputs_zero()

    def test_stop_reaches_every_module_and_raises_the_first_error(self):
        first, second = RuntimeError("front left"), RuntimeError("back left")
        with (
            patch.object(self.drivetrain.front_left, "stop", side_effect=first) as front_left,
            patch.object(self.drivetrain.front_right, "stop") as front_right,
            patch.object(self.drivetrain.back_left, "stop", side_effect=second) as back_left,
            patch.object(self.drivetrain.back_right, "stop") as back_right,
        ):
            with self.assertRaises(RuntimeError) as caught:
                self.drivetrain.stop()
        self.assertIs(caught.exception, first)
        for stop in (front_left, front_right, back_left, back_right):
            stop.assert_called_once_with()

    def test_stop_brings_moving_wheels_to_rest(self):
        self.drive_for(40, 2.0, 0.0, 0.0)
        self.assert_wheel_motion(((2.0, 0.0),) * 4)
        self.drivetrain.stop()
        for _ in range(50):
            DriverStationSim.notify_new_data()
            self.sim.update(timing.LOOP_PERIOD_S)
            time.sleep(timing.LOOP_PERIOD_S)
        self.assert_wheel_motion(((0.0, 0.0),) * 4)


if __name__ == "__main__":
    unittest.main()
