"""Drive all four modules through teleop using the simulated Driver Station."""

import math
import time
import unittest
from unittest.mock import MagicMock, patch

from hal import RobotMode
from wpilib.simulation import DriverStationSim, XboxControllerSim

from config import driver, timing
from config import swerve as swerve_config
from robot import MyRobot


class TeleopDriveTests(unittest.TestCase):
    def setUp(self):
        self.robot = MyRobot()
        drivetrain = self.robot.drivetrain
        self.modules = (
            drivetrain.front_left,
            drivetrain.front_right,
            drivetrain.back_left,
            drivetrain.back_right,
        )
        self.addCleanup(drivetrain.gyro.close)
        for module in self.modules:
            self.addCleanup(module.drive_motor.close)
            self.addCleanup(module.steer_motor.close)
            self.addCleanup(module.encoder.close)
        self.stick = XboxControllerSim(self.robot.controller)
        self.addCleanup(DriverStationSim.reset_data)
        self.addCleanup(self.disable)
        DriverStationSim.set_ds_attached(True)
        DriverStationSim.set_robot_mode(RobotMode.TELEOPERATED)
        self.set_sticks()
        DriverStationSim.set_enabled(True)

    def disable(self):
        DriverStationSim.set_enabled(False)
        self.tick(10)

    def tick(self, count):
        for _ in range(count):
            DriverStationSim.notify_new_data()
            self.robot._loop_func()
            time.sleep(timing.LOOP_PERIOD_S)

    def set_sticks(self, left_y=0.0, left_x=0.0, right_x=0.0, a_button=False):
        self.stick.set_left_y(left_y)
        self.stick.set_left_x(left_x)
        self.stick.set_right_x(right_x)
        self.stick.set_a_button(a_button)

    def assert_wheel_motion(self, expected):
        """Compare (forward, left) wheel velocity, so a reversed wheel at 180 degrees matches."""
        for index, (module, (forward, left)) in enumerate(zip(self.modules, expected)):
            with self.subTest(module=index):
                speed = module.get_drive_velocity_mps()
                angle_rad = module.get_steer_angle_turns() * math.tau
                self.assertAlmostEqual(speed * math.cos(angle_rad), forward, delta=0.15)
                self.assertAlmostEqual(speed * math.sin(angle_rad), left, delta=0.15)

    def test_sticks_move_all_four_wheels(self):
        speed = swerve_config.MAX_DRIVE_SPEED_MPS
        diagonal = speed / math.sqrt(2)
        x = driver.MAX_ROTATION_RAD_PER_S * swerve_config.TEST_WHEELBASE_M / 2
        y = driver.MAX_ROTATION_RAD_PER_S * swerve_config.TEST_TRACK_WIDTH_M / 2
        cases = (
            ("forward", {"left_y": -1.0}, ((speed, 0.0),) * 4),
            ("left", {"left_x": -1.0}, ((0.0, speed),) * 4),
            ("diagonal", {"left_y": -1.0, "left_x": -1.0}, ((diagonal, diagonal),) * 4),
            # Stick right turns clockwise, so the left wheels drive forward.
            ("turn right", {"right_x": 1.0}, ((y, -x), (-y, -x), (y, x), (-y, x))),
            ("centered", {}, ((0.0, 0.0),) * 4),
        )
        for name, sticks, expected in cases:
            with self.subTest(motion=name):
                self.set_sticks(**sticks)
                self.tick(50)
                self.assert_wheel_motion(expected)

    def test_manual_mode_moves_only_front_left(self):
        self.set_sticks(left_y=-1.0)
        self.tick(40)
        self.set_sticks(left_y=-0.5, a_button=True)
        self.tick(50)
        self.assert_wheel_motion(((2.0, 0.0), (0.0, 0.0), (0.0, 0.0), (0.0, 0.0)))
        # Releasing A returns to four-wheel driving, so a centered stick stops the robot.
        self.set_sticks()
        self.tick(50)
        self.assert_wheel_motion(((0.0, 0.0),) * 4)

    def test_lost_controller_stops_every_wheel(self):
        self.set_sticks(left_y=-1.0)
        self.tick(40)
        self.assert_wheel_motion(((swerve_config.MAX_DRIVE_SPEED_MPS, 0.0),) * 4)
        disconnected = MagicMock()
        disconnected.is_connected.return_value = False
        with patch.object(self.robot, "controller", disconnected):
            self.tick(50)
        self.assert_wheel_motion(((0.0, 0.0),) * 4)

    def test_manual_mode_stops_without_an_encoder_reading_and_recovers(self):
        front_left = self.modules[0]
        self.set_sticks(left_y=-0.5, a_button=True)
        self.tick(40)
        self.assert_wheel_motion(((2.0, 0.0), (0.0, 0.0), (0.0, 0.0), (0.0, 0.0)))
        with patch.object(front_left, "get_steer_angle_turns", return_value=None):
            self.tick(50)
            self.assertAlmostEqual(front_left.get_drive_velocity_mps(), 0.0, delta=0.1)
            self.assertIsNone(self.robot.steer_target_turns)
        # Once the reading returns, manual mode holds the measured angle and drives again.
        self.tick(40)
        self.assertAlmostEqual(
            self.robot.steer_target_turns, front_left.get_steer_angle_turns(), delta=0.01
        )
        self.assertAlmostEqual(front_left.get_drive_velocity_mps(), 2.0, delta=0.1)


if __name__ == "__main__":
    unittest.main()
