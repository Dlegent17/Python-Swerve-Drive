"""Exercise the front-left module using the 2027 simulated Driver Station."""

import math
import time
import unittest

import ntcore
from hal import RobotMode
from wpilib.simulation import DriverStationSim, XboxControllerSim

from config import timing
from robot import MyRobot


class FrontLeftSimulationTests(unittest.TestCase):
    def test_drive_and_steering_follow_the_controller(self):
        robot = MyRobot()
        # Teleop now drives four wheels unless A is held. Keep checking the single-module
        # direction control here by using it in place of four-wheel driving.
        robot._drive_four_wheels = lambda forward, left, turn: robot._drive_in_direction(forward, left)
        module = robot.drivetrain.front_left
        stick = XboxControllerSim(robot.controller)
        station = DriverStationSim
        station.set_ds_attached(True)
        station.set_robot_mode(RobotMode.TELEOPERATED)

        def tick(count):
            for _ in range(count):
                station.notify_new_data()
                robot._loop_func()  # Dispatch mode transitions and all periodic callbacks.
                time.sleep(timing.LOOP_PERIOD_S)  # Phoenix publishes signals asynchronously.

        def disable():
            station.set_enabled(False)
            tick(10)

        self.addCleanup(station.reset_data)
        self.addCleanup(disable)
        disable()
        station.set_enabled(True)
        # From straight ahead, request travel 120 degrees left at half speed.
        # The module should steer -60 degrees and drive in reverse.
        drive = ntcore.NetworkTableInstance.get_default().get_table("Drive")
        steer = ntcore.NetworkTableInstance.get_default().get_table("Steer")
        requested = steer.get_double_topic("Requested Angle (deg)").subscribe(math.nan)
        compensated = drive.get_double_topic("Compensated Velocity (m/s)").subscribe(math.nan)
        stick.set_a_button(False)
        stick.set_left_y(0.25)
        stick.set_left_x(-math.sqrt(3) / 4)
        tick(1)
        self.assertAlmostEqual(requested.get(), 120, delta=2)
        self.assertAlmostEqual(robot.steer_target_turns * 360, -60, delta=2)
        self.assertAlmostEqual(compensated.get(), -1.0, delta=0.1)
        tick(40)
        self.assertAlmostEqual(module.get_steer_angle_turns() * 360, -60, delta=2)
        self.assertAlmostEqual(compensated.get(), -2.0, delta=0.1)
        self.assertLess(module.get_drive_velocity_mps(), -0.2)

        # Push full left, then full right. From -60 degrees the nearest sideways angle is -90,
        # so left drives in reverse. Right keeps the same angle and drives forward.
        desired = drive.get_double_topic("Desired Velocity (m/s)").subscribe(math.nan)
        stick.set_left_y(0.0)
        for x, speed in ((-1.0, -4.0), (1.0, 4.0)):
            stick.set_left_x(x)
            tick(60)
            self.assertAlmostEqual(desired.get(), speed)
            self.assertAlmostEqual(compensated.get(), speed, delta=0.05)
            self.assertAlmostEqual(module.get_drive_velocity_mps(), speed, delta=0.1)
            self.assertAlmostEqual(module.get_steer_angle_turns(), -0.25, delta=0.01)
        # Return to the original heading for the drift check.
        stick.set_left_y(0.25)
        stick.set_left_x(-math.sqrt(3) / 4)
        tick(40)

        stick.set_left_y(0.0)
        raw_x = steer.get_double_topic("Raw Stick X").subscribe(math.nan)
        steering_input = steer.get_double_topic("Steering Input").subscribe(math.nan)
        stick.set_left_x(0.1141)  # Resting stick drift must not select a new direction.
        tick(20)
        self.assertAlmostEqual(raw_x.get(), 0.1141, delta=0.01)
        self.assertEqual(steering_input.get(), 0.0)
        self.assertEqual(compensated.get(), 0.0)
        self.assertAlmostEqual(module.get_drive_velocity_mps(), 0.0, delta=0.1)
        self.assertAlmostEqual(module.get_steer_angle_turns() * 360, -60, delta=2)

        # Point forward again before resuming the original manual steering test.
        stick.set_left_x(-0.17)  # About 11 degrees away from forward.
        stick.set_left_y(-0.9)
        tick(40)
        self.assertAlmostEqual(requested.get(), 0.0)
        self.assertAlmostEqual(module.get_steer_angle_turns(), 0.0, delta=0.01)
        stick.set_a_button(True)  # Manual front-left mode
        stick.set_left_y(-0.5)
        stick.set_left_x(-1.0)
        tick(46)  # Release around 83 degrees and settle at 90.
        self.assertGreater(module.get_drive_velocity_mps(), 0.2)
        target = robot.steer_target_turns
        self.assertIsNotNone(target)
        self.assertGreater(target, 0.15)
        self.assertLess(target, 0.28)

        stick.set_left_y(0.5)
        stick.set_left_x(0.0)
        tick(35)
        self.assertAlmostEqual(robot.steer_target_turns, 0.25)
        self.assertAlmostEqual(module.get_steer_angle_turns(), 0.25, delta=0.02)
        self.assertLess(module.get_drive_velocity_mps(), -0.2)

        stick.set_left_y(0.0)
        stick.set_left_x(1.0)
        tick(20)
        self.assertLess(robot.steer_target_turns, target - 0.05)
        self.assertAlmostEqual(module.get_drive_velocity_mps(), 0.0, delta=0.1)

        disable()
        self.assertIsNone(robot.steer_target_turns)
        self.assertAlmostEqual(module.drive_motor.sim_state.motor_voltage, 0.0, delta=0.1)
        self.assertAlmostEqual(module.steer_motor.sim_state.motor_voltage, 0.0, delta=0.1)
