"""Exercise the front-left module using the 2027 simulated Driver Station."""

import time
import unittest

from hal import RobotMode
from wpilib.simulation import DriverStationSim, XboxControllerSim

import constants
from robot import MyRobot


class FrontLeftSimulationTests(unittest.TestCase):
    def test_drive_and_steering_follow_the_controller(self):
        robot = MyRobot()
        module = robot.drivetrain.front_left
        stick = XboxControllerSim(robot.controller)
        station = DriverStationSim
        station.set_ds_attached(True)
        station.set_robot_mode(RobotMode.TELEOPERATED)

        def tick(count):
            for _ in range(count):
                station.notify_new_data()
                robot._loop_func()  # Dispatch mode transitions and all periodic callbacks.
                time.sleep(constants.LOOP_PERIOD_S)  # Phoenix publishes signals asynchronously.

        def disable():
            station.set_enabled(False)
            tick(10)

        self.addCleanup(station.reset_data)
        self.addCleanup(disable)
        disable()
        station.set_enabled(True)
        stick.set_left_y(-0.5)
        stick.set_left_x(-1.0)
        tick(50)
        self.assertGreater(module.get_drive_velocity_mps(), 0.2)
        target = robot.steer_target_turns
        self.assertIsNotNone(target)
        self.assertGreater(target, 0.15)
        self.assertLess(target, 0.28)

        stick.set_left_y(0.5)
        stick.set_left_x(0.0)
        tick(35)
        self.assertAlmostEqual(robot.steer_target_turns, target)
        self.assertAlmostEqual(module.get_steer_angle_turns(), target, delta=0.02)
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
