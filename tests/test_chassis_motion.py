"""Verify the robot motion calculated from the measured wheels."""

import time
import unittest
from unittest.mock import patch

from wpilib.simulation import DriverStationSim
from wpimath import Pose2d, Rotation2d

from config import timing
from simulation.drivetrain_sim import DrivetrainSim
from subsystems.swerve.drivetrain import Drivetrain


class ChassisMotionSetup(unittest.TestCase):
    """Build an enabled, simulated drivetrain before each test."""

    def setUp(self):
        self.drivetrain = Drivetrain()
        self.addCleanup(self.drivetrain.gyro.close)
        for module in self.drivetrain.modules:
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

    def drive_for(self, cycles, vx_mps, vy_mps, omega_rad_per_s):
        for _ in range(cycles):
            DriverStationSim.notify_new_data()
            self.drivetrain.drive(vx_mps, vy_mps, omega_rad_per_s)
            self.sim.update(timing.LOOP_PERIOD_S)
            time.sleep(timing.LOOP_PERIOD_S)


class ChassisMotionTests(ChassisMotionSetup):
    def test_measured_wheels_give_the_requested_robot_motion(self):
        for label, request in (
            ("forward", (1.0, 0.0, 0.0)),
            ("strafe left", (0.0, 1.0, 0.0)),
            ("counterclockwise spin", (0.0, 0.0, 2.0)),
        ):
            with self.subTest(motion=label):
                self.drive_for(60, *request)
                motion = self.sim.get_chassis_velocity()
                self.assertIsNotNone(motion)
                self.assertAlmostEqual(motion.vx, request[0], delta=0.05)
                self.assertAlmostEqual(motion.vy, request[1], delta=0.05)
                self.assertAlmostEqual(motion.omega, request[2], delta=0.1)

    def test_a_missing_reading_gives_no_motion(self):
        module = self.drivetrain.back_right
        for method in ("get_drive_velocity_mps", "get_steer_angle_turns"):
            with self.subTest(missing=method), patch.object(module, method, return_value=None):
                self.assertIsNone(self.sim.get_chassis_velocity())


class SimulatedPositionTests(ChassisMotionSetup):
    def test_driving_forward_moves_along_x(self):
        self.drive_for(60, 1.0, 0.0, 0.0)
        # 60 cycles last 1.2 s. Speeding up costs a little of the 1.2 m.
        self.assertAlmostEqual(self.sim.pose.x, 1.1, delta=0.15)
        self.assertAlmostEqual(self.sim.pose.y, 0.0, delta=0.05)

    def test_forward_follows_the_robot_heading(self):
        # Facing left on the field, driving forward should increase Y.
        self.sim.pose = Pose2d(0.0, 0.0, Rotation2d.from_degrees(90.0))
        self.drive_for(60, 1.0, 0.0, 0.0)
        self.assertAlmostEqual(self.sim.pose.x, 0.0, delta=0.05)
        self.assertAlmostEqual(self.sim.pose.y, 1.1, delta=0.15)

    def test_spinning_turns_without_travelling_far(self):
        self.drive_for(50, 0.0, 0.0, 1.5)
        self.assertGreater(self.sim.pose.rotation().degrees(), 45.0)
        self.assertLess(self.sim.pose.translation().norm(), 0.1)

    def test_a_missing_reading_keeps_the_last_position(self):
        self.drive_for(30, 1.0, 0.0, 0.0)
        before = self.sim.pose
        with patch.object(self.drivetrain.back_right, "get_steer_angle_turns", return_value=None):
            self.sim.update(timing.LOOP_PERIOD_S)
        self.assertEqual(self.sim.pose, before)


class SimulatedGyroTests(ChassisMotionSetup):
    def heading_error_deg(self):
        """Compare the gyro heading with the simulated robot, allowing for wrap at 180."""
        return (self.drivetrain.get_heading() - self.sim.pose.rotation()).degrees()

    def test_heading_follows_a_counterclockwise_spin(self):
        self.drive_for(50, 0.0, 0.0, 1.5)
        self.assertGreater(self.drivetrain.get_heading().degrees(), 45.0)
        self.assertAlmostEqual(self.heading_error_deg(), 0.0, delta=3.0)

    def test_heading_is_negative_after_a_clockwise_spin(self):
        self.drive_for(50, 0.0, 0.0, -1.5)
        self.assertLess(self.drivetrain.get_heading().degrees(), -45.0)
        self.assertAlmostEqual(self.heading_error_deg(), 0.0, delta=3.0)

    def test_heading_stays_at_zero_when_driving_straight(self):
        self.drive_for(40, 1.0, 0.0, 0.0)
        self.assertAlmostEqual(self.drivetrain.get_heading().degrees(), 0.0, delta=1.0)


if __name__ == "__main__":
    unittest.main()
