"""Compare odometry with the simulated robot position."""

import time
import unittest
from unittest.mock import patch

from wpilib.simulation import DriverStationSim
from wpimath import Pose2d, Rotation2d

from config import timing
from simulation.drivetrain_sim import DrivetrainSim
from subsystems.swerve.drivetrain import Drivetrain
from subsystems.swerve.odometry import SwerveOdometry

POSITION_TOLERANCE_M = 0.05
HEADING_TOLERANCE_DEG = 2.0


class SwerveOdometryTests(unittest.TestCase):
    def setUp(self):
        self.drivetrain = Drivetrain()
        self.addCleanup(self.drivetrain.gyro.close)
        for module in self.drivetrain.modules:
            self.addCleanup(module.drive_motor.close)
            self.addCleanup(module.steer_motor.close)
            self.addCleanup(module.encoder.close)
        self.sim = DrivetrainSim(self.drivetrain)
        self.odometry = SwerveOdometry(self.drivetrain)

        self.addCleanup(self.disable_robot)
        DriverStationSim.set_ds_attached(True)
        DriverStationSim.set_enabled(True)
        self.drive_for(5, 0.0, 0.0, 0.0)

    def disable_robot(self):
        DriverStationSim.set_enabled(False)
        DriverStationSim.notify_new_data()
        DriverStationSim.reset_data()

    def drive_for(self, cycles, vx_mps, vy_mps, omega_rad_per_s):
        for _ in range(cycles):
            DriverStationSim.notify_new_data()
            self.drivetrain.drive(vx_mps, vy_mps, omega_rad_per_s)
            self.sim.update(timing.LOOP_PERIOD_S)
            self.odometry.update()
            time.sleep(timing.LOOP_PERIOD_S)

    def assert_pose_close(self, actual, expected):
        distance_m = (actual.translation() - expected.translation()).norm()
        self.assertLess(distance_m, POSITION_TOLERANCE_M, f"{actual} is far from {expected}")
        heading_error = (actual.rotation() - expected.rotation()).degrees()
        self.assertAlmostEqual(heading_error, 0.0, delta=HEADING_TOLERANCE_DEG)

    def test_odometry_matches_the_simulated_position(self):
        # Stop before each comparison. While turning, the gyro reading is one cycle old.
        for label, motion in (
            ("forward", (1.5, 0.0, 0.0)),
            ("spin", (0.0, 0.0, 2.0)),
            ("diagonal while turning", (1.0, 0.5, 1.0)),
        ):
            with self.subTest(motion=label):
                before = self.sim.pose
                self.drive_for(40, *motion)
                self.drive_for(25, 0.0, 0.0, 0.0)
                self.assertNotEqual(self.sim.pose, before)
                self.assert_pose_close(self.odometry.pose, self.sim.pose)
        self.assertGreater(self.odometry.pose.rotation().degrees(), 90.0)
        self.assertGreater(self.odometry.pose.translation().norm(), 0.8)

    def test_missing_readings_keep_the_last_position(self):
        self.drive_for(20, 1.0, 0.0, 0.0)
        before = self.odometry.pose
        for target, method in (
            (self.drivetrain, "get_heading"),
            (self.drivetrain.back_right, "get_position"),
        ):
            with self.subTest(missing=method), patch.object(target, method, return_value=None):
                self.assertEqual(self.odometry.update(), before)

        # The wheels kept count while the reading was missing, so nothing is lost.
        self.drive_for(20, 1.0, 0.0, 0.0)
        self.assert_pose_close(self.odometry.pose, self.sim.pose)

    def test_reset_starts_from_the_given_position(self):
        self.drive_for(20, 1.0, 0.0, 0.0)
        self.drive_for(30, 0.0, 0.0, 0.0)
        start = Pose2d(2.0, 3.0, Rotation2d.from_degrees(90.0))
        self.drivetrain.zero_heading()
        self.odometry.reset(start)
        self.assertEqual(self.odometry.pose, start)

        # Facing left on the field, driving forward should increase Y only.
        self.drive_for(30, 1.0, 0.0, 0.0)
        self.assertAlmostEqual(self.odometry.pose.x, 2.0, delta=POSITION_TOLERANCE_M)
        self.assertGreater(self.odometry.pose.y, 3.3)


if __name__ == "__main__":
    unittest.main()
