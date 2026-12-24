import math
import unittest

from wpimath import ChassisVelocities

from config import swerve as swerve_config
from subsystems.swerve.swerve_kinematics import build_kinematics, calculate_module_velocities


class SwerveKinematicsTests(unittest.TestCase):
    def test_forward_points_all_wheels_forward(self):
        modules = calculate_module_velocities(1.0, 0.0, 0.0)
        for module in modules:
            self.assertAlmostEqual(module.velocity, 1.0, places=5)
            self.assertAlmostEqual(module.angle.degrees(), 0.0, places=5)

    def test_strafe_left_points_all_wheels_left(self):
        modules = calculate_module_velocities(0.0, 1.0, 0.0)
        for module in modules:
            self.assertAlmostEqual(module.velocity, 1.0, places=5)
            self.assertAlmostEqual(module.angle.degrees(), 90.0, places=5)

    def test_counterclockwise_spin_points_corners_tangent(self):
        modules = calculate_module_velocities(0.0, 0.0, 1.0)
        x = swerve_config.TEST_WHEELBASE_M / 2
        y = swerve_config.TEST_TRACK_WIDTH_M / 2
        angle = math.degrees(math.atan2(x, y))
        expected_angles = (180 - angle, angle, angle - 180, -angle)
        for module, expected in zip(modules, expected_angles, strict=True):
            self.assertAlmostEqual(module.angle.degrees(), expected, places=5)
            self.assertAlmostEqual(module.velocity, math.hypot(x, y), places=5)

    def test_rectangular_robot_driving_and_turning(self):
        # A square cannot reveal a swapped wheelbase and track width.
        kinematics = build_kinematics(0.6, 0.4)
        modules = kinematics.to_swerve_module_velocities(ChassisVelocities(1.0, 0.5, 1.0))
        # Rotation adds +/-0.2 m/s forward and +/-0.3 m/s left.
        expected_vectors = ((0.8, 0.8), (1.2, 0.8), (0.8, 0.2), (1.2, 0.2))
        for module, (vx, vy) in zip(modules, expected_vectors, strict=True):
            self.assertAlmostEqual(module.velocity * module.angle.cos(), vx, places=5)
            self.assertAlmostEqual(module.velocity * module.angle.sin(), vy, places=5)

    def test_stopping_keeps_the_last_headings(self):
        moving = calculate_module_velocities(1.0, 0.5, -1.0)
        stopped = calculate_module_velocities(0.0, 0.0, 0.0)
        for before, after in zip(moving, stopped, strict=True):
            self.assertAlmostEqual(after.velocity, 0.0)
            self.assertAlmostEqual(after.angle.degrees(), before.angle.degrees())
