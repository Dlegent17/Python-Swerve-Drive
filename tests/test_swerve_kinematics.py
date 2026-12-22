import math
import unittest

import constants
from swerve_kinematics import calculate_module_velocities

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
        fl, fr, bl, br = calculate_module_velocities(0.0, 0.0, 1.0)
        self.assertAlmostEqual(fl.angle.degrees(), 135.0, places=5)
        self.assertAlmostEqual(fr.angle.degrees(), 45.0, places=5)
        self.assertAlmostEqual(bl.angle.degrees(), -135.0, places=5)
        self.assertAlmostEqual(br.angle.degrees(), -45.0, places=5)

        expected_speed = math.hypot(
            constants.TEST_MODULE_OFFSET_M, constants.TEST_MODULE_OFFSET_M
        )
        for module in (fl, fr, bl, br):
            self.assertAlmostEqual(module.velocity, expected_speed, places=5)