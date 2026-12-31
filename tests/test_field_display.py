"""Verify that telemetry sends the robot position to the field display."""

import unittest
from unittest.mock import patch

from wpimath import Pose2d, Rotation2d

from subsystems.swerve.drivetrain import Drivetrain
from subsystems.swerve.telemetry import SwerveTelemetry


class FieldDisplayTests(unittest.TestCase):
    def test_field_shows_the_given_position(self):
        drivetrain = Drivetrain()
        self.addCleanup(drivetrain.gyro.close)
        for module in drivetrain.modules:
            self.addCleanup(module.drive_motor.close)
            self.addCleanup(module.steer_motor.close)
            self.addCleanup(module.encoder.close)
        telemetry = SwerveTelemetry(drivetrain)

        for expected in (
            Pose2d(1.0, 2.0, Rotation2d.from_degrees(90.0)),
            Pose2d(-3.0, 0.5, Rotation2d.from_degrees(-45.0)),
        ):
            with self.subTest(pose=expected), patch("telemetry.log") as log:
                telemetry.update_field(expected)
                self.assertEqual(telemetry.field.get_robot_pose(), expected)
                # Setting the pose alone does not send it to the display.
                log.assert_called_once_with("Field", telemetry.field)


if __name__ == "__main__":
    unittest.main()
