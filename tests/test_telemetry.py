"""Verify that telemetry publishes each module's measured speed and angle."""

import math
import time
import unittest
from unittest.mock import patch

import ntcore
from wpilib.simulation import DriverStationSim

from config import timing
from simulation.drivetrain_sim import DrivetrainSim
from subsystems.swerve.drivetrain import Drivetrain
from subsystems.swerve.telemetry import SwerveTelemetry
from wpimath import Rotation2d, SwerveModuleVelocity

NAMES = ("Front Left", "Front Right", "Back Left", "Back Right")


class SwerveTelemetryTests(unittest.TestCase):
    def setUp(self):
        self.drivetrain = Drivetrain()
        self.addCleanup(self.drivetrain.gyro.close)
        self.modules = [
            self.drivetrain.front_left,
            self.drivetrain.front_right,
            self.drivetrain.back_left,
            self.drivetrain.back_right,
        ]
        for module in self.modules:
            self.addCleanup(module.drive_motor.close)
            self.addCleanup(module.steer_motor.close)
            self.addCleanup(module.encoder.close)
        self.sim = DrivetrainSim(self.drivetrain)
        self.telemetry = SwerveTelemetry(self.drivetrain)
        self.table = ntcore.NetworkTableInstance.get_default().get_table("Swerve")

        self.addCleanup(self.disable_robot)
        DriverStationSim.set_ds_attached(True)
        DriverStationSim.set_enabled(True)

    def disable_robot(self):
        DriverStationSim.set_enabled(False)
        DriverStationSim.notify_new_data()
        DriverStationSim.reset_data()

    def published(self, topic):
        # -999 means nothing was ever sent to this topic.
        return self.table.get_entry(topic).get_double(-999.0)

    def test_each_module_publishes_its_own_speed_and_angle(self):
        # Every corner gets a different command so swapped values are caught.
        commands = ((0.1, 0.05), (0.2, 0.10), (-0.1, -0.05), (-0.2, -0.10))
        for module, (output, turns) in zip(self.modules, commands):
            module.set_drive_output(output)
            module.set_steer_angle_turns(turns)
        for _ in range(40):
            DriverStationSim.notify_new_data()
            self.sim.update(timing.LOOP_PERIOD_S)
            time.sleep(timing.LOOP_PERIOD_S)
        self.telemetry.update()

        for name, (output, turns) in zip(NAMES, commands):
            with self.subTest(module=name):
                speed = self.published(f"{name} Speed (m/s)")
                self.assertAlmostEqual(speed, output * 4.84, delta=0.1)
                angle = self.published(f"{name} Angle (deg)")
                self.assertAlmostEqual(angle, turns * 360, delta=4.0)

    def test_missing_readings_publish_nan(self):
        module = self.drivetrain.front_left
        with (
            patch.object(module, "get_drive_velocity_mps", return_value=None),
            patch.object(module, "get_steer_angle_turns", return_value=None),
        ):
            self.telemetry.update()
        self.assertTrue(math.isnan(self.published("Front Left Speed (m/s)")))
        self.assertTrue(math.isnan(self.published("Front Left Angle (deg)")))

    def test_each_module_publishes_its_own_target(self):
        targets = ((0.5, 10.0), (1.0, 20.0), (-0.5, -10.0), (-1.0, -20.0))
        for module, (speed, angle_deg) in zip(self.modules, targets):
            module.last_target = SwerveModuleVelocity(speed, Rotation2d.from_degrees(angle_deg))
        self.telemetry.update()

        for name, (speed, angle_deg) in zip(NAMES, targets):
            with self.subTest(module=name):
                self.assertAlmostEqual(self.published(f"{name} Target Speed (m/s)"), speed)
                self.assertAlmostEqual(self.published(f"{name} Target Angle (deg)"), angle_deg)

        # Stopping clears the target, so the old one must not stay on the display.
        self.drivetrain.stop()
        self.telemetry.update()
        for name in NAMES:
            with self.subTest(stopped_module=name):
                self.assertTrue(math.isnan(self.published(f"{name} Target Speed (m/s)")))
                self.assertTrue(math.isnan(self.published(f"{name} Target Angle (deg)")))


if __name__ == "__main__":
    unittest.main()
