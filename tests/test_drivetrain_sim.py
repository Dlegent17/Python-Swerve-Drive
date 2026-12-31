"""Verify that all four simulated modules respond to commands."""

import time
import unittest

from wpilib.simulation import DriverStationSim

from config import timing
from simulation.drivetrain_sim import DrivetrainSim
from subsystems.swerve.drivetrain import Drivetrain


class DrivetrainSimTests(unittest.TestCase):
    def setUp(self):
        """Build a new drivetrain and enable the simulated robot before each test."""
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

        self.addCleanup(self.disable_robot)
        DriverStationSim.set_ds_attached(True)
        DriverStationSim.set_enabled(True)

    def disable_robot(self):
        DriverStationSim.set_enabled(False)
        DriverStationSim.notify_new_data()
        DriverStationSim.reset_data()

    def run_cycles(self, count):
        """Run the simulation for this many 20 ms robot cycles."""
        for _ in range(count):
            DriverStationSim.notify_new_data()
            self.sim.update(timing.LOOP_PERIOD_S)
            time.sleep(timing.LOOP_PERIOD_S)

    def test_all_four_modules_drive_and_steer(self):
        for module in self.modules:
            module.set_drive_output(0.2)
            module.set_steer_angle_turns(0.25)
        self.run_cycles(40)
        for module in self.modules:
            self.assertGreater(module.get_drive_velocity_mps(), 0.2)
            self.assertAlmostEqual(module.get_steer_angle_turns(), 0.25, delta=0.01)

