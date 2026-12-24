"""Verify independent drive and steering feedback on the two front corners."""

import time
import unittest

from phoenix6 import CANBus
from wpilib.simulation import DriverStationSim

from config import can_ids, timing
from config import swerve as swerve_config
from simulation.module_sim import ModuleSim
from subsystems.swerve.swerve_module import SwerveModule


class ModuleIndependenceTests(unittest.TestCase):
    def test_commanding_one_front_module_leaves_the_other_still(self):
        bus = CANBus(can_ids.SIM_CAN_BUS_NAME)
        left = SwerveModule(swerve_config.FRONT_LEFT, bus)
        right = SwerveModule(swerve_config.FRONT_RIGHT, bus)
        for module in (left, right):
            self.addCleanup(module.drive_motor.close)
            self.addCleanup(module.steer_motor.close)
            self.addCleanup(module.encoder.close)
        sims = (ModuleSim(left), ModuleSim(right))

        def tick():
            DriverStationSim.notify_new_data()
            for sim in sims:
                sim.update(timing.LOOP_PERIOD_S)
            time.sleep(timing.LOOP_PERIOD_S)

        def disable():
            DriverStationSim.set_enabled(False)
            DriverStationSim.notify_new_data()
            DriverStationSim.reset_data()

        self.addCleanup(disable)
        DriverStationSim.set_ds_attached(True)
        DriverStationSim.set_enabled(True)

        for corner, active, idle, duty, angle in (
            ("front left", left, right, 0.2, 0.25),
            ("front right", right, left, -0.2, -0.25),
        ):
            with self.subTest(active_corner=corner):
                # Establish a common starting point before switching the active corner.
                for module in (left, right):
                    module.set_drive_output(0.0)
                    module.set_steer_angle_turns(0.0)
                for _ in range(40):
                    tick()

                idle.stop()
                active.set_drive_output(duty)
                active.set_steer_angle_turns(angle)
                for _ in range(40):
                    tick()
                    self.assertAlmostEqual(idle.get_drive_velocity_mps(), 0.0, delta=0.05)
                    self.assertAlmostEqual(idle.get_steer_angle_turns(), 0.0, delta=0.01)

                speed = active.get_drive_velocity_mps()
                self.assertIsNotNone(speed)
                if duty > 0:
                    self.assertGreater(speed, 0.2)
                else:
                    self.assertLess(speed, -0.2)
                self.assertAlmostEqual(active.get_steer_angle_turns(), angle, delta=0.01)
