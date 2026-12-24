"""Check shortest-path steering through the CANcoder's +/-180 degree boundary."""

import time
import unittest

from phoenix6 import CANBus
from wpilib.simulation import DriverStationSim

from config import can_ids, timing
from config import swerve as swerve_config
from simulation.module_sim import ModuleSim
from subsystems.swerve.swerve_module import SwerveModule


class SteeringWrapTests(unittest.TestCase):
    def test_short_path_in_both_directions(self):
        bus = CANBus(can_ids.SIM_CAN_BUS_NAME)
        module = SwerveModule(swerve_config.FRONT_LEFT, bus)
        for device in (module.drive_motor, module.steer_motor, module.encoder):
            self.addCleanup(device.close)
        sim = ModuleSim(module)

        def disable():
            DriverStationSim.set_enabled(False)
            DriverStationSim.notify_new_data()
            DriverStationSim.reset_data()

        self.addCleanup(disable)
        DriverStationSim.set_ds_attached(True)
        DriverStationSim.set_enabled(True)

        def tick():
            DriverStationSim.notify_new_data()
            sim.update(timing.LOOP_PERIOD_S)
            time.sleep(timing.LOOP_PERIOD_S)

        def rotor_turns():
            signal = module.steer_motor.get_rotor_position()
            self.assertTrue(signal.status.is_ok(), str(signal.status))
            return signal.value

        def check_angle(expected_deg):
            turns = module.get_steer_angle_turns()
            self.assertIsNotNone(turns)
            self.assertAlmostEqual(turns * 360, expected_deg, delta=0.4)

        # Let Phoenix enable, then reach the starting angle under closed-loop control.
        for _ in range(8):
            tick()
        module.set_steer_angle_turns(179 / 360)
        for _ in range(50):
            tick()
        check_angle(179)

        for target_deg, expected_move_deg in ((-179, 2), (179, -2)):
            with self.subTest(target_deg=target_deg):
                # The raw rotor keeps counting when the absolute encoder changes sign.
                positions = [rotor_turns()]
                module.set_steer_angle_turns(target_deg / 360)
                for _ in range(30):
                    tick()
                    positions.append(rotor_turns())

                check_angle(target_deg)
                degrees_per_rotor_turn = 360 / swerve_config.STEER_GEAR_RATIO
                move_deg = (positions[-1] - positions[0]) * degrees_per_rotor_turn
                span_deg = (max(positions) - min(positions)) * degrees_per_rotor_turn
                self.assertAlmostEqual(move_deg, expected_move_deg, delta=0.6)
                self.assertLess(span_deg, 5.0)
