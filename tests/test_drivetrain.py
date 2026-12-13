import math
import unittest
from unittest.mock import MagicMock, patch

from phoenix6 import StatusCode, signals

import constants
from robot import MyRobot
from swerve_module import Drivetrain, SwerveModule


def simulated_device():
    device = MagicMock()
    device.configurator.apply.return_value = StatusCode.OK
    device.set_yaw.return_value = StatusCode.OK
    return device


class DrivetrainTests(unittest.TestCase):
    @patch("swerve_module.hardware.Pigeon2", side_effect=lambda *args: simulated_device())
    @patch("swerve_module.hardware.CANcoder", side_effect=lambda *args: simulated_device())
    @patch("swerve_module.hardware.TalonFX", side_effect=lambda *args: simulated_device())
    @patch("swerve_module.CANBus", return_value="simulated bus")
    def test_modules_have_independent_devices_and_matching_configs(self, bus, motor, encoder, gyro):
        drivetrain = Drivetrain()
        modules = [drivetrain.front_left, drivetrain.front_right, drivetrain.back_left, drivetrain.back_right]
        self.assertEqual(len({id(module.drive_motor) for module in modules}), 4)
        self.assertEqual(len({id(module.steer_motor) for module in modules}), 4)
        self.assertEqual(len({id(module.encoder) for module in modules}), 4)
        for module in modules:
            drive_config = module.drive_motor.configurator.apply.call_args.args[0]
            steer_config = module.steer_motor.configurator.apply.call_args.args[0]
            encoder_config = module.encoder.configurator.apply.call_args.args[0]
            self.assertEqual(drive_config.feedback.sensor_to_mechanism_ratio, constants.DRIVE_GEAR_RATIO)
            self.assertEqual(steer_config.feedback.feedback_remote_sensor_id, module.constants.encoder_can_id)
            self.assertEqual(steer_config.feedback.feedback_sensor_source, signals.FeedbackSensorSourceValue.REMOTE_CANCODER)
            self.assertEqual(encoder_config.magnet_sensor.magnet_offset, module.constants.encoder_offset_rotations)
        self.assertEqual([call.args[0] for call in motor.call_args_list], [11, 12, 21, 22, 31, 32, 41, 42])
        self.assertEqual([call.args[0] for call in encoder.call_args_list], [13, 23, 33, 43])
        self.assertTrue(all(call.args[1] == "simulated bus" for call in motor.call_args_list + encoder.call_args_list))
        drivetrain.gyro.set_yaw.assert_called_once_with(0.0)
        self.assertEqual(motor.call_count, 8)
        self.assertEqual(encoder.call_count, 4)

    @patch("swerve_module.hardware.CANcoder")
    @patch("swerve_module.hardware.TalonFX", side_effect=lambda *args: simulated_device())
    def test_failed_configuration_is_reported(self, motor, encoder):
        encoder.return_value = simulated_device()
        encoder.return_value.configurator.apply.return_value = StatusCode.ECU_IS_NOT_PRESENT
        with self.assertRaisesRegex(RuntimeError, "Configure CANcoder failed"):
            SwerveModule(constants.FRONT_LEFT, "simulated bus")

    def test_rotor_velocity_converts_to_meters_per_second(self):
        speed_mps = MyRobot.calculate_wheel_velocity(None, 65.12, 8.14, 0.1016)
        self.assertAlmostEqual(speed_mps, 8 * math.pi * 0.1016)


if __name__ == "__main__":
    unittest.main()
