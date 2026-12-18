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
    device.set_control.return_value = StatusCode.OK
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


class DriveControlTests(unittest.TestCase):
    def setUp(self):
        with (
            patch("swerve_module.hardware.TalonFX", side_effect=lambda *args: simulated_device()),
            patch("swerve_module.hardware.CANcoder", side_effect=lambda *args: simulated_device()),
        ):
            self.module = SwerveModule(constants.FRONT_LEFT, "simulated bus")
        self.motor = self.module.drive_motor

    def test_wheel_feedback_is_already_geared(self):
        signal = self.motor.get_velocity.return_value
        signal.status = StatusCode.OK
        signal.value = -8.0
        self.assertAlmostEqual(
            self.module.get_drive_velocity_mps(), -8.0 * math.pi * constants.WHEEL_DIAMETER_M
        )
        signal.status = StatusCode.ECU_IS_NOT_PRESENT
        self.assertIsNone(self.module.get_drive_velocity_mps())

    def test_duty_cycle_limits_and_failed_stop(self):
        for requested, expected in [(2.0, 1.0), (-2.0, -1.0), (float("nan"), 0.0)]:
            with self.subTest(requested=requested):
                self.module.set_drive_output(requested)
                self.assertEqual(self.motor.set_control.call_args.args[0].output, expected)

        self.motor.set_control.return_value = StatusCode.ECU_IS_NOT_PRESENT
        with self.assertRaisesRegex(RuntimeError, "Set drive output .*CAN 11.*failed"):
            self.module.stop()

    @patch("robot.Drivetrain")
    @patch("robot.wpilib.XboxController")
    def test_front_left_tracks_live_input_and_stops(self, controller, drivetrain):
        drivetrain.return_value.front_left = self.module
        stick = controller.return_value
        stick.is_connected.return_value = True
        self.motor.get_velocity.return_value.status = StatusCode.OK
        self.motor.get_velocity.return_value.value = 0.0
        robot = MyRobot()
        robot.teleop_init()

        # Phoenix reuses a mutable request. Record each value when the motor receives it.
        outputs = []

        def record(request):
            outputs.append(request.output)
            return StatusCode.OK

        self.motor.set_control.side_effect = record
        for y in (-0.6, -0.05, 0.05, 0.06, 0.7):
            stick.get_left_y.return_value = y
            robot.teleop_periodic()
        self.assertEqual(outputs, [0.6, 0.0, 0.0, -0.06, -0.7])

        stick.is_connected.return_value = False
        robot.teleop_periodic()
        self.assertEqual(outputs[-1], 0.0)
        stick.is_connected.return_value = True
        robot.teleop_periodic()
        robot.teleop_exit()
        self.assertEqual(outputs[-2:], [-0.7, 0.0])

        robot.teleop_init()
        robot.teleop_periodic()
        robot.disabled_init()
        self.assertEqual(outputs[-2:], [-0.7, 0.0])
        self.module.steer_motor.set_control.assert_not_called()
        for other in (robot.drivetrain.front_right, robot.drivetrain.back_left, robot.drivetrain.back_right):
            self.assertEqual(other.mock_calls, [])


if __name__ == "__main__":
    unittest.main()
