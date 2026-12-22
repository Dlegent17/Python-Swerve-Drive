import math
import unittest

import ntcore
from unittest.mock import MagicMock, patch

from phoenix6 import StatusCode, controls, signals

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
        self.assertIsInstance(self.module.steer_motor.set_control.call_args.args[0], controls.NeutralOut)

    def test_failed_steering_neutral_is_reported(self):
        self.module.steer_motor.set_control.return_value = StatusCode.ECU_IS_NOT_PRESENT
        with self.assertRaisesRegex(RuntimeError, "Neutral steering .*CAN 12.*failed"):
            self.module.stop()
        self.assertEqual(self.motor.set_control.call_args.args[0].output, 0.0)

    @patch("robot.ModuleSim")
    @patch("robot.Drivetrain")
    @patch("robot.wpilib.XboxController")
    def test_front_left_tracks_live_input_and_stops(self, controller, drivetrain, sim):
        drivetrain.return_value.front_left = self.module
        stick = controller.return_value
        stick.is_connected.return_value = True
        stick.get_left_x.return_value = 0.0
        angle = self.module.encoder.get_absolute_position.return_value
        angle.status = StatusCode.OK
        angle.value = 0.125
        robot = MyRobot()
        robot.teleop_init()

        for y, expected in [(-0.6, 0.6), (-0.05, 0.0), (0.05, 0.0), (0.06, -0.06), (0.7, -0.7)]:
            with self.subTest(y=y):
                stick.get_left_y.return_value = y
                robot.teleop_periodic()
                self.assertEqual(self.motor.set_control.call_args.args[0].output, expected)

        steer_control = self.module.steer_motor.set_control
        self.assertAlmostEqual(steer_control.call_args.args[0].position, 0.125)
        # Steering keeps working while drive telemetry is unavailable.
        self.motor.get_velocity.return_value.status = StatusCode.ECU_IS_NOT_PRESENT
        stick.get_left_x.return_value = -1.0
        robot.teleop_periodic()
        step = constants.STEER_RATE_TURNS_PER_SEC * constants.LOOP_PERIOD_S
        self.assertAlmostEqual(steer_control.call_args.args[0].position, 0.125 + step)
        stick.get_left_x.return_value = 0.03
        robot.teleop_periodic()
        self.assertAlmostEqual(steer_control.call_args.args[0].position, 0.125 + step)

        def assert_stopped():
            self.assertEqual(self.motor.set_control.call_args.args[0].output, 0.0)
            self.assertIsInstance(steer_control.call_args.args[0], controls.NeutralOut)

        stick.is_connected.return_value = False
        robot.teleop_periodic()
        assert_stopped()
        stick.is_connected.return_value = True
        angle.value = -0.25
        robot.teleop_periodic()
        self.assertAlmostEqual(steer_control.call_args.args[0].position, -0.25)
        robot.teleop_exit()
        assert_stopped()
        robot.teleop_init()
        robot.teleop_periodic()
        robot.disabled_init()
        assert_stopped()
        # A +179-degree target and a -179-degree sensor reading are two degrees apart.
        robot.steer_target_turns = 179 / 360
        angle.value = -179 / 360
        steer_table = ntcore.NetworkTableInstance.get_default().get_table("Steer")
        error = steer_table.get_double_topic("Angle Error (deg)").subscribe(math.nan)
        robot.robot_periodic()
        self.assertAlmostEqual(error.get(), -2.0)
        angle.status = StatusCode.ECU_IS_NOT_PRESENT
        robot.robot_periodic()
        self.assertTrue(math.isnan(error.get()))
        robot.simulation_periodic()
        sim.assert_called_once_with(self.module)
        sim.return_value.update.assert_called_once_with(constants.LOOP_PERIOD_S)
        for other in (drivetrain.return_value.front_right, drivetrain.return_value.back_left, drivetrain.return_value.back_right):
            self.assertEqual(other.mock_calls, [])


if __name__ == "__main__":
    unittest.main()
