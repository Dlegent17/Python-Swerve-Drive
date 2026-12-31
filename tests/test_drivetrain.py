import math
import unittest

import ntcore
from unittest.mock import MagicMock, patch

from phoenix6 import StatusCode, controls, signals
from wpimath import Rotation2d, SwerveModuleVelocity

from config import driver, timing
from config import swerve as swerve_config
from robot import MyRobot, nearby_cardinal_deg
from subsystems.swerve.drivetrain import Drivetrain
from subsystems.swerve.swerve_module import SwerveModule


def simulated_device():
    device = MagicMock()
    device.configurator.apply.return_value = StatusCode.OK
    device.set_yaw.return_value = StatusCode.OK
    device.set_control.return_value = StatusCode.OK
    return device


class CardinalSnapTests(unittest.TestCase):
    def test_snap_range_and_diagonals(self):
        for heading in (-180, -90, 0, 90, 180):
            for offset in (-12, 0, 12):
                self.assertEqual(nearby_cardinal_deg(heading + offset, 12), heading)
            self.assertIsNone(nearby_cardinal_deg(heading + 13, 12))
        self.assertIsNone(nearby_cardinal_deg(45, 12))

    @patch("robot.SwerveTelemetry")
    @patch("robot.DrivetrainSim")
    @patch("robot.Drivetrain")
    @patch("robot.wpilib.XboxController")
    def test_manual_only_snaps_on_release(self, controller, drivetrain, sim, telemetry):
        module = drivetrain.return_value.front_left
        module.get_steer_angle_turns.return_value = 84 / 360
        stick = controller.return_value
        stick.is_connected.return_value = True
        stick.get_a_button.return_value = True  # Manual front-left mode
        stick.get_right_x.return_value = 0.0
        stick.get_left_y.return_value = 0.0
        stick.get_left_x.return_value = 0.0
        robot = MyRobot()
        robot.teleop_start()
        robot.teleop_periodic()
        self.assertAlmostEqual(robot.steer_target_turns * 360, 84)
        stick.get_left_x.return_value = -1.0
        for _ in range(6):
            robot.teleop_periodic()
        self.assertAlmostEqual(robot.steer_target_turns * 360, 94.8)
        stick.get_left_x.return_value = 0.1141
        robot.teleop_periodic()
        module.set_steer_angle_turns.assert_called_with(0.25)

    @patch("robot.SwerveTelemetry")
    @patch("robot.DrivetrainSim")
    @patch("robot.Drivetrain")
    @patch("robot.wpilib.XboxController")
    def test_direction_snap_preserves_speed_and_releases_cleanly(self, controller, drivetrain, sim, telemetry):
        module = drivetrain.return_value.front_left
        module.set_desired_state.side_effect = lambda desired: desired
        robot = MyRobot()

        def aim(angle):
            # Teleop no longer uses this method, so call it directly.
            heading_rad = math.radians(angle)
            robot._drive_in_direction(0.95 * math.cos(heading_rad), 0.95 * math.sin(heading_rad))
            desired = module.set_desired_state.call_args.args[0]
            self.assertAlmostEqual(desired.velocity, 0.95 * swerve_config.MAX_DRIVE_SPEED_MPS)
            return desired.angle.degrees()

        for angle, expected in [(10, 0), (14, 0), (17, 17), (14, 14), (80, 90),
                                (104, 90), (45, 45), (-100, -90), (170, 180), (-166, 180)]:
            with self.subTest(angle=angle):
                self.assertAlmostEqual(math.remainder(aim(angle) - expected, 360), 0)
        robot._drive_in_direction(0.0, 0.0)
        self.assertAlmostEqual(aim(166), 166)


class DrivetrainTests(unittest.TestCase):
    @patch("subsystems.swerve.drivetrain.hardware.Pigeon2", side_effect=lambda *args: simulated_device())
    @patch("subsystems.swerve.swerve_module.hardware.CANcoder", side_effect=lambda *args: simulated_device())
    @patch("subsystems.swerve.swerve_module.hardware.TalonFX", side_effect=lambda *args: simulated_device())
    @patch("subsystems.swerve.drivetrain.CANBus", return_value="simulated bus")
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
            self.assertEqual(drive_config.feedback.sensor_to_mechanism_ratio, swerve_config.DRIVE_GEAR_RATIO)
            self.assertEqual(steer_config.feedback.feedback_remote_sensor_id, module.constants.encoder_can_id)
            self.assertEqual(steer_config.feedback.feedback_sensor_source, signals.FeedbackSensorSourceValue.REMOTE_CANCODER)
            self.assertEqual(encoder_config.magnet_sensor.magnet_offset, module.constants.encoder_offset_rotations)
        self.assertEqual([call.args[0] for call in motor.call_args_list], [11, 12, 21, 22, 31, 32, 41, 42])
        self.assertEqual([call.args[0] for call in encoder.call_args_list], [13, 23, 33, 43])
        self.assertTrue(all(call.args[1] == "simulated bus" for call in motor.call_args_list + encoder.call_args_list))
        drivetrain.gyro.set_yaw.assert_called_once_with(0.0)
        self.assertEqual(motor.call_count, 8)
        self.assertEqual(encoder.call_count, 4)

    @patch("subsystems.swerve.swerve_module.hardware.CANcoder")
    @patch("subsystems.swerve.swerve_module.hardware.TalonFX", side_effect=lambda *args: simulated_device())
    def test_failed_configuration_is_reported(self, motor, encoder):
        encoder.return_value = simulated_device()
        encoder.return_value.configurator.apply.return_value = StatusCode.ECU_IS_NOT_PRESENT
        with self.assertRaisesRegex(RuntimeError, "Configure CANcoder failed"):
            SwerveModule(swerve_config.FRONT_LEFT, "simulated bus")

    def test_rotor_velocity_converts_to_meters_per_second(self):
        speed_mps = MyRobot.calculate_wheel_velocity(None, 65.12, 8.14, 0.1016)
        self.assertAlmostEqual(speed_mps, 8 * math.pi * 0.1016)


class DriveControlTests(unittest.TestCase):
    def setUp(self):
        with (
            patch("subsystems.swerve.swerve_module.hardware.TalonFX", side_effect=lambda *args: simulated_device()),
            patch("subsystems.swerve.swerve_module.hardware.CANcoder", side_effect=lambda *args: simulated_device()),
        ):
            self.module = SwerveModule(swerve_config.FRONT_LEFT, "simulated bus")
        self.motor = self.module.drive_motor

    def test_wheel_feedback_is_already_geared(self):
        signal = self.motor.get_velocity.return_value
        signal.status = StatusCode.OK
        signal.value = -8.0
        self.assertAlmostEqual(
            self.module.get_drive_velocity_mps(), -8.0 * math.pi * swerve_config.WHEEL_DIAMETER_M
        )
        signal.status = StatusCode.ECU_IS_NOT_PRESENT
        self.assertIsNone(self.module.get_drive_velocity_mps())

    def test_optimized_steering_and_signed_drive_output(self):
        angle = self.module.encoder.get_absolute_position.return_value
        angle.status = StatusCode.OK
        # Measured angle, request angle, speed, steering target, compensated speed.
        cases = (
            (0, 0, 2, 0, 2),
            (0, 60, 2, 60, 1),
            (0, 90, 2, 90, 0),
            (0, 91, 2, -89, -2 * math.cos(math.radians(89))),
            (0, 120, 2, -60, -1),
            (0, 180, 2, 0, -2),
            (0, -120, -2, 60, 1),
            (179, -179, 2, -179, 2 * math.cos(math.radians(2))),
            (160, 170, 2, 170, 2 * math.cos(math.radians(10))),
        )
        for current, requested, speed, target, expected in cases:
            with self.subTest(current=current, requested=requested, speed=speed):
                angle.value = current / 360
                desired = SwerveModuleVelocity(speed, Rotation2d.from_degrees(requested))
                command = self.module.set_desired_state(desired)
                self.assertAlmostEqual(command.velocity, expected)
                steer = self.module.steer_motor.set_control.call_args.args[0]
                drive = self.motor.set_control.call_args.args[0]
                self.assertAlmostEqual(steer.position, target / 360)
                self.assertAlmostEqual(drive.output, expected / swerve_config.DRIVE_FULL_OUTPUT_SPEED_MPS)

    def test_compensation_recovers_as_the_wheel_aligns(self):
        angle = self.module.encoder.get_absolute_position.return_value
        angle.status = StatusCode.OK
        desired = SwerveModuleVelocity(2, Rotation2d.from_degrees(120))
        for current, expected in [(0, -1), (-30, -math.sqrt(3)), (-60, -2)]:
            angle.value = current / 360
            command = self.module.set_desired_state(desired)
            self.assertAlmostEqual(command.velocity, expected)
            self.assertAlmostEqual(command.angle.degrees(), -60)
        self.assertAlmostEqual(desired.velocity, 2)
        self.assertAlmostEqual(desired.angle.degrees(), 120)

    def test_missing_steering_feedback_stops_both_motors(self):
        angle = self.module.encoder.get_absolute_position.return_value
        angle.status = StatusCode.ECU_IS_NOT_PRESENT
        desired = SwerveModuleVelocity(2, Rotation2d.from_degrees(120))
        self.assertIsNone(self.module.set_desired_state(desired))
        self.assertEqual(self.motor.set_control.call_args.args[0].output, 0.0)
        self.assertIsInstance(self.module.steer_motor.set_control.call_args.args[0], controls.NeutralOut)

    def test_failed_steering_request_clears_previous_drive_output(self):
        angle = self.module.encoder.get_absolute_position.return_value
        angle.status = StatusCode.OK
        angle.value = 0.0
        self.module.set_drive_output(0.5)
        self.module.steer_motor.set_control.side_effect = [StatusCode.ECU_IS_NOT_PRESENT, StatusCode.OK]
        with self.assertRaisesRegex(RuntimeError, "Set steering angle .*CAN 12.*failed"):
            self.module.set_desired_state(SwerveModuleVelocity(2, Rotation2d.from_degrees(30)))
        self.assertEqual(self.motor.set_control.call_args.args[0].output, 0.0)
        self.assertIsInstance(self.module.steer_motor.set_control.call_args.args[0], controls.NeutralOut)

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

    @patch("robot.SwerveTelemetry")
    @patch("robot.DrivetrainSim")
    @patch("robot.Drivetrain")
    @patch("robot.wpilib.XboxController")
    def test_front_left_tracks_live_input_and_stops(self, controller, drivetrain, sim, telemetry):
        drivetrain.return_value.front_left = self.module
        drivetrain.return_value.stop.side_effect = self.module.stop
        stick = controller.return_value
        stick.is_connected.return_value = True
        stick.get_left_x.return_value = 0.0
        stick.get_a_button.return_value = True  # Manual front-left mode
        stick.get_right_x.return_value = 0.0
        angle = self.module.encoder.get_absolute_position.return_value
        angle.status = StatusCode.OK
        angle.value = 0.125
        robot = MyRobot()
        robot.teleop_start()

        for y, expected in [(-0.6, 0.6), (-0.05, 0.0), (0.05, 0.0), (0.06, -0.06), (0.7, -0.7)]:
            with self.subTest(y=y):
                stick.get_left_y.return_value = y
                robot.teleop_periodic()
                speed_mps = expected * swerve_config.MAX_DRIVE_SPEED_MPS
                self.assertAlmostEqual(
                    self.motor.set_control.call_args.args[0].output,
                    speed_mps / swerve_config.DRIVE_FULL_OUTPUT_SPEED_MPS,
                )

        steer_control = self.module.steer_motor.set_control
        self.assertAlmostEqual(steer_control.call_args.args[0].position, 0.125)
        # Steering keeps working while drive telemetry is unavailable.
        self.motor.get_velocity.return_value.status = StatusCode.ECU_IS_NOT_PRESENT
        stick.get_left_x.return_value = -1.0
        robot.teleop_periodic()
        step = driver.STEER_RATE_TURNS_PER_SEC * timing.LOOP_PERIOD_S
        self.assertAlmostEqual(steer_control.call_args.args[0].position, 0.125 + step)
        # A resting controller produced about 11.4% horizontal input.
        for x in (0.03, 0.1141, -0.1141, 0.15, -0.15):
            stick.get_left_x.return_value = x
            robot.teleop_periodic()
            self.assertAlmostEqual(steer_control.call_args.args[0].position, 0.125 + step)
        stick.get_left_x.return_value = 0.16
        robot.teleop_periodic()
        self.assertAlmostEqual(steer_control.call_args.args[0].position, 0.125 + step * 0.84)

        # Cross the absolute encoder boundary in each direction with the stick.
        robot.steer_target_turns = 0.5 - step / 2
        stick.get_left_x.return_value = -1.0
        robot.teleop_periodic()
        self.assertAlmostEqual(steer_control.call_args.args[0].position, -0.5 + step / 2)
        stick.get_left_x.return_value = 1.0
        robot.teleop_periodic()
        self.assertAlmostEqual(steer_control.call_args.args[0].position, 0.5 - step / 2)
        stick.get_left_x.return_value = 0.0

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
        robot.teleop_end()
        assert_stopped()
        robot.teleop_start()
        robot.teleop_periodic()
        robot.disabled_start()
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
        sim.assert_called_once_with(drivetrain.return_value)
        sim.return_value.update.assert_called_once_with(timing.LOOP_PERIOD_S)
        for other in (drivetrain.return_value.front_right, drivetrain.return_value.back_left, drivetrain.return_value.back_right):
            self.assertEqual(other.mock_calls, [])


if __name__ == "__main__":
    unittest.main()
