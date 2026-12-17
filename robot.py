import math

import wpilib
from swerve_module import Drivetrain
import constants


class MyRobot(wpilib.TimedRobot):
    def __init__(self):
        super().__init__()
        if not wpilib.RobotBase.is_simulation():
            raise RuntimeError("This project currently supports simulation only")
        self.controller = wpilib.XboxController(0)
        self.drivetrain = Drivetrain()
        self.previous_error = None
        print("Robot initialized successfully!")

    def teleop_init(self):
        self.previous_error = None
        print("Teleop Start")

    def disabled_init(self):
        print("Robot Disabled")
        self.drivetrain.front_left.stop()
        
    def calculate_wheel_velocity(self, rotor_velocity_rps, gear_ratio, wheel_diameter_m):
        # Phoenix mechanism feedback is already in wheel rotations/s and must
        # not be divided by the ratio a second time.
        return (rotor_velocity_rps / gear_ratio) * wheel_diameter_m * math.pi

    def calculate_velocity_error(self, desired_velocity_mps, measured_velocity_mps):
        return desired_velocity_mps - measured_velocity_mps

    def calculate_proportional_output(self, velocity_error_mps, kp):
        return kp * velocity_error_mps

    def calculate_derivative_output(self, current_error_mps, previous_error_mps, kd, dt_s):
        if previous_error_mps is None:
            return 0.0
        return (current_error_mps - previous_error_mps) / dt_s * kd

    def apply_deadband(self, y_pos, deadband):
        if abs(y_pos) > deadband:
            return y_pos
        return 0.0

    def calculate_drive_speed(self, joystick, max_speed_mps):
        return joystick * max_speed_mps

    def teleop_periodic(self):
        # Fixed samples keep this calculation repeatable until sensor feedback is simulated.
        filtered_joystick = self.apply_deadband(
            -self.controller.get_left_y(), constants.JOYSTICK_DEADBAND
        )
        desired_speed_mps = self.calculate_drive_speed(
            filtered_joystick, constants.MAX_DRIVE_SPEED_MPS
        )
        measured_speed_mps = self.drivetrain.front_left.get_drive_velocity_mps()
        
        self.drivetrain.front_left.set_drive_output(filtered_joystick)
        velocity_error_mps = self.calculate_velocity_error(
            desired_speed_mps, measured_speed_mps
        )
        proportional_output = self.calculate_proportional_output(
            velocity_error_mps, constants.DRIVE_KP
        )
        derivative_output = self.calculate_derivative_output(
            velocity_error_mps,
            self.previous_error,
            constants.DRIVE_KD,
            constants.LOOP_PERIOD_S,
        )
        self.previous_error = velocity_error_mps

        print(f"Desired velocity: {desired_speed_mps} m/s")
        print(f"Wheel velocity: {measured_speed_mps} m/s")
        print(f"Velocity error: {velocity_error_mps} m/s")
        print(f"Proportional output: {proportional_output}")
        print(f"Derivative output: {derivative_output}")
