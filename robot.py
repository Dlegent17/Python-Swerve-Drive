import math
import time

import wpilib

import ntcore
import constants
from swerve_module import Drivetrain
from drive_sim import DriveMotorSim

class MyRobot(wpilib.TimedRobot):
    def __init__(self):
        super().__init__()
        if not wpilib.RobotBase.is_simulation():
            raise RuntimeError("This project currently supports simulation only")
        self.controller = wpilib.XboxController(0)
        # Use our 5% deadband once, without the controller's default filtering.
        self.controller.set_left_y_deadband(0.0)
        self.previous_error = None
        print("Robot initialized successfully!")
        self.drivetrain = Drivetrain()
        self.front_left_sim = DriveMotorSim(self.drivetrain.front_left.drive_motor)

        drive_table = ntcore.NetworkTableInstance.get_default().get_table("Drive")
        self._joystick_pub = drive_table.get_double_topic("Joystick Input").publish()
        self._desired_vel_pub = drive_table.get_double_topic("Desired Velocity (m/s)").publish()
        self._measured_vel_pub = drive_table.get_double_topic("Measured Velocity (m/s)").publish()
        
    def simulation_periodic(self):
        self.front_left_sim.update(constants.LOOP_PERIOD_S)
    
    def teleop_init(self):
        self.previous_error = None
        self._next_report_s = 0.0
        print("Teleop Start")

    def teleop_exit(self):
        self.drivetrain.front_left.stop()

    def disabled_init(self):
        self.drivetrain.front_left.stop()
        print("Robot Disabled")

    def calculate_wheel_velocity(self, rotor_velocity_rps, gear_ratio, wheel_diameter_m):
        """Convert raw rotor speed only. Phoenix wheel feedback is already geared."""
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

    def robot_periodic(self):
        measured_speed_mps = self.drivetrain.front_left.get_drive_velocity_mps()
        if measured_speed_mps is not None:
            self._measured_vel_pub.set(measured_speed_mps)
        
    def calculate_drive_speed(self, joystick, max_speed_mps):
        return joystick * max_speed_mps

    def teleop_periodic(self):
        # Forward on the left stick is negative Y. A disconnected controller means stop.
        forward = -self.controller.get_left_y() if self.controller.is_connected() else 0.0
        output = self.apply_deadband(forward, constants.JOYSTICK_DEADBAND)
        module = self.drivetrain.front_left
        module.set_drive_output(output)

        measured_speed_mps = module.get_drive_velocity_mps()
        now = time.monotonic()
        report = now >= self._next_report_s
        if report:
            self._next_report_s = now + constants.DRIVE_REPORT_PERIOD_S
        if measured_speed_mps is None:
            self.previous_error = None
            if report:
                print(f"Front left: request={output:+.0%}, wheel speed unavailable")
            return
        
        
        
        # The speed reference and P/D terms are for comparison only.
        desired_speed_mps = self.calculate_drive_speed(output, constants.MAX_DRIVE_SPEED_MPS)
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

        self._joystick_pub.set(output)
        self._desired_vel_pub.set(desired_speed_mps)
        self._measured_vel_pub.set(measured_speed_mps)
        
        # if report:
        #     print(
        #         f"Front left: request={output:+.0%}, wheel={measured_speed_mps:+.2f} m/s, "
        #         f"reference={desired_speed_mps:+.2f} m/s, error={velocity_error_mps:+.2f} m/s, "
        #         f"P={proportional_output:+.3f}, D={derivative_output:+.3f}"
        #     )
