import math

import ntcore
import wpilib

import constants
from module_sim import ModuleSim
from swerve_module import Drivetrain


class MyRobot(wpilib.TimedRobot):
    def __init__(self):
        super().__init__()
        if not wpilib.RobotBase.is_simulation():
            raise RuntimeError("This project currently supports simulation only")

        self.controller = wpilib.XboxController(0)
        self.controller.set_left_x_deadband(0.0)
        self.controller.set_left_y_deadband(0.0)
        self.drivetrain = Drivetrain()
        self.front_left_sim = ModuleSim(self.drivetrain.front_left)
        self.steer_target_turns = None

        tables = ntcore.NetworkTableInstance.get_default()
        drive_table = tables.get_table("Drive")
        self._joystick_pub = drive_table.get_double_topic("Joystick Input").publish()
        self._desired_vel_pub = drive_table.get_double_topic("Desired Velocity (m/s)").publish()
        self._measured_vel_pub = drive_table.get_double_topic("Measured Velocity (m/s)").publish()
        steer_table = tables.get_table("Steer")
        self._steer_target_pub = steer_table.get_double_topic("Target Angle (deg)").publish()
        self._steer_measured_pub = steer_table.get_double_topic("Measured Angle (deg)").publish()
        self._steer_error_pub = steer_table.get_double_topic("Angle Error (deg)").publish()
        print("Robot initialized successfully!")

    def simulation_periodic(self):
        self.front_left_sim.update(constants.LOOP_PERIOD_S)

    def teleop_init(self):
        self.steer_target_turns = self.drivetrain.front_left.get_steer_angle_turns()
        print("Teleop Start")

    def _stop_front_left(self):
        self.drivetrain.front_left.stop()
        self.steer_target_turns = None
        self._joystick_pub.set(0.0)
        self._desired_vel_pub.set(0.0)

    def teleop_exit(self):
        self._stop_front_left()

    def disabled_init(self):
        self._stop_front_left()
        print("Robot Disabled")

    def robot_periodic(self):
        module = self.drivetrain.front_left
        speed_mps = module.get_drive_velocity_mps()
        self._measured_vel_pub.set(math.nan if speed_mps is None else speed_mps)

        measured = module.get_steer_angle_turns()
        target = self.steer_target_turns
        self._steer_target_pub.set(math.nan if target is None else target * 360)
        self._steer_measured_pub.set(math.nan if measured is None else measured * 360)
        error_deg = math.nan
        if target is not None and measured is not None:
            error_deg = ((target - measured + 0.5) % 1.0 - 0.5) * 360
        self._steer_error_pub.set(error_deg)

    def teleop_periodic(self):
        if not self.controller.is_connected():
            self._stop_front_left()
            return

        module = self.drivetrain.front_left
        output = self.apply_deadband(-self.controller.get_left_y(), constants.JOYSTICK_DEADBAND)
        module.set_drive_output(output)
        self._joystick_pub.set(output)
        self._desired_vel_pub.set(self.calculate_drive_speed(output, constants.MAX_DRIVE_SPEED_MPS))

        # Start from the actual module angle on enable or controller reconnection.
        if self.steer_target_turns is None:
            self.steer_target_turns = module.get_steer_angle_turns()
            if self.steer_target_turns is None:
                return
        steer_input = self.apply_deadband(-self.controller.get_left_x(), constants.JOYSTICK_DEADBAND)
        self.steer_target_turns += steer_input * constants.STEER_RATE_TURNS_PER_SEC * constants.LOOP_PERIOD_S
        module.set_steer_angle_turns(self.steer_target_turns)

    def calculate_wheel_velocity(self, rotor_velocity_rps, gear_ratio, wheel_diameter_m):
        """Convert raw rotor speed only. Phoenix wheel feedback is already geared."""
        return (rotor_velocity_rps / gear_ratio) * wheel_diameter_m * math.pi

    # Educational calculations kept for the drive lessons.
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
