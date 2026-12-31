import math

import ntcore
import wpilib

from config import driver, timing
from config import swerve as swerve_config
from simulation.drivetrain_sim import DrivetrainSim
from subsystems.swerve.swerve_kinematics import calculate_module_velocities
from subsystems.swerve.drivetrain import Drivetrain
from subsystems.swerve.telemetry import SwerveTelemetry


def wrap_turns(turns: float) -> float:
    """Express a steering angle in the CANcoder range [-180, 180) degrees."""
    return (turns + 0.5) % 1.0 - 0.5


def nearby_cardinal_deg(angle_deg: float, tolerance_deg: float) -> int | None:
    """Return a multiple of 90 degrees when the input is close enough."""
    nearest = round(angle_deg / 90) * 90
    if abs(angle_deg - nearest) <= tolerance_deg:
        return nearest
    return None


class MyRobot(wpilib.TimedRobot):
    def __init__(self):
        super().__init__()
        if not wpilib.RobotBase.is_simulation():
            raise RuntimeError("This project currently supports simulation only")

        self.controller = wpilib.XboxController(0)
        self.controller.set_left_x_deadband(0.0)
        self.controller.set_left_y_deadband(0.0)
        self.drivetrain = Drivetrain()
        self.drivetrain_sim = DrivetrainSim(self.drivetrain)
        self.swerve_telemetry = SwerveTelemetry(self.drivetrain)
        self._manual_mode = False
        self.steer_target_turns = None
        self._manual_turning = False
        self._snapped_heading_deg = None

        tables = ntcore.NetworkTableInstance.get_default()
        drive_table = tables.get_table("Drive")
        self._joystick_pub = drive_table.get_double_topic("Joystick Input").publish()
        self._desired_vel_pub = drive_table.get_double_topic("Desired Velocity (m/s)").publish()
        self._compensated_vel_pub = drive_table.get_double_topic("Compensated Velocity (m/s)").publish()
        self._measured_vel_pub = drive_table.get_double_topic("Measured Velocity (m/s)").publish()
        steer_table = tables.get_table("Steer")
        self._raw_x_pub = steer_table.get_double_topic("Raw Stick X").publish()
        self._steer_input_pub = steer_table.get_double_topic("Steering Input").publish()
        self._requested_angle_pub = steer_table.get_double_topic("Requested Angle (deg)").publish()
        self._steer_target_pub = steer_table.get_double_topic("Target Angle (deg)").publish()
        self._steer_measured_pub = steer_table.get_double_topic("Measured Angle (deg)").publish()
        self._steer_error_pub = steer_table.get_double_topic("Angle Error (deg)").publish()
        print("Robot initialized successfully!")

    def simulation_periodic(self):
        self.drivetrain_sim.update(timing.LOOP_PERIOD_S)

    def teleop_start(self):
        self.steer_target_turns = self.drivetrain.front_left.get_steer_angle_turns()
        print("Teleop Start")

    def _stop_all(self):
        self.drivetrain.stop()
        self._manual_mode = False
        self.steer_target_turns = None
        self._manual_turning = False
        self._snapped_heading_deg = None
        self._joystick_pub.set(0.0)
        self._raw_x_pub.set(math.nan)
        self._steer_input_pub.set(0.0)
        self._desired_vel_pub.set(0.0)
        self._compensated_vel_pub.set(0.0)
        self._requested_angle_pub.set(math.nan)

    def teleop_end(self):
        self._stop_all()

    def disabled_start(self):
        self._stop_all()
        print("Robot Disabled")

    def robot_periodic(self):
        self.swerve_telemetry.update()
        module = self.drivetrain.front_left
        speed_mps = module.get_drive_velocity_mps()
        self._measured_vel_pub.set(math.nan if speed_mps is None else speed_mps)

        measured = module.get_steer_angle_turns()
        target = self.steer_target_turns
        self._steer_target_pub.set(math.nan if target is None else target * 360)
        self._steer_measured_pub.set(math.nan if measured is None else measured * 360)
        error_deg = math.nan
        if target is not None and measured is not None:
            error_deg = wrap_turns(target - measured) * 360
        self._steer_error_pub.set(error_deg)

    def teleop_periodic(self):
        if not self.controller.is_connected():
            self._stop_all()
            return

        forward = self.apply_deadband(-self.controller.get_left_y(), driver.JOYSTICK_DEADBAND)
        raw_x = self.controller.get_left_x()
        left = self.apply_deadband(-raw_x, driver.STEER_DEADBAND)
        self._raw_x_pub.set(raw_x)
        self._steer_input_pub.set(left)
        self._joystick_pub.set(forward)
        # Pushing the stick right is positive, but counterclockwise rotation is positive.
        turn = self.apply_deadband(-self.controller.get_right_x(), driver.ROTATION_DEADBAND)

        manual = self.controller.get_a_button()
        if manual and not self._manual_mode:
            # Manual mode only commands front-left, so stop the other three first.
            self.drivetrain.stop()
        self._manual_mode = manual

        if manual:
            self._drive_manual(forward, left)
        else:
            self._manual_turning = False
            self._drive_four_wheels(forward, left, turn)

    def _drive_in_direction(self, forward, left):
        """Use the front-left kinematics target for a pure translation."""
        if forward == 0.0 and left == 0.0:
            self._snapped_heading_deg = None
            # A centered stick has no direction. Keep the last steering target.
            self.drivetrain.front_left.set_drive_output(0.0)
            self._requested_angle_pub.set(math.nan)
            self._desired_vel_pub.set(0.0)
            self._compensated_vel_pub.set(0.0)
            return

        # Snap the direction before kinematics. Preserve the filtered stick magnitude.
        magnitude = math.hypot(forward, left)
        angle_deg = math.degrees(math.atan2(left, forward))
        cardinal = nearby_cardinal_deg(angle_deg, driver.CARDINAL_SNAP_DEG)
        if self._snapped_heading_deg is not None:
            change_deg = math.remainder(angle_deg - self._snapped_heading_deg, 360)
            if abs(change_deg) <= driver.CARDINAL_RELEASE_DEG:
                cardinal = self._snapped_heading_deg
        self._snapped_heading_deg = cardinal
        if cardinal is not None:
            if abs(cardinal) == 90:
                forward, left = 0.0, math.copysign(magnitude, left)
            else:
                forward, left = math.copysign(magnitude, forward), 0.0

        # Limit diagonal stick input to the same speed as a straight command.
        scale = swerve_config.MAX_DRIVE_SPEED_MPS / max(1.0, magnitude)
        desired = calculate_module_velocities(forward * scale, left * scale, 0.0)[0]
        command = self.drivetrain.front_left.set_desired_state(desired)
        self._requested_angle_pub.set(desired.angle.degrees())
        if command is None:
            self.steer_target_turns = None
            self._desired_vel_pub.set(desired.velocity)
            self._compensated_vel_pub.set(0.0)
            return
        self.steer_target_turns = wrap_turns(command.angle.radians() / math.tau)
        # Optimization can reverse the wheel instead of turning it around. Show that sign
        # so desired and measured velocity can be compared directly.
        reversed_drive = (desired.angle - command.angle).cos() < 0
        self._desired_vel_pub.set(-desired.velocity if reversed_drive else desired.velocity)
        self._compensated_vel_pub.set(command.velocity)

    def _drive_four_wheels(self, forward, left, turn):
        """Convert filtered stick input to robot-relative motion for all four modules."""
        # Limit diagonal stick input to the same speed as a straight command.
        magnitude = math.hypot(forward, left)
        scale = swerve_config.MAX_DRIVE_SPEED_MPS / max(1.0, magnitude)
        self.drivetrain.drive(
            forward * scale,
            left * scale,
            turn * driver.MAX_ROTATION_RAD_PER_S,
        )
        # Manual mode must start from the measured angle, not an old target.
        self.steer_target_turns = None
        # These topics describe front-left manual control only.
        self._desired_vel_pub.set(math.nan)
        self._compensated_vel_pub.set(math.nan)
        self._requested_angle_pub.set(math.nan)

    def _drive_manual(self, forward, left):
        module = self.drivetrain.front_left
        measured_turns = module.get_steer_angle_turns()
        if measured_turns is None:
            # Without a steering angle the wheel could drive in an unknown direction.
            module.stop()
            self.steer_target_turns = None
            self._manual_turning = False
            self._desired_vel_pub.set(0.0)
            self._requested_angle_pub.set(math.nan)
            self._compensated_vel_pub.set(math.nan)
            return

        desired_mps = self.calculate_drive_speed(forward, swerve_config.MAX_DRIVE_SPEED_MPS)
        module.set_drive_velocity_mps(desired_mps)
        self._desired_vel_pub.set(desired_mps)
        self._requested_angle_pub.set(math.nan)
        self._compensated_vel_pub.set(math.nan)

        # Start from the actual module angle on enable, reconnection or encoder recovery.
        if self.steer_target_turns is None:
            self.steer_target_turns = measured_turns
        if left != 0.0:
            step_turns = left * driver.STEER_RATE_TURNS_PER_SEC * timing.LOOP_PERIOD_S
            self.steer_target_turns = wrap_turns(self.steer_target_turns + step_turns)
        elif self._manual_turning:
            # Snap once on release so a held stick can continue through any angle.
            cardinal = nearby_cardinal_deg(self.steer_target_turns * 360, driver.CARDINAL_SNAP_DEG)
            if cardinal is not None:
                self.steer_target_turns = wrap_turns(cardinal / 360)
        self._manual_turning = left != 0.0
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
