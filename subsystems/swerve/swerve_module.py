"""Simulation drivetrain with open-loop drive control and wheel feedback."""

import math

from phoenix6 import CANBus, controls, hardware, signals
from wpimath import Rotation2d, SwerveModulePosition, SwerveModuleVelocity

from config import swerve as swerve_config
from hardware.phoenix import check_status, new_cancoder_config, new_talon_fx_config


def _motor_direction(inverted: bool):
    if inverted:
        return signals.InvertedValue.CLOCKWISE_POSITIVE
    return signals.InvertedValue.COUNTER_CLOCKWISE_POSITIVE


class SwerveModule:
    def __init__(self, module_constants: swerve_config.SwerveModuleConstants, can_bus: CANBus):
        self.constants = module_constants
        # Last optimized and scaled command from set_desired_state(), or None when stopped.
        self.last_target: SwerveModuleVelocity | None = None
        self.drive_motor = hardware.TalonFX(module_constants.drive_can_id, can_bus)
        self.steer_motor = hardware.TalonFX(module_constants.steer_can_id, can_bus)
        self.encoder = hardware.CANcoder(module_constants.encoder_can_id, can_bus)
        self._configure_encoder()
        self._configure_drive_motor()
        self._configure_steer_motor()
        self._drive_request = controls.DutyCycleOut(0.0)
        self._steer_request = controls.PositionVoltage(0.0)
        self._neutral_request = controls.NeutralOut()

    def get_drive_velocity_mps(self) -> float | None:
        """Return wheel speed, or None if Phoenix has no valid reading."""
        velocity = self.drive_motor.get_velocity()
        if not velocity.status.is_ok():
            return None
        # Phoenix already applies the gear ratio and reports wheel rotations/s.
        return velocity.value * math.pi * swerve_config.WHEEL_DIAMETER_M

    def get_position(self) -> SwerveModulePosition | None:
        """Return wheel distance in meters and steering angle, or None without valid feedback."""
        wheel_turns = self.drive_motor.get_position()
        steer_turns = self.get_steer_angle_turns()
        if not wheel_turns.status.is_ok() or steer_turns is None:
            return None
        # Phoenix already applies the gear ratio and reports wheel rotations.
        distance_m = wheel_turns.value * math.pi * swerve_config.WHEEL_DIAMETER_M
        return SwerveModulePosition(distance_m, Rotation2d.from_rotations(steer_turns))

    def set_drive_output(self, output: float) -> None:
        """Request a signed fraction of the available drive voltage."""
        duty_cycle = max(-1.0, min(1.0, output)) if math.isfinite(output) else 0.0
        request = self._drive_request.with_output(duty_cycle)
        check_status(
            self.drive_motor.set_control(request),
            f"Set drive output (CAN {self.constants.drive_can_id})",
        )

    def set_drive_velocity_mps(self, velocity_mps: float) -> None:
        """Request a signed wheel speed. Open loop, so load can slow the wheel."""
        self.set_drive_output(velocity_mps / swerve_config.DRIVE_FULL_OUTPUT_SPEED_MPS)

    def set_desired_state(self, desired: SwerveModuleVelocity) -> SwerveModuleVelocity | None:
        """Apply one kinematics target and return the compensated request for telemetry.

        Call each cycle with the original target so drive output recovers as steering aligns.
        """
        measured_turns = self.get_steer_angle_turns()
        if (
            measured_turns is None
            or not math.isfinite(measured_turns)
            or not math.isfinite(desired.velocity)
            or not math.isfinite(desired.angle.radians())
        ):
            self.stop()
            return None

        current = Rotation2d.from_rotations(measured_turns)
        # Choose the shorter steering path, then scale drive by the remaining error.
        optimized = desired.optimize(current)
        compensated = optimized.cosine_scale(current)
        try:
            self.set_steer_angle_turns(compensated.angle.radians() / math.tau)
            self.set_drive_velocity_mps(compensated.velocity)
        except RuntimeError:
            # A failed request could leave the previous cycle's output active.
            self.stop()
            raise
        self.last_target = compensated
        return compensated

    def stop(self) -> None:
        self.last_target = None
        try:
            self.set_drive_output(0.0)
        finally:
            check_status(
                self.steer_motor.set_control(self._neutral_request),
                f"Neutral steering (CAN {self.constants.steer_can_id})",
            )

    def _configure_encoder(self) -> None:
        config = new_cancoder_config()
        config.magnet_sensor.magnet_offset = self.constants.encoder_offset_rotations
        config.magnet_sensor.sensor_direction = signals.SensorDirectionValue.COUNTER_CLOCKWISE_POSITIVE
        config.magnet_sensor.absolute_sensor_discontinuity_point = swerve_config.ENCODER_DISCONTINUITY_ROTATIONS
        check_status(self.encoder.configurator.apply(config), "Configure CANcoder")

    def _configure_drive_motor(self) -> None:
        config = new_talon_fx_config()
        config.motor_output.neutral_mode = signals.NeutralModeValue.BRAKE
        config.current_limits.supply_current_limit_enable = True
        config.current_limits.supply_current_limit = swerve_config.DRIVE_SUPPLY_CURRENT_LIMIT_A
        config.current_limits.stator_current_limit_enable = True
        config.current_limits.stator_current_limit = swerve_config.DRIVE_STATOR_CURRENT_LIMIT_A
        # Phoenix mechanism feedback is now in wheel rotations (and rotations/s).
        config.feedback.sensor_to_mechanism_ratio = swerve_config.DRIVE_GEAR_RATIO
        config.motor_output.inverted = _motor_direction(self.constants.drive_inverted)
        check_status(self.drive_motor.configurator.apply(config), "Configure drive motor")

    def _configure_steer_motor(self) -> None:
        config = new_talon_fx_config()
        config.motor_output.neutral_mode = signals.NeutralModeValue.BRAKE
        config.current_limits.supply_current_limit_enable = True
        config.current_limits.supply_current_limit = swerve_config.STEER_SUPPLY_CURRENT_LIMIT_A
        config.current_limits.stator_current_limit_enable = True
        config.current_limits.stator_current_limit = swerve_config.STEER_STATOR_CURRENT_LIMIT_A
        config.feedback.feedback_remote_sensor_id = self.constants.encoder_can_id
        config.feedback.feedback_sensor_source = signals.FeedbackSensorSourceValue.REMOTE_CANCODER
        config.closed_loop_general.continuous_wrap = True
        config.motor_output.inverted = _motor_direction(self.constants.steer_inverted)
        config.slot0.k_p = swerve_config.STEER_KP
        check_status(self.steer_motor.configurator.apply(config), "Configure steer motor")

    def set_steer_angle_turns(self, target_turns: float) -> None:
        request = self._steer_request.with_position(target_turns)
        check_status(
            self.steer_motor.set_control(request),
            f"Set steering angle (CAN {self.constants.steer_can_id})",
        )

    def get_steer_angle_turns(self) -> float | None:
        position = self.encoder.get_absolute_position()
        return position.value if position.status.is_ok() else None
