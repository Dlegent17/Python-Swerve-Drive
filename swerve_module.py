"""Simulation drivetrain with open-loop drive control and wheel feedback."""

import math

from phoenix6 import CANBus, configs, controls, hardware, signals
from wpimath import Rotation2d, SwerveModuleVelocity

import constants


def _check_status(status, operation: str) -> None:
    """Report failed Phoenix configuration and control requests."""
    if not status.is_ok():
        raise RuntimeError(f"{operation} failed: {status}")


def _motor_direction(inverted: bool):
    if inverted:
        return signals.InvertedValue.CLOCKWISE_POSITIVE
    return signals.InvertedValue.COUNTER_CLOCKWISE_POSITIVE


class SwerveModule:
    def __init__(self, module_constants: constants.SwerveModuleConstants, can_bus: CANBus):
        self.constants = module_constants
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
        return velocity.value * math.pi * constants.WHEEL_DIAMETER_M

    def set_drive_output(self, output: float) -> None:
        """Request a signed fraction of the available drive voltage."""
        duty_cycle = max(-1.0, min(1.0, output)) if math.isfinite(output) else 0.0
        request = self._drive_request.with_output(duty_cycle)
        _check_status(
            self.drive_motor.set_control(request),
            f"Set drive output (CAN {self.constants.drive_can_id})",
        )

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
            # Drive is open loop. Convert the signed speed reference to a duty cycle.
            self.set_drive_output(compensated.velocity / constants.MAX_DRIVE_SPEED_MPS)
        except RuntimeError:
            # A failed request could leave the previous cycle's output active.
            self.stop()
            raise
        return compensated

    def stop(self) -> None:
        try:
            self.set_drive_output(0.0)
        finally:
            _check_status(
                self.steer_motor.set_control(self._neutral_request),
                f"Neutral steering (CAN {self.constants.steer_can_id})",
            )

    def _configure_encoder(self) -> None:
        config = configs.CANcoderConfiguration()
        config.magnet_sensor.magnet_offset = self.constants.encoder_offset_rotations
        config.magnet_sensor.sensor_direction = signals.SensorDirectionValue.COUNTER_CLOCKWISE_POSITIVE
        config.magnet_sensor.absolute_sensor_discontinuity_point = constants.ENCODER_DISCONTINUITY_ROTATIONS
        _check_status(self.encoder.configurator.apply(config), "Configure CANcoder")

    def _configure_drive_motor(self) -> None:
        config = configs.TalonFXConfiguration()
        config.motor_output.neutral_mode = signals.NeutralModeValue.BRAKE
        config.current_limits.supply_current_limit_enable = True
        config.current_limits.supply_current_limit = constants.DRIVE_SUPPLY_CURRENT_LIMIT_A
        config.current_limits.stator_current_limit_enable = True
        config.current_limits.stator_current_limit = constants.DRIVE_STATOR_CURRENT_LIMIT_A
        # Phoenix mechanism feedback is now in wheel rotations (and rotations/s).
        config.feedback.sensor_to_mechanism_ratio = constants.DRIVE_GEAR_RATIO
        config.motor_output.inverted = _motor_direction(self.constants.drive_inverted)
        _check_status(self.drive_motor.configurator.apply(config), "Configure drive motor")

    def _configure_steer_motor(self) -> None:
        config = configs.TalonFXConfiguration()
        config.motor_output.neutral_mode = signals.NeutralModeValue.BRAKE
        config.current_limits.supply_current_limit_enable = True
        config.current_limits.supply_current_limit = constants.STEER_SUPPLY_CURRENT_LIMIT_A
        config.current_limits.stator_current_limit_enable = True
        config.current_limits.stator_current_limit = constants.STEER_STATOR_CURRENT_LIMIT_A
        config.feedback.feedback_remote_sensor_id = self.constants.encoder_can_id
        config.feedback.feedback_sensor_source = signals.FeedbackSensorSourceValue.REMOTE_CANCODER
        config.closed_loop_general.continuous_wrap = True
        config.motor_output.inverted = _motor_direction(self.constants.steer_inverted)
        config.slot0.k_p = constants.STEER_KP
        _check_status(self.steer_motor.configurator.apply(config), "Configure steer motor")

    def set_steer_angle_turns(self, target_turns: float) -> None:
        request = self._steer_request.with_position(target_turns)
        _check_status(
            self.steer_motor.set_control(request),
            f"Set steering angle (CAN {self.constants.steer_can_id})",
        )

    def get_steer_angle_turns(self) -> float | None:
        position = self.encoder.get_absolute_position()
        return position.value if position.status.is_ok() else None


class Drivetrain:
    def __init__(self) -> None:
        self.can_bus = CANBus(constants.SIM_CAN_BUS_NAME)
        self.gyro = hardware.Pigeon2(constants.SIM_PIGEON_CAN_ID, self.can_bus)
        self.front_left = SwerveModule(constants.FRONT_LEFT, self.can_bus)
        self.front_right = SwerveModule(constants.FRONT_RIGHT, self.can_bus)
        self.back_left = SwerveModule(constants.BACK_LEFT, self.can_bus)
        self.back_right = SwerveModule(constants.BACK_RIGHT, self.can_bus)
        _check_status(self.gyro.configurator.apply(configs.Pigeon2Configuration()), "Configure gyro")
        self.zero_heading()

    def zero_heading(self) -> None:
        _check_status(self.gyro.set_yaw(0.0), "Zero gyro heading")  # Degrees.
