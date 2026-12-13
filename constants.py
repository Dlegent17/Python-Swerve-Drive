"""Unverified educational settings for simulation, not robot specifications."""

from dataclasses import dataclass

# Device IDs, offsets, directions, and current limits below are placeholders.
# An empty CAN bus name selects the default Phoenix bus in simulation.
SIM_CAN_BUS_NAME = ""
SIM_PIGEON_CAN_ID = 1


@dataclass(frozen=True)
class SwerveModuleConstants:
    drive_can_id: int
    steer_can_id: int
    encoder_can_id: int
    encoder_offset_rotations: float = 0.0
    drive_inverted: bool = False
    steer_inverted: bool = False


FRONT_LEFT = SwerveModuleConstants(11, 12, 13)
FRONT_RIGHT = SwerveModuleConstants(21, 22, 23)
BACK_LEFT = SwerveModuleConstants(31, 32, 33)
BACK_RIGHT = SwerveModuleConstants(41, 42, 43)

# Motor rotor rotations per wheel rotation, not a physical specification.
DRIVE_GEAR_RATIO = 8.14
WHEEL_DIAMETER_M = 0.1016
MAX_DRIVE_SPEED_MPS = 4.0
DRIVE_SUPPLY_CURRENT_LIMIT_A = 40.0
DRIVE_STATOR_CURRENT_LIMIT_A = 60.0
STEER_SUPPLY_CURRENT_LIMIT_A = 20.0
STEER_STATOR_CURRENT_LIMIT_A = 40.0
ENCODER_DISCONTINUITY_ROTATIONS = 0.5

# Fixed sample inputs and educational gains for the current calculation only.
SAMPLE_JOYSTICK_Y = 0.2  # Dimensionless, in the range -1 to 1.
SAMPLE_ROTOR_VELOCITY_RPS = 65.12  # Motor rotor rotations per second.
JOYSTICK_DEADBAND = 0.05
# Coefficients for printed educational P/D terms, not verified motor commands.
DRIVE_KP = 0.2
DRIVE_KD = 0.01
LOOP_PERIOD_S = 0.02
