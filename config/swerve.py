"""Unverified educational swerve settings for simulation, not robot specifications."""

from dataclasses import dataclass

from config import can_ids


# Offsets, directions, and current limits below are placeholders.
@dataclass(frozen=True)
class SwerveModuleConstants:
    drive_can_id: int
    steer_can_id: int
    encoder_can_id: int
    encoder_offset_rotations: float = 0.0
    drive_inverted: bool = False
    steer_inverted: bool = False


FRONT_LEFT = SwerveModuleConstants(
    can_ids.FRONT_LEFT_DRIVE, can_ids.FRONT_LEFT_STEER, can_ids.FRONT_LEFT_ENCODER
)
FRONT_RIGHT = SwerveModuleConstants(
    can_ids.FRONT_RIGHT_DRIVE, can_ids.FRONT_RIGHT_STEER, can_ids.FRONT_RIGHT_ENCODER
)
BACK_LEFT = SwerveModuleConstants(
    can_ids.BACK_LEFT_DRIVE, can_ids.BACK_LEFT_STEER, can_ids.BACK_LEFT_ENCODER
)
BACK_RIGHT = SwerveModuleConstants(
    can_ids.BACK_RIGHT_DRIVE, can_ids.BACK_RIGHT_STEER, can_ids.BACK_RIGHT_ENCODER
)

# Simulated center-to-center distances between steering axes.
# Verify these separately from the outer frame dimensions.
TEST_WHEELBASE_M = 0.527  # Front to back
TEST_TRACK_WIDTH_M = 0.527  # Left to right

# Motor rotor rotations per wheel rotation, not a physical specification.
DRIVE_GEAR_RATIO = 8.14
WHEEL_DIAMETER_M = 0.1016
MAX_DRIVE_SPEED_MPS = 4.0  # Fastest speed the driver can request
# Unloaded wheel speed at 100% output, measured in simulation. Re-measure on real hardware
# and whenever the motor, gear ratio or wheel diameter changes.
DRIVE_FULL_OUTPUT_SPEED_MPS = 4.84
DRIVE_SUPPLY_CURRENT_LIMIT_A = 40.0
DRIVE_STATOR_CURRENT_LIMIT_A = 60.0
# Example gains for the educational P/D calculations.
DRIVE_KP = 0.2
DRIVE_KD = 0.01

STEER_KP = 24.0
STEER_GEAR_RATIO = 12.0
STEER_INERTIA_KG_M2 = 0.01
STEER_SUPPLY_CURRENT_LIMIT_A = 20.0
STEER_STATOR_CURRENT_LIMIT_A = 40.0
ENCODER_DISCONTINUITY_ROTATIONS = 0.5
