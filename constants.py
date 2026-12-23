"""Unverified educational settings for simulation, not robot specifications."""

from dataclasses import dataclass

# Device IDs, offsets, directions, and current limits below are placeholders.
# An empty CAN bus name selects the default Phoenix bus in simulation.
SIM_CAN_BUS_NAME = ""
SIM_PIGEON_CAN_ID = 1
STEER_KP = 24.0
STEER_RATE_TURNS_PER_SEC = 0.25

# Simulated center-to-center distances between steering axes.
# Verify these separately from the outer frame dimensions.
TEST_WHEELBASE_M = 0.527  # Front to back
TEST_TRACK_WIDTH_M = 0.527  # Left to right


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
STEER_GEAR_RATIO = 12.0
STEER_INERTIA_KG_M2 = 0.01
MAX_DRIVE_SPEED_MPS = 4.0
DRIVE_SUPPLY_CURRENT_LIMIT_A = 40.0
DRIVE_STATOR_CURRENT_LIMIT_A = 60.0
STEER_SUPPLY_CURRENT_LIMIT_A = 20.0
STEER_STATOR_CURRENT_LIMIT_A = 40.0
ENCODER_DISCONTINUITY_ROTATIONS = 0.5

# Live controller input is read in robot.py on every teleop cycle.
JOYSTICK_DEADBAND = 0.05  # Left Y (drive)
STEER_DEADBAND = 0.15  # Left X drifted about 11.4% at rest during simulation.
# Snap near forward, left, backward and right. The wider exit band filters stick jitter.
CARDINAL_SNAP_DEG = 12.0
CARDINAL_RELEASE_DEG = 16.0
# Example gains for the educational P/D calculations.
DRIVE_KP = 0.2
DRIVE_KD = 0.01
LOOP_PERIOD_S = 0.02
