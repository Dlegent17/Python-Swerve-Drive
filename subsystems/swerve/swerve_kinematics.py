"""Robot-relative swerve targets in front-left, front-right, back-left, back-right order."""

from wpimath import ChassisVelocities, SwerveDrive4Kinematics, Translation2d

from config import swerve as swerve_config


def build_kinematics(wheelbase_m: float, track_width_m: float) -> SwerveDrive4Kinematics:
    """Locate the steering axes relative to the robot center. X is forward and Y is left."""
    x = wheelbase_m / 2
    y = track_width_m / 2
    return SwerveDrive4Kinematics(
        Translation2d(x, y),    # Front left
        Translation2d(x, -y),   # Front right
        Translation2d(-x, y),   # Back left
        Translation2d(-x, -y),  # Back right
    )


SWERVE_KINEMATICS = build_kinematics(swerve_config.TEST_WHEELBASE_M, swerve_config.TEST_TRACK_WIDTH_M)


def calculate_module_velocities(
    vx_mps: float,
    vy_mps: float,
    omega_rad_per_s: float,
):
    """Convert forward, left and counterclockwise motion to unscaled wheel speeds and angles.

    At rest WPILib returns zero speeds and retains the previous wheel headings.
    """
    chassis_velocity = ChassisVelocities(vx_mps, vy_mps, omega_rad_per_s)
    return SWERVE_KINEMATICS.to_swerve_module_velocities(chassis_velocity)
