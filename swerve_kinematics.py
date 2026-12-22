from wpimath import ChassisVelocities, SwerveDrive4Kinematics
import constants

SWERVE_KINEMATICS = SwerveDrive4Kinematics(*constants.SWERVE_MODULE_LOCATIONS)

def calculate_module_velocities(
    vx_mps: float,
    vy_mps: float,
    omega_rad_per_s: float,
):
    chassis_velocity = ChassisVelocities(vx_mps, vy_mps, omega_rad_per_s)
    return SWERVE_KINEMATICS.to_swerve_module_velocities(chassis_velocity)