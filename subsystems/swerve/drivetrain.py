"""Four swerve modules and their shared gyro."""

from phoenix6 import CANBus, configs, hardware
from wpimath import Rotation2d, SwerveDrive4Kinematics

from config import can_ids
from config import swerve as swerve_config
from hardware.phoenix import check_status
from .swerve_kinematics import calculate_module_velocities
from .swerve_module import SwerveModule


class Drivetrain:
    def __init__(self) -> None:
        self.can_bus = CANBus(can_ids.SIM_CAN_BUS_NAME)
        self.gyro = hardware.Pigeon2(can_ids.PIGEON, self.can_bus)
        self.front_left = SwerveModule(swerve_config.FRONT_LEFT, self.can_bus)
        self.front_right = SwerveModule(swerve_config.FRONT_RIGHT, self.can_bus)
        self.back_left = SwerveModule(swerve_config.BACK_LEFT, self.can_bus)
        self.back_right = SwerveModule(swerve_config.BACK_RIGHT, self.can_bus)
        self.modules = (self.front_left, self.front_right, self.back_left, self.back_right)
        check_status(self.gyro.configurator.apply(configs.Pigeon2Configuration()), "Configure gyro")
        self.zero_heading()

    def zero_heading(self) -> None:
        check_status(self.gyro.set_yaw(0.0), "Zero gyro heading")  # Degrees.

    def get_heading(self) -> Rotation2d | None:
        """Return the gyro heading, counterclockwise positive, or None without valid feedback."""
        yaw = self.gyro.get_yaw()
        return Rotation2d.from_degrees(yaw.value) if yaw.status.is_ok() else None

    def drive(self, vx_mps: float, vy_mps: float, omega_rad_per_s: float) -> None:
        """Command robot-relative motion. Forward, left and counterclockwise are positive."""
        targets = calculate_module_velocities(vx_mps, vy_mps, omega_rad_per_s)
        # Scale all four together so the wheels keep their speed ratios.
        targets = SwerveDrive4Kinematics.desaturate_wheel_velocities(targets, swerve_config.MAX_DRIVE_SPEED_MPS)
        try:
            for module, target in zip(self.modules, targets):
                if module.set_desired_state(target) is None:
                    # No valid steering angle, so stop the whole robot.
                    self.stop()
                    return
        except RuntimeError:
            self.stop()
            raise

    def stop(self) -> None:
        """Stop all four modules, even if one of them fails."""
        first_error = None
        for module in self.modules:
            try:
                module.stop()
            except RuntimeError as error:
                if first_error is None:
                    first_error = error
        if first_error is not None:
            raise first_error
