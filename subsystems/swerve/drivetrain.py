"""Four swerve modules and their shared gyro."""

from phoenix6 import CANBus, configs, hardware

from config import can_ids
from config import swerve as swerve_config
from hardware.phoenix import check_status
from .swerve_module import SwerveModule


class Drivetrain:
    def __init__(self) -> None:
        self.can_bus = CANBus(can_ids.SIM_CAN_BUS_NAME)
        self.gyro = hardware.Pigeon2(can_ids.PIGEON, self.can_bus)
        self.front_left = SwerveModule(swerve_config.FRONT_LEFT, self.can_bus)
        self.front_right = SwerveModule(swerve_config.FRONT_RIGHT, self.can_bus)
        self.back_left = SwerveModule(swerve_config.BACK_LEFT, self.can_bus)
        self.back_right = SwerveModule(swerve_config.BACK_RIGHT, self.can_bus)
        check_status(self.gyro.configurator.apply(configs.Pigeon2Configuration()), "Configure gyro")
        self.zero_heading()

    def zero_heading(self) -> None:
        check_status(self.gyro.set_yaw(0.0), "Zero gyro heading")  # Degrees.
