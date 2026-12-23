"""Four swerve modules and their shared gyro."""

from phoenix6 import CANBus, configs, hardware

from config import constants
from .swerve_module import SwerveModule, _check_status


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
