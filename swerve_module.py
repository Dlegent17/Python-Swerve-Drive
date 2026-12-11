"""Module motor construction; drive and steering control are not implemented."""

import constants
from phoenix6 import CANBus
from phoenix6.hardware import TalonFX


class SwerveModule:
    def __init__(self, module_number: int, can_bus: CANBus):
        if not 0 <= module_number < len(constants.MODULE_ORDER):
            raise ValueError("module_number must identify a configured module")

        drive_motor_id = constants.DRIVE_MOTOR_CAN_IDS[module_number]
        steer_motor_id = constants.STEER_MOTOR_CAN_IDS[module_number]
        if drive_motor_id is None or steer_motor_id is None:
            raise ValueError(f"CAN IDs for module {module_number} are not configured")

        self.module_number = module_number
        self.module_name = constants.MODULE_ORDER[module_number]
        self.drive_motor = TalonFX(drive_motor_id, can_bus)
        self.steer_motor = TalonFX(steer_motor_id, can_bus)
