"""Physics for a single simulated swerve module."""

from simulation.drive_sim import DriveMotorSim
from simulation.steer_sim import SteerMotorSim


class ModuleSim:
    def __init__(self, module):
        self.drive = DriveMotorSim(module.drive_motor)
        self.steer = SteerMotorSim(module.steer_motor, module.encoder)

    def update(self, dt_s: float) -> None:
        self.drive.update(dt_s)
        self.steer.update(dt_s)
