"""Physics for all four modules, the robot's position and its gyro."""

import math

from wpimath import Pose2d, Rotation2d, SwerveModuleVelocity

from hardware.phoenix import check_status
from simulation.module_sim import ModuleSim
from subsystems.swerve.swerve_kinematics import SWERVE_KINEMATICS


class DrivetrainSim:
    def __init__(self, drivetrain) -> None:
        self.module_sims = [
            ModuleSim(drivetrain.front_left),
            ModuleSim(drivetrain.front_right),
            ModuleSim(drivetrain.back_left),
            ModuleSim(drivetrain.back_right),
        ]
        self.gyro_state = drivetrain.gyro.sim_state
        self.modules = drivetrain.modules
        self.pose = Pose2d()

    def update(self, dt_s: float) -> None:
        for module_sim in self.module_sims:
            module_sim.update(dt_s)
        velocity = self.get_chassis_velocity()
        if velocity is None:
            return
        movement = velocity.to_twist2d(dt_s).exp()
        self.pose = self.pose + movement
        turn_deg = math.degrees(velocity.omega * dt_s)
        check_status(self.gyro_state.add_yaw(turn_deg), "Turn simulated gyro")

    def get_chassis_velocity(self):
        velocity = []
        for module in self.modules:
            speed = module.get_drive_velocity_mps()
            angle = module.get_steer_angle_turns()

            if speed is None or angle is None:
                return None
            velocity.append(SwerveModuleVelocity(speed, Rotation2d.from_rotations(angle)))
        return SWERVE_KINEMATICS.to_chassis_velocities(velocity)
