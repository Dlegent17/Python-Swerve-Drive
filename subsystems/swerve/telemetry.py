import math

import ntcore
import telemetry
import wpilib
from wpimath import Pose2d


class SwerveTelemetry:
    def __init__(self, drivetrain) -> None:
        table = ntcore.NetworkTableInstance.get_default().get_table("Swerve")
        self.modules = [
            drivetrain.front_left,
            drivetrain.front_right,
            drivetrain.back_left,
            drivetrain.back_right,
        ]
        self.speed_pubs = []
        self.angle_pubs = []
        self.target_speed_pubs = []
        self.target_angle_pubs = []

        for name in ["Front Left", "Front Right", "Back Left", "Back Right"]:
            self.speed_pubs.append(table.get_double_topic(f"{name} Speed (m/s)").publish())
            self.angle_pubs.append(table.get_double_topic(f"{name} Angle (deg)").publish())
            self.target_speed_pubs.append(table.get_double_topic(f"{name} Target Speed (m/s)").publish())
            self.target_angle_pubs.append(table.get_double_topic(f"{name} Target Angle (deg)").publish())

        self.field = wpilib.Field2d()

    def update(self) -> None:
        for module, speed_pub, angle_pub, target_speed_pub, target_angle_pub in zip(
            self.modules,
            self.speed_pubs,
            self.angle_pubs,
            self.target_speed_pubs,
            self.target_angle_pubs,
        ):
            speed = module.get_drive_velocity_mps()
            if speed is None:
                speed = math.nan
            speed_pub.set(speed)

            angle = module.get_steer_angle_turns()
            if angle is None:
                angle = math.nan
            angle_pub.set(angle * 360)

            # The target is None when the module is stopped or in manual mode.
            target = module.last_target
            if target is None:
                target_speed_pub.set(math.nan)
                target_angle_pub.set(math.nan)
            else:
                target_speed_pub.set(target.velocity)
                target_angle_pub.set(target.angle.degrees())

    def update_field(self, pose: Pose2d) -> None:
        """Show the robot at this position on the field display."""
        self.field.set_robot_pose(pose)
        # Setting the pose only stores it. Logging sends it to the display.
        telemetry.log("Field", self.field)
