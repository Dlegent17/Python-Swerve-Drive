import ntcore
import math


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
        
        for name in ["Front Left", "Front Right", "Back Left", "Back Right"]:
            self.speed_pubs.append(table.get_double_topic(f"{name} Speed (m/s)").publish())
            self.angle_pubs.append(table.get_double_topic(f"{name} Angle (deg)").publish())
            
    def update(self) -> None:
        for module, speed_pub, angle_pub in zip(self.modules, self.speed_pubs, self.angle_pubs):
            speed = module.get_drive_velocity_mps()
            if speed is None:                        
                speed = math.nan
            speed_pub.set(speed)            
            
            angle = module.get_steer_angle_turns()
            if angle is None:
                angle = math.nan
            angle_pub.set(angle * 360)