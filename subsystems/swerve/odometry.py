"""Estimate the robot's field position from its gyro and wheel distances."""

from wpimath import Pose2d, SwerveDrive4Odometry

from .swerve_kinematics import SWERVE_KINEMATICS


class SwerveOdometry:
    def __init__(self, drivetrain) -> None:
        self.drivetrain = drivetrain
        self.pose = Pose2d()
        # Created on the first valid reading, because WPILib needs a starting measurement.
        self._odometry: SwerveDrive4Odometry | None = None

    def update(self) -> Pose2d:
        """Call once per cycle. Keeps the last position if any reading is missing."""
        measurements = self._read_measurements()
        if measurements is None:
            return self.pose

        heading, positions = measurements
        if self._odometry is None:
            self._odometry = SwerveDrive4Odometry(SWERVE_KINEMATICS, heading, positions, self.pose)
        self.pose = self._odometry.update(heading, positions)
        return self.pose

    def reset(self, pose: Pose2d) -> None:
        """Set the current position. Also call this after zeroing the gyro."""
        self.pose = pose
        # The next valid update starts again from this position.
        self._odometry = None

    def _read_measurements(self):
        """Return the heading and four wheel positions, or None if any are missing."""
        heading = self.drivetrain.get_heading()
        if heading is None:
            return None

        positions = []
        for module in self.drivetrain.modules:
            position = module.get_position()
            if position is None:
                return None
            positions.append(position)
        return heading, tuple(positions)
