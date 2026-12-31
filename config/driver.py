"""Driver input settings. Live controller input is read in robot.py every teleop cycle."""

JOYSTICK_DEADBAND = 0.05  # Left Y (drive)
STEER_DEADBAND = 0.15  # Left X drifted about 11.4% at rest during simulation.
STEER_RATE_TURNS_PER_SEC = 0.25  # Manual steering at full stick

# Snap near forward, left, backward and right. The wider exit band filters stick jitter.
CARDINAL_SNAP_DEG = 12.0
CARDINAL_RELEASE_DEG = 16.0

ROTATION_DEADBAND = 0.15  # Right X
MAX_ROTATION_RAD_PER_S = 6.0  # Full right stick
