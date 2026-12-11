"""Educational simulation values; none are verified robot hardware settings."""

SAMPLE_DRIVE_MOTOR_CAN_ID = 6
SAMPLE_JOYSTICK_Y = 0.2
SAMPLE_ROTOR_VELOCITY_RPS = 65.12

# Temporary module order. Each CAN ID tuple uses these same indexes.
MODULE_ORDER = ("back_left", "back_right", "front_left", "front_right")

# Fill these with verified module CAN IDs before constructing modules.
DRIVE_MOTOR_CAN_IDS = (3,5,7,9)
STEER_MOTOR_CAN_IDS = (4,6,8,10)

DRIVE_GEAR_RATIO = 8.14
WHEEL_DIAMETER_M = 0.1016
MAX_DRIVE_SPEED_MPS = 4.0
JOYSTICK_DEADBAND = 0.05

DRIVE_KP = 0.2
DRIVE_KD = 0.01
LOOP_PERIOD_S = 0.02
