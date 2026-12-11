import wpilib
import math
from phoenix6.hardware import TalonFX

class MyRobot(wpilib.TimedRobot):
    def robotInit(self):
        self.controller = wpilib.XboxController(0)
        self.drive_motor = TalonFX(6)
        print("Robot initialized successfully!")

    def teleopInit(self):
        self.previous_error = None
        print("Teleop Start")

    def disabledInit(self):
        print("Robot Disabled")

    def calculate_wheel_velocity(self, rotor_velocity, gear_ratio, diameter):
        wheel_velocity = (rotor_velocity/gear_ratio) * diameter * math.pi
        return wheel_velocity

    def calculate_velocity_error(self, desired_velocity, measured_velocity):
        velocity_error = desired_velocity - measured_velocity
        return velocity_error

    def calculate_proportional_output(self, velocity_error, kp):
        proportional_output = kp*velocity_error
        return proportional_output
    def calculate_derivative_output(self, current_error, previous_error, kd, dt):
        if previous_error is None:
            return 0.0
        derivative_output = (current_error-previous_error)/dt * kd
        return derivative_output

    def apply_deadband(self, y_pos,deadband):
        if abs(y_pos) > deadband:
            return y_pos
        return 0

    def calculate_drive_speed(self,joystick, max_speed):
        max_speed = joystick * max_speed
        return max_speed

    def teleopPeriodic(self):
        #Constants
        joystick_y = 0.2
        rotor_velocity = 65.12
        gear_ratio = 8.14
        wheel_diameter = 0.1016
        deadband = 0.05
        kp = 0.2
        kd = 0.01
        dt = 0.02

        #Calling Methods
        filtered_joystick = self.apply_deadband(joystick_y,deadband)
        speed = self.calculate_drive_speed(filtered_joystick, 4)
        wheel_speed = self.calculate_wheel_velocity(rotor_velocity, gear_ratio, wheel_diameter)
        velocity_error = self.calculate_velocity_error(speed, wheel_speed)
        proportional_output = self.calculate_proportional_output(velocity_error,kp)
        derivative_output = self.calculate_derivative_output(velocity_error,self.previous_error,kd,dt)

        self.previous_error = velocity_error
        
        # Printing Method Outputs
        print(f"Desired velocity: {speed} m/s")
        print(f"Wheel Velocity: {wheel_speed} m/s")
        print(f"Velocity Error: {velocity_error} m/s")
        print(f"Porportional Output: {proportional_output}")
        print(f"Derivative Output {derivative_output}")
        