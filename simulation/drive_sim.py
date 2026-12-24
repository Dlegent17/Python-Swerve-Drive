import math

from phoenix6.sim import TalonFXSimState
from wpilib.simulation import DCMotorSim
from wpimath import DCMotor, Models

from config import swerve as swerve_config
from hardware.phoenix import check_status


class DriveMotorSim:
    def __init__(self, drive_motor) -> None:
        self.sim_state = drive_motor.sim_state

        check_status(
            self.sim_state.set_motor_type(
                TalonFXSimState.MotorType.KRAKEN_X44
            ),
            "Set simulated motor type",
        )

        gearbox = DCMotor.kraken_x44_foc(1)
        inertia = 0.025  # Placeholder inertia in kg·m²

        plant = Models.angular_position_from_physical_constants(
            gearbox,
            inertia,
            swerve_config.DRIVE_GEAR_RATIO
        )

        self.motor_sim = DCMotorSim(plant, gearbox)

    def update(self, dt_s: float) -> None:
        check_status(
            self.sim_state.set_supply_voltage(12.0),
            "Set supply voltage",
        )

        # Send the applied motor voltage into the physics model
        self.motor_sim.set_input_voltage(
            self.sim_state.motor_voltage
        )

        # Advance the physics simulation
        self.motor_sim.update(dt_s)

        # Retrieve wheel position and velocity
        wheel_turns = self.motor_sim.get_angular_position_rotations()

        wheel_rps = (
            self.motor_sim.get_angular_velocity()
            / (2 * math.pi)
        )

        # Convert wheel measurements into rotor measurements
        rotor_turns = wheel_turns * swerve_config.DRIVE_GEAR_RATIO
        rotor_rps = wheel_rps * swerve_config.DRIVE_GEAR_RATIO

        # Send simulated encoder feedback back to the TalonFX
        check_status(
            self.sim_state.set_raw_rotor_position(rotor_turns),
            "Set rotor position",
        )

        check_status(
            self.sim_state.set_rotor_velocity(rotor_rps),
            "Set rotor velocity",
        )