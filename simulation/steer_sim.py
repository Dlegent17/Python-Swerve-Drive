import math

from phoenix6.sim import TalonFXSimState
from wpilib.simulation import DCMotorSim
from wpimath import DCMotor, Models

from config import constants
from subsystems.swerve.swerve_module import _check_status


class SteerMotorSim:
    def __init__(self, steer_motor, encoder) -> None:
        self.motor_state = steer_motor.sim_state
        self.encoder_state = encoder.sim_state

        # Configure the simulated steering motor
        _check_status(
            self.motor_state.set_motor_type(
                TalonFXSimState.MotorType.KRAKEN_X44
            ),
            "Set simulated steering motor type",
        )

        # Create the motor physics model
        gearbox = DCMotor.kraken_x44_foc(1)

        plant = Models.single_jointed_arm_from_physical_constants(
            gearbox,
            constants.STEER_INERTIA_KG_M2,
            constants.STEER_GEAR_RATIO,
        )

        self.motor_sim = DCMotorSim(plant, gearbox)

    def update(self, dt_s: float) -> None:
        # Supply simulated battery power to both devices
        _check_status(
            self.motor_state.set_supply_voltage(12.0),
            "Set steering motor supply voltage",
        )

        _check_status(
            self.encoder_state.set_supply_voltage(12.0),
            "Set CANcoder supply voltage",
        )

        # Send the applied motor voltage into the physics model
        self.motor_sim.set_input_voltage(
            self.motor_state.motor_voltage
        )

        # Advance the physics simulation
        self.motor_sim.update(dt_s)

        # Retrieve module position and velocity
        module_turns = self.motor_sim.get_angular_position_rotations()

        module_rps = (
            self.motor_sim.get_angular_velocity()
            / (2 * math.pi)
        )

        # Convert module measurements into rotor measurements
        rotor_turns = module_turns * constants.STEER_GEAR_RATIO
        rotor_rps = module_rps * constants.STEER_GEAR_RATIO

        # Send simulated feedback to the TalonFX
        _check_status(
            self.motor_state.set_raw_rotor_position(rotor_turns),
            "Set steering rotor position",
        )

        _check_status(
            self.motor_state.set_rotor_velocity(rotor_rps),
            "Set steering rotor velocity",
        )

        # Send simulated feedback to the CANcoder
        _check_status(
            self.encoder_state.set_raw_position(module_turns),
            "Set CANcoder position",
        )

        _check_status(
            self.encoder_state.set_velocity(module_rps),
            "Set CANcoder velocity",
        )