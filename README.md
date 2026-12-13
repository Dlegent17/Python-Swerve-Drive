# Python Swerve Drive

RobotPy project for developing a modular FRC swerve drivetrain **in simulation** for the 2027 Systemcore. The drivetrain devices are configured in simulation, but motion is not implemented. See [ROADMAP.md](docs/ROADMAP.md) for the staged plan and [PROGRESS.md](docs/PROGRESS.md) for current findings.

## Current behavior

In simulation, `robot.py` creates an Xbox controller and a drivetrain with four independently configured modules and a gyro. `teleop_periodic` still uses fixed joystick and rotor velocity numbers: it converts rotor rotations per second to wheel meters per second, computes velocity error and P/D terms, and prints results. It does not read controller or motor feedback, apply motor output, or model changing motion. Steering and swerve kinematics have not been implemented. Startup is restricted to simulation.

The CAN IDs, encoder offsets and directions, current limits, gear ratio, wheel diameter, maximum speed, and control gains are educational or **unverified** for the intended drivetrain.

## Environment and simulation

`pyproject.toml` pins RobotPy 2027.0.0a8 and Phoenix 6 26.70.0a2. These are preview releases. The project uses a local `.venv` with Python 3.15.2, separate from the Python 3.14 installation with 2026 packages.

From the project directory, recreate the environment if needed:

```powershell
& 'C:\Users\thedm\AppData\Local\Python\pythoncore-3.15-64\python.exe' -m venv .venv
& '.\.venv\Scripts\python.exe' -m pip install 'robotpy==2027.0.0a8' 'phoenix6==26.70.0a2'
```

Run local simulation with:

```powershell
& '.\.venv\Scripts\python.exe' -m robotpy sim
```

The RobotPy CLI also offers `sim --nogui`. The robot started in disabled mode with simulated HAL, a Phoenix CAN bus, and the four-module drivetrain. Teleop control and dynamic drivetrain motion have not been verified. Run the configuration and conversion checks with `& '.\.venv\Scripts\python.exe' -m unittest discover -s tests -v`.

## Project layout

- `robot.py`: robot lifecycle and current educational calculations.
- `constants.py`: named sample values, units, and four module configurations; hardware settings remain unverified.
- `swerve_module.py`: the drivetrain and independently configured motor/encoder modules; control and simulation physics remain open.
- `tests/test_drivetrain.py`: checks configuration wiring, failure handling, and velocity conversion.
- `pyproject.toml`: RobotPy and Phoenix 6 dependency declaration.
- `simgui-ds.json`: keyboard controls for the simulation driver station.
- `docs/PROGRESS.md` and `docs/ROADMAP.md`: current findings and prioritized milestones.
- `AGENTS.md`: project-specific collaboration and engineering instructions.
- `README.md`: setup and project overview.

The first development milestone is one drive component that responds to simulated controller input and produces changing velocity feedback, using Phoenix 6 TalonFX simulation state and WPILib `DCMotorSim` if that approach is accepted. Keep physics-specific behavior separate from the drivetrain classes. Four-module coordination and kinematics follow after that behavior is verified.
