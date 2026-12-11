# Python Swerve Drive

RobotPy project for developing a modular FRC swerve drivetrain **in simulation** for the 2027 Systemcore. The current code is an educational velocity calculation, not a functioning drivetrain. See [ROADMAP.md](docs/ROADMAP.md) for the staged plan and [PROGRESS.md](docs/PROGRESS.md) for current findings.

## Current behavior

`robot.py` creates an Xbox controller and a TalonFX, but uses fixed joystick and rotor velocity numbers in `teleop_periodic`. It converts rotor rotations per second to wheel meters per second, computes velocity error and P/D terms, and prints results. It does not read controller or motor feedback, apply motor output, or model changing motion. Steering and swerve kinematics have not been implemented.

The current CAN ID, gear ratio, wheel diameter, maximum speed, and control gains are educational or **unverified** for the intended Kraken drivetrain.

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

The RobotPy CLI also offers `sim --nogui`. The 2027 packages passed `pip check`, and the robot started in disabled mode with simulated HAL and a Phoenix CAN bus. Teleop control and dynamic drivetrain motion have not been verified.

## Project layout

- `robot.py`: robot lifecycle and current educational calculations.
- `constants.py`: named educational sample values and four unset drive/steer CAN ID slots; hardware settings remain unverified.
- `swerve_module.py`: looks up a module's drive/steer CAN IDs and constructs its TalonFX objects on the supplied CAN bus once IDs are configured; control behavior remains open.
- `pyproject.toml`: RobotPy and Phoenix 6 dependency declaration.
- `simgui-ds.json`: keyboard controls for the simulation driver station.
- `docs/PROGRESS.md` and `docs/ROADMAP.md`: current findings and prioritized milestones.
- `AGENTS.md`: project-specific collaboration and engineering instructions.
- `README.md`: setup and project overview.

The proposed future layout adds `drivetrain.py` when module and coordination responsibilities are agreed upon. Simulation-specific behavior should have a clear boundary. The first development milestone is one drive component that responds to simulated controller input and produces changing velocity feedback, using Phoenix 6 TalonFX simulation state and WPILib `DCMotorSim` if the proposed approach is accepted. Four-module coordination and kinematics follow after that behavior is verified.
