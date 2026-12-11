# Python Swerve Drive

RobotPy 2026 project for developing a modular FRC swerve drivetrain **in simulation**. The current code is an educational velocity calculation, not a functioning drivetrain. See [ROADMAP.md](docs/ROADMAP.md) for the staged plan and [PROGRESS.md](docs/PROGRESS.md) for current findings.

## Current behavior

`robot.py` creates an Xbox controller and a TalonFX, but uses fixed joystick and rotor velocity numbers in `teleopPeriodic`. It converts rotor rotations per second to wheel meters per second, computes velocity error and P/D terms, and prints results. It does not read controller or motor feedback, apply motor output, or model changing motion. Steering and swerve kinematics have not been implemented.

The current CAN ID, gear ratio, wheel diameter, maximum speed, and control gains are educational or **unverified** for the intended Kraken drivetrain.

## Environment and simulation

`pyproject.toml` selects RobotPy 2026.2.2 and lists `phoenix6` as a dependency. The verified local Python 3.14.10 installation has RobotPy 2026.2.2 and Phoenix 6 26.3.1. In the current shell, `python` selects Python 3.15 without those packages, and the `py` launcher is unavailable.

From the project directory, use the verified interpreter explicitly:

```powershell
$robotPython = 'C:\Users\thedm\AppData\Local\Python\pythoncore-3.14-64\python.exe'
& $robotPython -m robotpy sim
```

For a fresh Python 3.14 environment, install the versions currently verified here before running simulation:

```powershell
& $robotPython -m pip install robotpy==2026.2.2 phoenix6==26.3.1
```

The RobotPy CLI also offers `sim --nogui`. Starting the simulator is not evidence of drivetrain motion yet: the current code only prints calculations with fixed inputs. No dynamic drivetrain simulation result is verified.

## Project layout

- `robot.py`: robot lifecycle and current educational calculations.
- `pyproject.toml`: RobotPy and Phoenix 6 dependency declaration.
- `simgui-ds.json`: keyboard controls for the simulation driver station.
- `docs/PROGRESS.md` and `docs/ROADMAP.md`: current findings and prioritized milestones.
- `AGENTS.md`: project-specific collaboration and engineering instructions.
- `README.md`: setup and project overview.

The proposed future layout adds `constants.py`, `swerve_module.py`, and `drivetrain.py` incrementally. Simulation-specific behavior should have a clear boundary. The first development milestone is one drive component that responds to simulated controller input and produces changing velocity feedback, using Phoenix 6 TalonFX simulation state and WPILib `DCMotorSim` if the proposed approach is accepted. Four-module coordination and kinematics follow after that behavior is verified.
