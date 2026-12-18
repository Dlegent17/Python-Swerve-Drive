# Python Swerve Drive

RobotPy project for developing a modular FRC swerve drivetrain **in simulation** for the 2027 Systemcore. The drivetrain devices are configured in simulation, but motion is not implemented. See [ROADMAP.md](docs/ROADMAP.md) for the staged plan and [PROGRESS.md](docs/PROGRESS.md) for current findings.

## Current behavior

In simulated teleop, the left stick on controller port 0 commands only the front-left drive motor (CAN ID 11). Forward is positive. The center 5% of stick travel requests zero. Disconnecting the controller, leaving teleop or disabling the robot clears the request.

The drive runs open loop. For example, a 50% request asks for half the available voltage before controller limits. The printed speed reference, error and P/D terms are for comparison only. Phoenix reports wheel rotations per second with the 8.14 gear ratio already applied. The code multiplies by wheel circumference to report m/s.

**How to check it:** Enable teleop in the simulator and move the stick forward, release it and pull back. Look for positive, zero and negative requests. Wheel speed can stay at zero until a motor model updates the simulated rotor. An unavailable reading is marked separately. Steering and chassis motion are still open.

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

The RobotPy CLI also offers `sim --nogui` for a startup check. See [the progress notes](docs/PROGRESS.md) for the controller and feedback checks. Run the tests with `& '.\.venv\Scripts\python.exe' -m unittest discover -s tests -v`.

## Project layout

- `robot.py`: controller input, mode transitions and educational P/D calculations.
- `constants.py`: named settings, units and four module configurations; hardware settings remain unverified.
- `swerve_module.py`: device configuration, drive requests and wheel feedback.
- `tests/test_drivetrain.py`: checks configuration, input, stop behavior, failures and speed conversion.
- `pyproject.toml`: RobotPy and Phoenix 6 dependency declaration.
- `simgui-ds.json`: keyboard controls for the simulation driver station.
- `docs/PROGRESS.md` and `docs/ROADMAP.md`: current findings and prioritized milestones.
- `AGENTS.md`: project-specific collaboration and engineering instructions.
- `README.md`: setup and project overview.

Next, connect the existing front-left motor to a separate physics model so its applied voltage produces changing rotor feedback. Verify this one wheel before adding steering or coordinating all four.
