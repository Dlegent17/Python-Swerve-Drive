# Python Swerve Drive

RobotPy simulation project for a four-module swerve drivetrain targeting the 2027 Systemcore. All four modules are configured. The front-left module has working drive and steering physics.

## Testing the front-left module

1. Run the simulator from the project directory using the command below. Select **Teleoperated** and **Enable** in the simulated Driver Station.
2. The saved simulator layout assigns **Keyboard 0** to joystick port 0. Use **W/S** for forward/reverse and **A/D** for counterclockwise/clockwise steering. To use a physical Xbox controller, assign it to joystick port 0 and use the left stick. The center 5% of each axis is a deadband.
3. Watch `Drive/Measured Velocity (m/s)` in NetworkTables. Drive input requests a fraction of the supply voltage. Positive and negative input should give positive and negative measured speed.
4. Watch `Steer/Target Angle (deg)`, `Steer/Measured Angle (deg)` and `Steer/Angle Error (deg)`. Full sideways input changes the target by 90 degrees per second. Centering the stick holds the target while the CANcoder catches up. The absolute encoder wraps at half a turn, so use the wrapped error to compare angles near 180 degrees.
5. Disable the robot or disconnect the controller. Drive requests zero, steering goes neutral and the target displays NaN. On enable or reconnection the target starts at the measured angle.

The wheel speed reference uses the project's educational 4 m/s maximum. The drive physics use the 8.14 rotor-to-wheel ratio. Hardware settings and dimensions are unverified. Chassis motion and coordinated control are future milestones.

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

- `robot.py` reads the controller, handles mode changes and publishes feedback.
- `swerve_module.py` configures the modules and sends drive and steering requests.
- `module_sim.py` advances one module's `drive_sim.py` and `steer_sim.py` physics models.
- `constants.py` holds settings and device IDs. `simgui-ds.json` stores the keyboard layout.
- `tests/` covers configuration, commands, failures and a front-left simulation with changing controller input.
- [Roadmap](docs/ROADMAP.md) and [progress notes](docs/PROGRESS.md) track the remaining milestones.
