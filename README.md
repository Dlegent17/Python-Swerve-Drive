# Python Swerve Drive

RobotPy simulation project for a four-module swerve drivetrain targeting the 2027 Systemcore. All four modules respond to teleop in simulation. Driving is robot-relative.

## Driving all four modules

Enable **Teleoperated** in the simulated Driver Station with a controller on joystick port 0. **Keyboard 0** is assigned by the saved layout.

| Action | Xbox | Keyboard |
|---|---|---|
| Forward / back | Left stick | W / S |
| Strafe left / right | Left stick | A / D |
| Turn left / right | Right stick | E / R |
| Manual front-left mode | Hold A | Hold M |

Watch the `Swerve` table in NetworkTables for each module's measured speed and angle. A wheel can show a negative speed with its angle turned 180 degrees, because optimization reverses a wheel instead of turning it around. Full right stick requests `MAX_ROTATION_RAD_PER_S` from `config/driver.py`. Wheel speeds are limited together to 4 m/s.

## Testing the front-left module

Hold Xbox **A** (or **M** on the keyboard) for every step in this section. The other three modules stay stopped.

1. Run the simulator from the project directory using the command below. Select **Teleoperated** and **Enable** in the simulated Driver Station.
2. The saved simulator layout assigns **Keyboard 0** to joystick port 0. Use **W/S** for forward/reverse and **A/D** for counterclockwise/clockwise steering. To use a physical Xbox controller, assign it to joystick port 0 and use the left stick. Inputs within 5% of center on left Y and 15% on left X are treated as zero. The larger horizontal deadband filters steering drift.
   Under `Steer`, compare `Raw Stick X` (positive right) and `Steering Input` (positive left after the deadband). The filtered value should read zero at rest. `Drive/Joystick Input` displays forward/reverse only.
3. Watch `Drive/Measured Velocity (m/s)` in NetworkTables. Drive input requests a fraction of the supply voltage. Positive and negative input should give positive and negative measured speed.
4. Watch `Steer/Target Angle (deg)`, `Steer/Measured Angle (deg)` and `Steer/Angle Error (deg)`. Full sideways input changes the target by 90 degrees per second. When you release horizontal steering within 12 degrees of 0, 90, -90 or 180 degrees, the target snaps to that heading. Hold the stick to turn through it. Other angles stay where you release the stick. The absolute encoder wraps at half a turn, so use the wrapped error to compare angles near 180 degrees.
5. Disable the robot or disconnect the controller. Drive requests zero, steering goes neutral and the target displays NaN. On enable or reconnection the target starts at the measured angle.

The wheel speed reference uses the project's educational 4 m/s maximum. The drive physics use the 8.14 rotor-to-wheel ratio. Hardware settings and dimensions are unverified. Chassis motion and field-relative control are future milestones.

In manual mode, `Drive/Desired Velocity (m/s)` shows the requested speed, while the requested direction and compensated speed display NaN. All three display NaN during four-wheel driving. Open-loop motor output divides the speed reference by `DRIVE_FULL_OUTPUT_SPEED_MPS`, the unloaded wheel speed at full output in simulation (4.84 m/s). Actual speed can differ from the reference.

## Environment and simulation

`pyproject.toml` pins RobotPy 2027.1.0b1 and Phoenix 6 27.0.0b1. These are preview releases. The project uses a local `.venv` with Python 3.15.2, separate from the Python 3.14 installation with 2026 packages.

From the project directory, recreate the environment if needed:

```powershell
& 'C:\Users\thedm\AppData\Local\Python\pythoncore-3.15-64\python.exe' -m venv .venv
& '.\.venv\Scripts\python.exe' -m pip install 'robotpy==2027.1.0b1' 'phoenix6==27.0.0b1'
```

Run local simulation with:

```powershell
& '.\.venv\Scripts\python.exe' -m robotpy sim
```

The RobotPy CLI also offers `sim --nogui` for a startup check. See [the progress notes](docs/PROGRESS.md) for the controller and feedback checks. Run the tests with `& '.\.venv\Scripts\python.exe' -m unittest discover -s tests -v`.

## Project layout

- `robot.py` reads the controller, handles mode changes and publishes feedback.
- `subsystems/swerve/drivetrain.py` owns the four modules and shared gyro.
- `subsystems/swerve/swerve_kinematics.py` computes the wheel targets.
- `docs/guides/` contains the team learning guides.
- `subsystems/swerve/swerve_module.py` configures the modules and sends drive and steering requests.
- `simulation/module_sim.py` advances one module's `simulation/drive_sim.py` and `simulation/steer_sim.py` physics models.
- `config/` holds settings: `can_ids.py` for every device ID, `swerve.py` for the drivetrain, `driver.py` for controller input and `timing.py` for the loop period.
- `hardware/phoenix.py` holds Phoenix helpers shared by every subsystem. Create device configurations with its `new_*_config()` functions.
- `simgui-ds.json` stores the keyboard layout.
- `tests/` covers configuration, commands, failures and a front-left simulation with changing controller input.
- [Roadmap](docs/ROADMAP.md) and [progress notes](docs/PROGRESS.md) track the remaining milestones.
