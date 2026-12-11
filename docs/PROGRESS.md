# Progress

Updated: December 10, 2026

## Current state

- `robot.py` contains one `TimedRobot` class, an Xbox controller and one `TalonFX` object. `teleopPeriodic` uses fixed joystick and rotor velocity values to calculate desired wheel speed, measured wheel speed, velocity error, and P and D terms, then prints them.
- There is no motor command, changing sensor feedback, steering, four-module coordination, chassis motion, or odometry. The controller and TalonFX objects are created but their inputs and outputs are not used in the calculation loop.
- `teleopInit` resets only `previous_error`. The code has no integral term or combined PID command despite the earlier educational project description.

## Completed this session

- Reviewed the code, tracked files, configuration, and available Python installations.
- Added project instructions and a staged roadmap; updated the README with the actual environment and proposed architecture.
- Left drivetrain code unchanged pending review of the proposed architecture.
- Moved planning notes into `docs/` and removed unused Java vendor metadata, redundant editor settings, and regenerated simulator/cache files. Kept `simgui-ds.json` for keyboard controller input.

## Verified observations

- Python 3.14.10 at `C:\Users\thedm\AppData\Local\Python\pythoncore-3.14-64\python.exe` has `robotpy` 2026.2.2, `phoenix6` 26.3.1, and importable `wpilib`.
- The default `python` resolves to Python 3.15.2 without those packages. The `py` launcher is unavailable in this shell.
- No dynamic drivetrain simulation has been run or verified in this session.

## Decisions to review

- Proposed path: prove one simulated drive component with changing feedback, then generalize it into independent modules, coordinate four modules, and add WPILib kinematics. Keep simulation-specific behavior separate from robot lifecycle code.
- Recommendation for review: use Phoenix 6's TalonFX simulation state with WPILib `DCMotorSim` and its Kraken X60 model for the first drive component. The installed APIs exist, but their integration and behavior have not been tested here. Confirm the intended Kraken variant and treat physical reduction/inertia values as unverified.

## Known issues and limitations

- Fixed sample values create the same velocity error each cycle; the derivative term is zero after the first cycle.
- The fixed `dt = 0.02` assumes the default 20 ms periodic interval; no measured loop time is used.
- CAN ID, wheel diameter, ratio, maximum speed, and gains have not been verified for the intended drivetrain.
- No automated tests or simulation behavior checks exist yet.

## Next step and engineering discussion

- Review the recommended Phoenix 6 plus WPILib simulation approach. Then wire a simulated controller input to one drive component, apply an output, read changing feedback, and verify the response to command changes.
- Discuss the module's state and units, the motor simulation boundary, and when to introduce steering and kinematics. The user's best independent implementation task is the single module's state update or control calculation after its inputs and outputs are agreed upon.
