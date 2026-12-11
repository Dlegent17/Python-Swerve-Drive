# Progress

Updated: December 10, 2026

## Current state

- `robot.py` contains one 2027 `TimedRobot` class, an Xbox controller and one `TalonFX` object. `teleop_periodic` still uses fixed joystick and rotor velocity values to calculate desired wheel speed, measured wheel speed, velocity error, and P and D terms, then prints them.
- There is no motor command, changing sensor feedback, steering, four-module coordination, chassis motion, or odometry. The controller and TalonFX objects are created but their inputs and outputs are not used in the calculation loop.
- `teleop_init` resets only `previous_error`. The code has no integral term or combined PID command despite the earlier educational project description. `swerve_module.py` now maps a module number to drive and steer TalonFX CAN IDs, but its ID slots are unset, the robot does not instantiate it, and it has no control behavior yet.

## Completed this session

- Reviewed the code, tracked files, configuration, and available Python installations.
- Added project instructions and a staged roadmap; updated the README with the actual environment and proposed architecture.
- Left drivetrain code unchanged pending review of the proposed architecture.
- Moved planning notes into `docs/` and removed unused Java vendor metadata, redundant editor settings, and regenerated simulator/cache files. Kept `simgui-ds.json` for keyboard controller input.
- Corrected the research direction after the user identified the 2027 Systemcore target. Prior layout examples were mainly 2026 roboRIO examples; their responsibility split remains useful, but their APIs and setup are not a 2027 template.
- Created a project-local Python 3.15 `.venv`, installed pinned RobotPy 2027.0.0a8 and Phoenix 6 26.70.0a2, updated `pyproject.toml`, and migrated `robot.py` lifecycle names and the TalonFX constructor. Preserved the user's in-progress module draft.
- With the user's approval, cleaned up `robot.py` without changing its calculations, moved the module draft into a standalone scaffold, and replaced the empty `SwerveConfig.py` with `constants.py` holding clearly labeled sample values. The draft's unavailable SparkMax/analog gyro calls were not carried into runnable code.
- Fixed module CAN ID lookup: importing `constants` requires qualified names, and the CAN ID lists were absent. Added unset ID slots, passed an explicit `CANBus` to each TalonFX, and made missing configuration raise a clear error.
- Set the temporary module index order to Back Left, Back Right, Front Left, Front Right. CAN IDs remain unset.

## Verified observations

- Python 3.14.10 at `C:\Users\thedm\AppData\Local\Python\pythoncore-3.14-64\python.exe` has `robotpy` 2026.2.2, `phoenix6` 26.3.1, and importable `wpilib`.
- The project `.venv` uses Python 3.15.2 with RobotPy 2027.0.0a8 and Phoenix 6 26.70.0a2. `pip check` found no broken requirements. The previous Python 3.14 installation was left intact.
- `robotpy sim --nogui` reached robot startup and disabled mode under simulated HAL; Phoenix reported a simulated CAN bus. The process was stopped after the smoke test. Teleop and dynamic drivetrain behavior have not been verified.
- After the structural cleanup, imports and the sample wheel-speed calculation passed a local check. RobotPy simulation was not rerun after this cleanup.
- Checked module lookup with substitute TalonFX objects: module 2 selected its own drive and steer IDs and forwarded the CAN bus; unset IDs raised the expected error. This does not verify real Phoenix device behavior or drivetrain simulation.
- Official 2027 guidance says Systemcore uses Python 3.15 and documents the lifecycle and snake_case API changes. See [Python setup](https://docs.wpilib.org/en/latest/docs/zero-to-robot/step-2/python-setup.html) and [2027 changes](https://docs.wpilib.org/en/latest/docs/yearly-overview/yearly-changelog.html).

## Decisions to review

- The 2027 environment now starts in simulation. Treat further compatibility as unverified until controller, motor simulation, and module behavior have been exercised. The pinned Phoenix version is documented for WPILib 2027 alpha 7; its startup with RobotPy alpha 8 is a local smoke result, not full compatibility evidence.
- Proposed path: prove one simulated drive component with changing feedback, then generalize it into independent modules, coordinate four modules, and add WPILib kinematics. Keep simulation-specific behavior separate from robot lifecycle code.
- Recommendation for review: use Phoenix 6's TalonFX simulation state with WPILib `DCMotorSim` and its Kraken X60 model for the first drive component. The installed APIs exist, but their integration and behavior have not been tested here. Confirm the intended Kraken variant and treat physical reduction/inertia values as unverified.

## Known issues and limitations

- Fixed sample values create the same velocity error each cycle; the derivative term is zero after the first cycle.
- The fixed `dt = 0.02` assumes the default 20 ms periodic interval; no measured loop time is used.
- CAN ID, wheel diameter, ratio, maximum speed, and gains have not been verified for the intended drivetrain.
- No automated tests or dynamic drivetrain simulation behavior checks exist yet.

## Next step and engineering discussion

- Decide what inputs and state each module should expose, then agree on where devices and gyro belong. After that, wire a controller input to one drive component with changing simulated feedback.
- Discuss the module's state and units, the motor simulation boundary, and when to introduce steering and kinematics. The user's best independent implementation task is the single module's state update or control calculation after its inputs and outputs are agreed upon.
