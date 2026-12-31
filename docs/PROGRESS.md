# Progress

## December 31, 2026: chassis motion, simulated gyro, field display and odometry

- `DrivetrainSim` now turns the measured wheel speeds and angles into robot motion, tracks the simulated position in `pose` and turns the simulated gyro. `get_heading()` follows the robot when it spins. It uses `add_yaw()` because `set_raw_yaw()` would overwrite a gyro angle set by a test.
- `SwerveTelemetry` publishes each module's target speed and angle, or NaN when there is no target. `update_field(pose)` sends the robot to a `Field2d` display. This beta has no `SmartDashboard`, so it uses `telemetry.log`.
- Added `SwerveOdometry` in `subsystems/swerve/odometry.py`. In its tests it stayed within about 10 mm and 0.01 degrees of the simulated position, compared after stopping. While turning, the gyro heading is one cycle old, about 2.3 degrees at 2 rad/s. Call `reset()` after zeroing the gyro.
- All 56 tests passed with `unittest` and `robotpy test`. A temporary copy of the robot program with the field and odometry connected also handled full-stick driving, more than two full turns, disabling while moving and lost sensor readings. Wheel targets stayed at or below 4 m/s.
- **Not connected yet:** `robot.py` does not call `update_field()` or `SwerveOdometry`, so the field does not appear in the simulator. The simulator window, keyboard and a physical controller were not tried.
- **Known limitation:** if a module reading is lost while the robot is moving, the simulated position and gyro stop updating but the wheels keep rolling. In one test the simulated position and odometry ended 0.87 m apart.
- The first enabled cycle took about 0.5 s and triggered the usual overrun warning. It was also slow before these changes (0.42 s). Later cycles took about 4 ms.

## December 31, 2026: saved targets and lost encoder in manual mode

- Each `SwerveModule` now keeps `last_target`, the signed speed and angle it was last commanded through `set_desired_state()`. It is `None` when stopped and in manual front-left mode. Telemetry does not publish it yet.
- Manual front-left mode now stops the module when the CANcoder reading is lost. It resumes from the measured angle when the reading returns. Four-wheel driving already stopped all modules in this case.
- All 42 tests passed in simulation, including three new ones.

## December 31, 2026: position and heading feedback

- Added `SwerveModule.get_position()` (wheel distance in meters and steering angle) and `Drivetrain.get_heading()` (counterclockwise positive). Both return `None` without valid feedback.
- In simulation, wheel distance matched the wheel speed added up over one second, and the heading followed a simulated gyro yaw set by the test. Nothing turns the simulated gyro during driving yet; that belongs with chassis motion.
- All 39 tests passed, including three new ones.

## December 31, 2026: four-wheel teleop

- Teleop now drives all four modules, robot-relative: left stick for travel, right stick for rotation (up to 6 rad/s). Holding A stops the robot and switches to manual front-left mode. Losing the controller stops all four wheels.
- `robot.py` now runs `DrivetrainSim` and publishes the `Swerve` telemetry table.
- Keyboard map: W/S and A/D travel, E/R rotation, M for the A button. Rotation now returns to center on release. The keyboard map and a physical controller have not been tried in the simulator window.
- All 36 tests passed, including three new teleop tests. Cardinal snapping is not used in four-wheel driving; `_drive_in_direction` remains only for its tests.

## December 31, 2026: four-wheel drive and stop commands

- Added `Drivetrain.drive()` and `Drivetrain.stop()`. `drive()` calculates four targets, limits them together to 4 m/s and commands each module. If a module loses its steering angle or a command fails, all four are told to stop. `stop()` tries every module before raising the first error.
- In simulation, forward, left strafe and counterclockwise spin gave the expected wheel motion. A request for 4 m/s with a 5 rad/s turn kept every wheel target at or below 4 m/s.
- All 33 tests passed, including six new ones. `robot.py` still drives only the front-left module, and a physical controller has not been used with this change.
- Next, connect `drive()`, `DrivetrainSim` and `SwerveTelemetry` in `robot.py`.

## December 24, 2026: four-module simulation and telemetry

- Added `DrivetrainSim`, which runs the drive and steering physics for all four modules, and `SwerveTelemetry`, which publishes each module's measured speed and angle to the `Swerve` table. A missing reading is published as NaN.
- All 27 tests passed, including three new ones. They check that all four modules drive and steer, that each corner publishes its own values, and that missing readings publish NaN.
- In a separate simulation check, forward, left strafe and counterclockwise spin gave the expected wheel angles. Wheel speed was about 21% high before the drive scale fix below.
- Chassis motion, simulated position, the simulated gyro and the field display were not started.

## December 24, 2026: drive velocity sign and scale

- With Xbox A held, moving the stick from full left to full right correctly reversed the wheel, but Desired Velocity stayed at +4 m/s. It now takes the wheel's sign after optimization, so it can be compared with Measured Velocity.
- Drive output assumed full output gave 4 m/s, but the simulated wheel reached 4.84 m/s. Output now uses `DRIVE_FULL_OUTPUT_SPEED_MPS` in both driving modes. Measured speed settled at 4.00 and -4.00 m/s in the left-to-right check. This is still open loop, so load would slow a real wheel.
- A new check drives full left and full right with simulated stick input. All 24 tests passed. A physical controller has not been used with this change.

## December 24, 2026: 2027 beta upgrade and shared code

- Moved to RobotPy 2027.1.0b1 and Phoenix 6 27.0.0b1. Renamed the mode methods to `teleop_start`, `teleop_end` and `disabled_start`, and replaced the removed physics function.
- Phoenix 6 27.0.0b1 shares inner settings between configuration objects. `hardware/phoenix.py` now gives each device its own copy. Do not call `configs.TalonFXConfiguration()` directly.
- Split `config/constants.py` into `can_ids.py`, `swerve.py`, `driver.py` and `timing.py`. Every value is unchanged.
- Added tests for separate device settings and for mode methods that WPILib no longer calls. All 24 tests passed with `unittest` and `robotpy test`. The simulator reached disabled mode without its window. The first simulation cycle took about 121 ms and triggered the usual overrun warning.
- Not checked on the beta: the simulator window, keyboard driving and a physical controller.

## December 24, 2026: schedule and project review

- Moved the simulation target from January 1 to January 9, 2027 to match kickoff. Drafted a two-person [work plan](WORK_PLAN.md); Dylan owns control and Chetan owns simulation and position. Chetan has not reviewed the dates yet.
- Reviewed the project without changing code. All 22 tests passed. Four simulated modules took about 1 ms per cycle, with one isolated 24 ms spike in 750 cycles, so the overrun warnings do not appear to come from steady physics load.
- Full drive output reached 4.84 m/s in simulation against the 4 m/s reference, about 21% high.
- With `steer_inverted=True`, simulated steering oscillated and never settled because the physics model ignores that setting. No module uses it today.
- Combined driving and turning can request more than 4 m/s per wheel (5.89 m/s in one case). Limit the wheel speeds together in the next step.
- Reviewed the repository structure and drafted a [proposal](STRUCTURE.md). Tested a temporary copy on RobotPy 2027.1.0b1 and Phoenix 6 27.0.0b1. It needs three fixes, two of which fail silently. With them, all 22 tests passed. The upgrade is described above.

## Project organization

Moved configuration to `config/`, swerve control and kinematics to `subsystems/swerve/`, physics to `simulation/`, and team guides to `docs/guides/`. The root `robot.py` is the simulator entry point. Earlier notes and guides use the previous paths.

## Cardinal angle snapping

- Manual steering snaps once when horizontal input returns to center within 12 degrees of a quarter-turn heading. Holding the stick still turns through every heading.
- With Xbox A held, the filtered stick direction snaps within 12 degrees and releases beyond 16 degrees. The filtered magnitude is preserved, and wheel optimization still applies.
- All 22 tests passed with simulated controller input, including aiming near forward and releasing manual steering near 90 degrees. Physical controller feel remains to be checked.

## Idle steering drift

- With the stick released, the target changed about 10.3 degrees per second and the CANcoder followed. This implies roughly 11.4% horizontal input at the configured 90 degrees per second. Set the left-X deadband to 15% in both modes and kept left Y at 5%.
- The simulator now publishes raw stick X and filtered steering input under Steer. Regression checks cover drift in both modes. Recheck the physical controller after restarting the simulator.

## Front-left optimization and cosine compensation

- Hold Xbox A in teleop to request robot-relative travel with the left stick. The front-left module optimizes its kinematics target against the current CANcoder angle and scales signed speed by the cosine of the remaining steering error every cycle. The existing manual steering mode remains available on release.
- A simulated Xbox request of 2 m/s at +120 degrees from straight ahead produced a -60 degree target. The compensated reference went from about -1 to -2 m/s as steering aligned. Centering the stick stopped drive and held the angle. See the README for NetworkTables topics.
- All 19 tests passed, including missing feedback, failed steering commands, reverse drive and wrap cases. An additional local calculation check covered 10,368 angle and speed combinations. The existing 20 ms watchdog warning appeared during disabled startup. Physical controller verification of the new mode is pending.
- Next, limit all four wheel speeds proportionally and integrate the four targets with independent module feedback.

## Steering wrap verified in simulation

- Teleop wraps the target and angle error to the same half-turn range as the CANcoder. Phoenix continuous wrap selects the short steering path.
- The new test samples raw rotor turns throughout each crossing. A trial measured +2.12 degrees from +179 to -179 and -2.01 degrees on return. The test also checks the final CANcoder angle and limits the observed span to under 5 degrees.
- All 15 tests passed. The existing 20 ms watchdog warning appeared in the front-left integration test. To repeat the crossing test, run `./.venv/Scripts/python.exe -m unittest discover -s tests -p test_steering_wrap.py -v`.

## Four-wheel kinematics review

- Reviewed 53b67de. The original forward, left strafe and counterclockwise spin tests passed. Module positions now use half the wheelbase and half the track width independently. Both simulated distances remain 0.527 m between steering axes pending measurement.
- Added tests for combined motion on a rectangular layout and zero-speed heading retention. All 14 tests passed. The front-left simulation again reported a 20 ms watchdog overrun.
- The calculations return unscaled targets. Teleop still controls front-left only. Limit wheel speeds together before connecting the four targets to drive commands.

## December 21, 2026 — front-left module milestone complete

The team enabled teleop with Keyboard 0 on port 0 and confirmed that the front-left module responded to keyboard input and showed feedback in NetworkTables. The recording shows the drive and steering input axes changing. The operator separately confirmed the wheel speed and steering feedback in NetworkTables.

The automated front-left test also covers forward and reverse drive, steering input in both directions, holding the target after release, and neutral motor outputs on disable.

### Two front modules tested independently

The new simulation test creates two instances of `ModuleSim` on the same CAN bus. It commands front-left to drive forward and steer to +90 degrees while front-right stays neutral, then resets both and commands front-right to reverse and steer to -90 degrees while front-left stays neutral. During each command the test checks the idle corner's wheel speed and CANcoder angle every cycle. Both cases passed in the nine-test suite.

To repeat just this check, run the following from the project folder.

```powershell
.\.venv\Scripts\python.exe -m unittest discover -s tests -p test_module_independence.py -v
```

Keyboard teleop still operates the front-left module. The next steering test will command +179 degrees and then -179 degrees and measure how far the module turns across that boundary.

## Earlier front-left integration

- Connected the existing drive and steering physics to the same 20 ms simulation callback. Drive feedback and steering commands run independently.
- Checked controller disconnect, mode exit, steering neutral status and target initialization from the CANcoder. NetworkTables shows wheel speed, the steering target, measured angle and wrapped error. A neutral steering request clears the target.
- The headless integration test supplies Xbox axes to the simulated Driver Station and runs the normal robot callbacks. It checks forward and reverse wheel speed, both steering input directions, angle hold on release and zero applied voltage on disable. The seven unit tests and this integration test passed using the pinned preview environment.
- Some simulator runs report a 20 ms loop overrun. These checks establish functional behavior in desktop simulation. The December 21 entry above records the follow-up two-module test.

## December 17 controller integration

- Updated local main to `bced5c2`. GitHub merged `test1` in PR #1. The older `test` branch's module and gyro setup was already incorporated in `b316a94`. Kept the pinned 2027 environment, simulation guard and 8.14 ratio.
- Moved the local joystick experiment out of constants. The old `getY` call failed at import. Teleop now reads the controller every cycle with one 5% deadband and commands the front-left drive only. A disconnected controller, teleop exit or disable requests zero. Failed commands identify the motor. Unavailable velocity skips the educational P/D calculation.
- All six unit tests passed. In a separate simulator check, programmatically supplied stick input changed the sign of the voltage. A 4% input requested zero and a 6% input got through. Disabled voltage settled to zero. Injecting 65.12 rotor turns/s yielded about 2.55 m/s at the wheel.
- Headless startup reached disabled mode. Both the prior and current versions showed occasional 20 ms loop overruns in the simulation phase during startup. Timing remains worth watching.
- Next, connect applied voltage to changing rotor feedback in a separate motor model. The test supplied speed directly. Motion under load and a physical controller have not been tested.

The sections below are historical notes.

## December 13 integration

- Integrated the `origin/test` module and drivetrain structure into the working tree on `main`, keeping the 2027 dependencies. This is a code integration, not a Git merge commit; the edits remain uncommitted.
- Combined `SwerveModule` and `Drivetrain` in `swerve_module.py`. Simulator startup constructs four independent motor/encoder modules and a gyro; configuration and gyro-zero failures raise an error.
- Preserved the existing 8.14 educational rotor-to-wheel ratio for the sample calculation. The new branch's device IDs and current limits are simulation placeholders, as are offsets, directions, dimensions, and gains. The default simulated Phoenix CAN bus is used.
- A timed `robotpy sim --nogui` smoke check reached robot initialization and disabled mode under simulated HAL. Three unit checks passed for independent mocked devices and their configurations, a configuration failure, and rotor-to-wheel velocity conversion. No changing feedback, motor commands, steering, or chassis motion were tested or implemented.
- Next: build and verify one simulated drive component with changing feedback and a controller input, keeping physics separate from module configuration. Phoenix configured mechanism velocity is wheel rotations per second; raw rotor velocity must be divided by the gear ratio only once.

The sections below record the previous session and may describe an earlier state.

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

## Learning discussion: next simulation step

- Reviewed the four configured modules, shared gyro, initialization failure checks, and distinction between rotor and wheel velocity. No drivetrain code was changed during this discussion.
- Proposed next milestone: connect simulated Xbox input to the existing front-left drive motor with simple open-loop output, then use a separate simulation model (potentially WPILib DCMotorSim and Phoenix simulation state) to provide changing velocity feedback. Inspect the installed APIs and discuss the design before implementing.
- Verify input changes motor feedback, zero input slows it, opposite input reverses it, and disabled mode stops the motor command. These are goals, not completed checks. Keep the 8.14 rotor-to-wheel ratio and mechanism feedback units clear.
- The user prefers the lightweight PowerShell Codex interface and beginner-friendly explanations in small steps; preserve their role as primary developer.
