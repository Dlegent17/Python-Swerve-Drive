# Work plan to kickoff

Target: a drivable four-module swerve **simulation** by Saturday, January 9, 2027. Written December 24, 2026. Dylan leads the project and set the owners below. Dates can move once Chetan has reviewed them.

**Finished means:** in simulated teleop, a driver can move forward, strafe and rotate at the same time, relative to the field. All four wheels respond, the robot's position shows on a field display, and the tests pass.

## Who owns what

One person edits each file. Ask the owner when you need a change in theirs.

| | Dylan: control | Chetan: simulation and position |
|---|---|---|
| Question you answer | What should each wheel do? | What did the robot do? |
| Files | `robot.py`, `subsystems/swerve/drivetrain.py`, `subsystems/swerve/swerve_module.py`, `simgui-ds.json` | `simulation/`, plus new `subsystems/swerve/odometry.py` and `subsystems/swerve/telemetry.py` |
| Tests | Module commands, speed limiting, driver input | Four-module physics, chassis motion, odometry |

Shared: `config/`, `hardware/`, `swerve_kinematics.py` and the docs. Tell each other before editing them. Claude helps both sides with boilerplate, tests, debugging and unfamiliar APIs. Each owner writes the main logic for their part.

See the [structure proposal](STRUCTURE.md) for where new code should go.

## Agree on this first (by December 26)

These names let both people work without waiting for each other. All are proposals.

| Call | Written by | Meaning |
|---|---|---|
| `Drivetrain.drive(vx_mps, vy_mps, omega_rad_per_s)` | Dylan | Robot-relative motion. Forward, left and counterclockwise are positive. |
| `Drivetrain.stop()` | Dylan | Stop all four modules. |
| `Drivetrain.modules` | Dylan | Front left, front right, back left, back right, matching the kinematics order. |
| `SwerveModule.get_position()` | Dylan | Wheel distance in meters and steering angle, or `None` without valid feedback. |
| `Drivetrain.get_heading()` | Dylan | Gyro heading, counterclockwise positive, or `None` without valid feedback. |
| `DrivetrainSim(drivetrain).update(dt_s)` | Chetan | Advance all four modules, the chassis and the gyro by one cycle. |

Also decide what happens to manual front-left steering. Suggestion: keep it as a test mode on a button and make four-wheel driving the default.

## Schedule

### 1. Four wheels respond (by December 29)

- **Dylan:** Add the calls above. In `drive()`, compute the four targets, limit them together with `desaturate_wheel_velocities`, then command each module.
- **Chetan:** Build `DrivetrainSim` from four `ModuleSim` instances. Publish each module's target, angle and speed in `telemetry.py`.
- **Joint check:** Forward, strafe and spin each give the expected four angles and speeds. Driving at 4 m/s while turning keeps every wheel request at or below 4 m/s.

### 2. The robot moves (by January 1)

- **Dylan:** Drive all four modules from `robot.py` with left stick for travel and right stick for rotation. Add keyboard rotation. Stop manual steering when the encoder reading is lost.
- **Chetan:** Turn measured wheel motion into chassis motion, track the simulated position and update the simulated gyro. Show the robot on a field display.
- **Joint check:** Driving forward moves the robot forward on the field. Spinning in place changes heading with little change in position.

### 3. Field-relative driving and odometry (by January 4)

- **Dylan:** Rotate driver requests by the gyro heading and add a button to reset the heading. Correct the drive speed scaling, which currently runs about 21% fast in simulation.
- **Chetan:** Add WPILib odometry from the gyro and module positions. Compare it with the simulated position.
- **Joint check:** After turning 90 degrees, pushing the stick forward still moves the robot away from the driver. Odometry matches the simulated position within a tolerance you choose together.

The simulated position comes from the same wheel motion as odometry, so a match checks the math and signs. It says nothing about wheel slip on a real robot.

### 4. Finish (January 5 to 8)

- Test together with a physical controller. Tune steering and drive response.
- Swap sides and review each other's code. Each person should be able to explain both halves.
- Update the README and progress notes. Stop adding features on January 7 and keep January 8 for fixes.

### Kickoff: January 9

## If time runs short

Drop these first, in order: closed-loop drive speed control (a corrected open-loop scale is enough), then the odometry comparison. Keep four-wheel driving, chassis motion and field-relative control.

## Working together

- Use one short-lived branch per task and merge through a pull request that the other person reads.
- Run the full test suite before merging. Merge at least at every joint check.
- Record verified results in [PROGRESS.md](PROGRESS.md).
