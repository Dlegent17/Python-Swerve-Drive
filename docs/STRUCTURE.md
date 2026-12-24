# Repository structure proposal

Status: proposed December 24, 2026. Step 1 below is done on the `beta-upgrade-and-prep` branch. The rest has not been applied. The goal is to add an intake, arm or shooter during the 2027 season without rewriting the swerve code.

## What already works

- Input, kinematics, module control and physics are in separate files.
- `Drivetrain` owns its modules and gyro, and each module has its own state. There are no global devices.
- The tests run with both `unittest` and `robotpy test`.

Keep all of this.

## What will get in the way

| Problem today | Why it matters with more subsystems | Change |
|---|---|---|
| `robot.py` holds heading snap, manual steering and front-left telemetry | Every new mechanism would add its logic to the same file | Move drive logic into the swerve package. Keep `robot.py` for creating subsystems, button bindings and mode changes. |
| One flat `config/constants.py` | Names like `STEER_KP` become unclear, and everyone edits the same file | One config file per subsystem, plus one file listing every CAN ID so duplicates are easy to spot |
| Physics files import the private `_check_status` from `swerve_module.py` | Other mechanisms would depend on swerve code | Move it to a shared `hardware/phoenix.py` |
| `simulation/` holds swerve physics at the top level | Intake and arm physics would mix with it | Use `simulation/swerve/` |
| No way to manage which action controls a mechanism | Two buttons could command the same mechanism at once | Adopt WPILib Commands v2 |
| `robot.py` always creates the simulation | A real robot must not run physics | Create it only when `RobotBase.is_simulation()` is true. Keep the current simulation-only guard until mentors approve hardware work. |

## Proposed layout

```text
robot.py                    Creates subsystems, binds buttons, handles modes
config/
  can_ids.py                Every CAN ID on the robot
  swerve.py                 Swerve dimensions, gains and limits
  driver.py                 Controller deadbands, steering rate, snap angles
  timing.py                 Loop period
hardware/
  phoenix.py                Status checks and fresh device configs
subsystems/
  swerve/                   Drivetrain, module, kinematics, odometry, telemetry
  intake/                   Added after kickoff, same pattern
commands/                   Actions that use one or more subsystems, and autos
simulation/
  swerve/                   Drive, steer, module and drivetrain physics
tests/                      Same folders as the code
```

Create a folder only when it has something in it.

Imports go one way: `robot.py` uses commands and subsystems, and those use `hardware` and `config`. `simulation` may import subsystems. Subsystems never import `simulation`, `commands` or `robot.py`, or each other.

### Adding a subsystem later

1. Add its CAN IDs and config file.
2. Write the subsystem. It owns its devices and offers methods such as `run()` and `stop()`.
3. Add its physics and tests.
4. Create it in `robot.py` and bind its commands.

## Commands v2

Use Commands v2 for the season. WPILib documents it as the stable command framework for Java, C++ and Python. Commands v3 has only been announced for Java. The scheduler ensures only one command at a time uses each subsystem.

The current 2027 template keeps subsystems and bindings in the robot class. Older examples put them in a separate `RobotContainer`, so expect to see both online.

Write `Drivetrain` as a normal class with `drive()` and `stop()` first. Once four wheels respond, making it a Commands v2 subsystem should be a small change.

## Move to the 2027 beta first

The project was pinned to alpha packages. RobotPy 2027.1.0b1 and Phoenix 6 27.0.0b1 replaced them. A temporary copy of commit 587e217 was tested against them on December 24:

| Beta change | Effect here | Fix that worked |
|---|---|---|
| Mode methods renamed: `teleop_init` to `teleop_start`, `teleop_exit` to `teleop_end`, `disabled_init` to `disabled_start` | **Silent.** The old methods never run, so our stop-on-disable code is skipped | Rename them |
| New Phoenix configuration objects share their inner settings | **Silent.** Configuring one motor changes the next. Steering missed its targets in simulation | Copy a clean default configuration for each device |
| `single_jointed_arm_from_physical_constants` removed | Simulation crashes on startup | Use `angular_position_from_physical_constants` |

With all three fixes, all 22 tests passed on the beta. The simulator window and a physical controller were not tried. The beta also moves the field origin to the center of the field, which affects odometry and the field display.

## Order of work

1. **Before either partner starts coding (by December 26):** upgrade to the beta, move the status check, and split the config. One small pull request, no behavior changes.
2. **With each milestone:** build new work in its final folder. Move drive logic out of `robot.py` as four-wheel driving replaces it.
3. **After four wheels respond (December 29):** add Commands v2.
4. **By January 8:** run the tests automatically on every pull request with GitHub Actions.
5. **After kickoff:** add the first game mechanism using the same pattern.

## Sources

- [WPILib: structuring a command-based project](https://docs.wpilib.org/en/latest/docs/software/commandbased/commands-v2/structuring-command-based-project.html)
- [WPILib: new for 2027](https://docs.wpilib.org/en/latest/docs/yearly-overview/yearly-changelog.html)
- [RobotPy examples](https://github.com/robotpy/examples) (written for earlier seasons)
