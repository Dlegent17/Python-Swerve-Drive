# Roadmap

Target: functional modular swerve drivetrain **in simulation** by January 1, 2027. Hardware deployment is outside this roadmap.

1. **2027 Systemcore environment — initial smoke test complete.** A Python 3.15 virtual environment has pinned 2027 RobotPy and Phoenix 6 preview packages. The robot started in disabled simulation before the structural cleanup. The module draft is now a standalone scaffold. Agree on device ownership, then verify teleop behavior under the 2027 APIs before adding physics. Keep hardware deployment outside this project.
2. **One responsive drive component.** Replace fixed joystick input with simulated Xbox controller input. Proposed implementation: Phoenix 6 TalonFX simulation state plus WPILib `DCMotorSim` with a Kraken model. Give the component a command, changing velocity feedback, and a repeatable check of its response. Preserve the existing conversion and P/D work where useful, but do not assume the gains are tuned.
3. **Reusable swerve module.** Give each instance its own drive and steering state, desired state, and measured state. Add steering angle wrapping and module state optimization. Verify two instances can respond independently before making four.
4. **Four-module drivetrain.** Instantiate four modules with configuration kept outside the control loop. Coordinate their periodic updates and verify independent behavior.
5. **Swerve kinematics and chassis motion.** Use RobotPy/WPILib math utilities to turn chassis speed commands into module states. Test forward, strafe, and rotation commands in simulation.
6. **Field-relative control and position.** Add simulated heading, gyro feedback, and odometry after robot-relative motion works.
7. **Validation and cleanup.** Test interactions, inspect simulation traces, refine control, document limitations, and review maintainability. Treat all physical dimensions and hardware settings as unverified until separately checked.

Suggested file responsibilities as milestones require them: `robot.py` for lifecycle and input; `constants.py` for named configuration with units; `swerve_module.py` for one module; `drivetrain.py` for four-module coordination; a separate simulation file or adapter if motor simulation code would otherwise clutter module behavior. This is a proposal for review, not an implemented layout.
