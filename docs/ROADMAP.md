# Roadmap

Target: functional modular swerve drivetrain **in simulation** by January 1, 2027. Hardware deployment is outside this roadmap.

1. **2027 Systemcore environment and device setup.** The pinned RobotPy and Phoenix previews start in disabled simulation with four modules and a gyro. Hardware deployment is outside this project.
2. **One responsive drive component (verified in simulation).** Controller input drives the front-left physics model forward and in reverse. The simulator reports changing rotor feedback and wheel speed.
3. **Front-left module simulation (complete).** The team verified keyboard drive and steering with live NetworkTables feedback. Two instances of `ModuleSim` also passed an automated independence test for the front-left and front-right corners. Next, test the steering path across the encoder wrap boundary, then add module state optimization.
4. **Four-module drivetrain.** Four modules are instantiated with configuration outside the control loop. Coordinate their periodic updates and verify independent simulated motion.
5. **Swerve kinematics and chassis motion.** Use RobotPy/WPILib math utilities to turn chassis speed commands into module states. Test forward, strafe, and rotation commands in simulation.
6. **Field-relative control and position.** Add simulated heading, gyro feedback, and odometry after robot-relative motion works.
7. **Validation and cleanup.** Test interactions, inspect simulation traces, refine control, document limitations, and review maintainability. Treat all physical dimensions and hardware settings as unverified until separately checked.

Current file responsibilities: `robot.py` handles lifecycle and input; `constants.py` holds named configuration with units; `swerve_module.py` contains both the module and drivetrain classes. `module_sim.py` pairs the drive and steering physics for one module.
