# Roadmap

Target: functional modular swerve drivetrain **in simulation** by January 9, 2027 (kickoff). Hardware deployment is outside this roadmap. See the [work plan](WORK_PLAN.md) for owners and dates.

1. **2027 Systemcore environment and device setup.** The pinned RobotPy and Phoenix previews start in disabled simulation with four modules and a gyro. Hardware deployment is outside this project.
2. **One responsive drive component (verified in simulation).** Controller input drives the front-left physics model forward and in reverse. The simulator reports changing rotor feedback and wheel speed.
3. **Front-left module simulation (complete).** The team verified keyboard drive and steering with live NetworkTables feedback. Two instances of `ModuleSim` also passed an automated independence test for the front-left and front-right corners. Verified short steering moves between +179 and -179 degrees in both directions. Front-left optimization and cosine compensation passed a simulated Xbox test.
4. **Four-module drivetrain.** Four modules are instantiated with configuration outside the control loop. Scale wheel speeds proportionally when needed, then apply each target through its module and verify independent simulated motion.
5. **Swerve kinematics and chassis motion.** Use RobotPy/WPILib math utilities to turn chassis speed commands into module states. Test forward, strafe, and rotation commands in simulation.
6. **Field-relative control and position.** Add simulated heading, gyro feedback, and odometry after robot-relative motion works.
7. **Validation and cleanup.** Test interactions, inspect simulation traces, refine control, document limitations, and review maintainability. Treat all physical dimensions and hardware settings as unverified until separately checked.

The [project layout](../README.md#project-layout) lists the control, configuration and simulation packages.
