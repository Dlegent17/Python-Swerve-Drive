# Roadmap

Target: functional modular swerve drivetrain **in simulation** by January 1, 2027. Hardware deployment is outside this roadmap.

1. **2027 Systemcore environment and device setup.** The pinned RobotPy and Phoenix previews start in disabled simulation with four modules and a gyro. Hardware deployment is outside this project.
2. **One responsive drive component (in progress).** The front-left motor receives live stick commands and reads Phoenix wheel speed. Simulated input and injected velocity were checked separately. Next, use a separate physics model (proposed WPILib `DCMotorSim` with a Kraken model) to turn applied voltage into rotor position and velocity. Verify acceleration, release, reversal and disabling without injecting a fixed speed.
3. **Reusable swerve module.** Give each instance its own drive and steering state, desired state, and measured state. Add steering angle wrapping and module state optimization. Verify two instances can respond independently before making four.
4. **Four-module drivetrain.** Four modules are instantiated with configuration outside the control loop. Coordinate their periodic updates and verify independent simulated motion.
5. **Swerve kinematics and chassis motion.** Use RobotPy/WPILib math utilities to turn chassis speed commands into module states. Test forward, strafe, and rotation commands in simulation.
6. **Field-relative control and position.** Add simulated heading, gyro feedback, and odometry after robot-relative motion works.
7. **Validation and cleanup.** Test interactions, inspect simulation traces, refine control, document limitations, and review maintainability. Treat all physical dimensions and hardware settings as unverified until separately checked.

Current file responsibilities: `robot.py` handles lifecycle and input; `constants.py` holds named configuration with units; `swerve_module.py` contains both the module and drivetrain classes. Add a separate simulation file or adapter for physics as that work begins.
