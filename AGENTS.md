# Project development instructions

This repository is an FRC Team 1474 learning and development project. The target is a functional, modular **simulation** of a swerve drivetrain by January 9, 2027 (kickoff). Hardware deployment and validation are separate, mentor-supervised work.

## Working together

- Treat the user as the primary developer and decision-maker. Discuss major architectural changes before implementing them; make routine edits without repeated approval.
- Work in small, reviewable steps. Explain significant decisions and mistakes directly, without repeating Python or PID fundamentals the user already knows.
- Leave meaningful logic for the user to implement independently when it builds skill without stalling the project. Assist with boilerplate, integration, tests, debugging, and unfamiliar APIs.
- Keep `docs/PROGRESS.md` current after significant development sessions, especially verified simulation results, limitations, and next steps for the separate engineering conversation.

## Engineering boundaries

- Keep development and testing in simulation. Do not deploy to a robot or claim hardware validation.
- Separate driver inputs, module behavior, drivetrain coordination, simulation behavior, and configuration as the project grows. Give each module independent state.
- Prefer established RobotPy/WPILib facilities where appropriate. Avoid unnecessary dependencies and abstractions.
- Use descriptive Python names, focused methods, and explicit units. Distinguish calculated values from commands and measured feedback.
- Treat existing CAN ID 6, 8.14 drive ratio, 0.1016 m wheel diameter, 4 m/s maximum, and PID gains as educational or unverified values. Do not present them as Kraken drivetrain specifications.
- Check the selected Python interpreter and installed packages before changing dependencies. This project's `.venv` uses Python 3.15 with pinned 2027 preview packages; the separate Python 3.14 installation retains the 2026 packages. Use `.venv\Scripts\python.exe` for project commands.
- Test the behavior that actually exists, and distinguish verified results from planned behavior.
