# Building Swerve Drive

A RobotPy 2026 project for experimenting with drive velocity calculations using a Talon FX motor controller.

## Setup

Use Python 3.14 for RobotPy 2026. From this folder, install RobotPy and the project dependencies:

```powershell
py -3.14 -m pip install robotpy==2026.2.2
py -3.14 -m robotpy sync
```

Start a local simulation with:

```powershell
py -3.14 -m robotpy sim
```

The current `robot.py` calculates and prints wheel velocity, velocity error, and proportional and derivative terms. It does not yet command the Talon FX to move the motor.

## Project files

- `robot.py`: robot code
- `pyproject.toml`: RobotPy version and Phoenix 6 dependency
- `simgui-ds.json`: simulation driver station settings

Generated simulation settings, logs, Python cache files, and local environments are excluded by `.gitignore`.
