from simulation.module_sim import ModuleSim


class DrivetrainSim:
    def __init__(self, drivetrain) -> None:
        self.module_sims = [
            ModuleSim(drivetrain.front_left),
            ModuleSim(drivetrain.front_right),
            ModuleSim(drivetrain.back_left),
            ModuleSim(drivetrain.back_right),
        ]

    def update(self, dt_s: float) -> None:
        for module_sim in self.module_sims:
            module_sim.update(dt_s)
