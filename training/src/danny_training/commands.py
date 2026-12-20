"""Órdenes de velocidad de Danny con sesgo hacia los extremos.

Con órdenes uniformes entre -0,03 y 0,03 m/s de lado, casi todas son tan pequeñas que quedarse quieto casi no pierde recompensa, y la
política las ignora (marcha_nueva_c, d y e2: marcha lateral en 0,000 a 0,004 m/s). Aquí, en una fracción de los reinicios, un eje elegido
al azar (adelante o atrás, lateral o giro) recibe la orden máxima de M1 con signo aleatorio; los otros dos ejes siguen uniformes.
"""

from __future__ import annotations

from dataclasses import dataclass, fields

import torch
from mjlab.envs import ManagerBasedRlEnv
from mjlab.tasks.velocity.mdp.velocity_command import (
    UniformVelocityCommand,
    UniformVelocityCommandCfg,
)


class BiasedVelocityCommand(UniformVelocityCommand):
    cfg: BiasedVelocityCommandCfg

    def _resample_command(self, env_ids: torch.Tensor) -> None:
        super()._resample_command(env_ids)
        n = len(env_ids)
        pick = torch.rand(n, device=self.device) < self.cfg.extreme_prob
        axis = torch.randint(0, 3, (n,), device=self.device)
        rng = self.cfg.ranges
        for idx, (low, high) in enumerate((rng.lin_vel_x, rng.lin_vel_y, rng.ang_vel_z)):
            sel = pick & (axis == idx)
            if sel.any():
                positive = torch.rand(int(sel.sum()), device=self.device) < 0.5
                values = torch.where(positive, torch.tensor(high, device=self.device), torch.tensor(low, device=self.device))
                self.vel_command_b[env_ids[sel], idx] = values
        self.vel_command_w[env_ids] = self.vel_command_b[env_ids]


@dataclass(kw_only=True)
class BiasedVelocityCommandCfg(UniformVelocityCommandCfg):
    extreme_prob: float = 0.6
    """Fracción de reinicios en que un eje al azar recibe la orden máxima."""

    def build(self, env: ManagerBasedRlEnv) -> BiasedVelocityCommand:
        return BiasedVelocityCommand(self, env)

    @classmethod
    def from_uniform(cls, base: UniformVelocityCommandCfg, extreme_prob: float) -> BiasedVelocityCommandCfg:
        values = {f.name: getattr(base, f.name) for f in fields(base) if f.init}
        return cls(**values, extreme_prob=extreme_prob)
