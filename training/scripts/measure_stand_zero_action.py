"""Prueba de pie con acción cero: el robot parte de la pose cero y los servos la mantienen. Dice si se mantiene en pie y cuánto se mueve.

Uso (desde training/):
    uv run python scripts/measure_stand_zero_action.py [--seconds 5] [--vin 7.4]
"""

import argparse

import torch
from mjlab.envs import ManagerBasedRlEnv

import danny_training.tasks  # noqa: F401  (registra la tarea)
from danny_training.env_cfgs import danny_flat_env_cfg

parser = argparse.ArgumentParser()
parser.add_argument("--seconds", type=float, default=5.0)
parser.add_argument("--envs", type=int, default=16)
args = parser.parse_args()
cfg = danny_flat_env_cfg(play=True)
cfg.scene.num_envs = args.envs
cfg.commands["twist"].rel_standing_envs = 1.0
env = ManagerBasedRlEnv(cfg=cfg, device="cuda:0")
env.reset()
robot = env.scene["robot"]
n = int(args.seconds / env.step_dt)
z0 = robot.data.root_link_pos_w[:, 2].clone()
alive = torch.ones(args.envs, dtype=torch.bool, device=env.device)
zs, tilt = [], []
action = torch.zeros(args.envs, env.action_manager.total_action_dim, device=env.device)
for i in range(n):
  env.step(action)
  alive &= ~env.termination_manager.terminated
  zs.append(robot.data.root_link_pos_w[:, 2].clone())
  g = robot.data.projected_gravity_b
  tilt.append(torch.acos((-g[:, 2]).clamp(-1, 1)))
  if i in (0, 4, 9, 24, n - 1):
    print(f"paso {i:4d}  z medio {zs[-1].mean().item() * 1000:.1f} mm  inclinación {tilt[-1].mean().item():.3f} rad  vivos {int(alive.sum())}")
print(f"altura inicial {z0.mean().item() * 1000:.1f} mm; final {zs[-1].mean().item() * 1000:.1f} mm; robots que no caen: {alive.float().mean().item():.3f}")
