"""Mide qué empujón aguanta la marcha (M3, recuperar un empujón) y guarda el resultado en results/. Criterio en documentation/push-recovery.md.

Cada robot recibe un solo empujón a partir de los 2 s, repartido por todo un ciclo de paso (el reloj de marcha empieza siempre en la misma fase): un cambio instantáneo de la velocidad del cuerpo entero igual a impulso / masa. Se prueban a la vez cuatro
direcciones (respecto al robot) y varios impulsos, con la aleatorización completa. Se recupera el que no cae en los 4 s siguientes.

Uso (desde training/):
    .venv/Scripts/python.exe scripts/measure_push_recovery.py --checkpoint policies/<marcha>.pt --name <nombre> --vin 7.4 [--forward 0.117]
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

import torch

from danny_training.evaluation import RESULTS, eval_env_cfg, fix_command, load_policy
from danny_training.env_cfgs import GAIT_PERIOD_S
from danny_training.robot import SELF_COLLISION

DIRECTIONS = {"adelante": 0.0, "izquierda": math.pi / 2, "atras": math.pi, "derecha": -math.pi / 2}
IMPULSES_N_S = (0.0, 0.11, 0.15, 0.22, 0.32)
# Hacia atrás se pide menos: es lo que cabe en la planta sin dar un paso (scripts/compute_push_limits.py).
REQUIRED_N_S = {"adelante": 0.22, "izquierda": 0.22, "atras": 0.15, "derecha": 0.22}
FRACTION_MIN = 0.95
BEFORE_S, AFTER_S = 2.0, 4.0


def main() -> None:
  parser = argparse.ArgumentParser()
  parser.add_argument("--checkpoint", required=True, type=Path)
  parser.add_argument("--name", required=True)
  parser.add_argument("--vin", type=float, default=7.4)
  parser.add_argument("--forward", type=float, default=0.0, help="Orden de avance en m/s; 0, de pie")
  parser.add_argument("--robots-per-case", type=int, default=128)
  args = parser.parse_args()

  cases = [(d, j) for d in DIRECTIONS for j in IMPULSES_N_S]
  n = len(cases) * args.robots_per_case
  cfg = eval_env_cfg(n, BEFORE_S + GAIT_PERIOD_S + AFTER_S + 1.0, args.vin)
  fix_command(cfg, args.forward)
  env, policy = load_policy(cfg, args.checkpoint)
  u = env.unwrapped
  robot, device = u.scene["robot"], u.device
  mass = float(u.sim.mj_model.body_mass.sum())
  case = torch.arange(n, device=device) % len(cases)
  angle = torch.tensor([DIRECTIONS[d] for d, _ in cases], device=device)[case]
  speed = torch.tensor([j / mass for _, j in cases], device=device)[case]

  fallen_before = torch.zeros(n, dtype=torch.bool, device=device)
  fallen = torch.zeros(n, dtype=torch.bool, device=device)
  phases = round(GAIT_PERIOD_S / u.step_dt)
  push_step = round(BEFORE_S / u.step_dt) + (torch.arange(n, device=device) // len(cases)) % phases
  after = round(AFTER_S / u.step_dt)
  obs = env.get_observations()
  with torch.inference_mode():
    for step in range(int(push_step.max()) + after):
      now = (push_step == step).nonzero().flatten()
      if len(now):
        velocity = robot.data.root_link_vel_w[now].clone()
        world = (robot.data.heading_w + angle)[now]
        velocity[:, 0] += speed[now] * torch.cos(world)
        velocity[:, 1] += speed[now] * torch.sin(world)
        robot.write_root_link_velocity_to_sim(velocity, env_ids=now)
      obs, _, dones, _ = env.step(policy(obs))
      fallen_before |= dones.bool() & (step < push_step)
      fallen |= dones.bool() & (step >= push_step) & (step < push_step + after)
  table = {d: {} for d in DIRECTIONS}
  for index, (direction, impulse) in enumerate(cases):
    valid = (case == index) & ~fallen_before
    table[direction][str(impulse)] = round(float((~fallen[valid]).float().mean()), 4)
  result = {
    "checkpoint": str(args.checkpoint), "vin_v": args.vin, "forward_m_s": args.forward, "robots_per_case": args.robots_per_case, "mass_kg": round(mass, 4),
    "self_collision": SELF_COLLISION, "fallen_before_push": int(fallen_before.sum()),
    "criteria": {"impulse_n_s": REQUIRED_N_S, "fraction_min": FRACTION_MIN},
    "fraction_recovered_by_impulse_n_s": table, "passes": all(table[d][str(j)] >= FRACTION_MIN for d, j in REQUIRED_N_S.items()),
  }
  (RESULTS / f"training_push_recovery_{args.name}_{args.vin}V.json").write_text(json.dumps(result, indent=2, ensure_ascii=False), encoding="utf-8")
  print(json.dumps(result, indent=1, ensure_ascii=False))


if __name__ == "__main__":
  main()
