"""Mide el par que piden las piernas durante la marcha de M1 y lo compara con el límite del requisito.

M1 (requirements.md): ninguna articulación de pierna pasa del 66 % de la curva del servo a 7,4 V ni del 90 % a 6 V. Aquí la «curva» se
simplifica al par de bloqueo a esa tensión (`actuator.stall_torque_nm`, con la fuerza del servo al 100 %): es una cota optimista, porque
con el servo girando el par disponible baja. Por articulación y movimiento se da el par máximo y el percentil 99 (entre los robots que no
caen, tras 1 s) como fracción del bloqueo, y el tiempo por encima del límite.

Uso (desde training/):
    uv run python scripts/measure_actuator_torque.py --checkpoint logs/rsl_rl/danny_walk/<run>/model_XXXX.pt --name marcha_nueva_a --vin 7.4
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import torch

from danny_training.actuator import stall_torque_nm
from danny_training.evaluation import RESULTS, eval_env_cfg, fix_command, load_policy

# Fracción máxima de la curva del servo por tensión (requirements.md, M1).
LIMIT_FRACTION = {7.4: 0.66, 6.0: 0.90}
MOVEMENTS = (
  ("adelante", 0.117, 0.0, 0.0),
  ("atras", -0.078, 0.0, 0.0),
  ("lateral", 0.0, 0.03, 0.0),
  ("giro", 0.0, 0.0, 0.5),
)
LEG_JOINT = r"(hip|knee|ankle)"


def main() -> None:
  parser = argparse.ArgumentParser()
  parser.add_argument("--checkpoint", required=True, type=Path)
  parser.add_argument("--name", required=True)
  parser.add_argument("--vin", type=float, required=True, choices=sorted(LIMIT_FRACTION))
  parser.add_argument("--num-envs", type=int, default=128)
  parser.add_argument("--seconds", type=float, default=20.0)
  args = parser.parse_args()
  stall = stall_torque_nm(args.vin)
  limit = LIMIT_FRACTION[args.vin] * stall
  out = {"checkpoint": str(args.checkpoint), "vin_v": args.vin, "stall_torque_nm": round(stall, 4), "limit_fraction": LIMIT_FRACTION[args.vin], "limit_nm": round(limit, 4), "movements": {}}
  for name, forward, lateral, turn in MOVEMENTS:
    cfg = eval_env_cfg(args.num_envs, args.seconds, args.vin)
    fix_command(cfg, forward, turn, lateral)
    env, policy = load_policy(cfg, args.checkpoint)
    u = env.unwrapped
    robot = u.scene["robot"]
    joints = [j for j in robot.joint_names]
    alive = torch.ones(args.num_envs, dtype=torch.bool, device=u.device)
    taus = []
    obs = env.get_observations()
    with torch.inference_mode():
      for step in range(int(args.seconds / u.step_dt)):
        obs, _, _, _ = env.step(policy(obs))
        alive &= ~u.reset_terminated.bool()
        if step >= int(1.0 / u.step_dt):
          taus.append(robot.data.actuator_force.abs().clone())
    tau = torch.stack(taus, 1)[alive]  # (robots, tiempo, articulación)
    flat = tau.reshape(-1, tau.shape[-1])
    p99 = torch.quantile(flat, 0.99, dim=0)
    mx = flat.max(dim=0).values
    over = (flat > limit).float().mean(dim=0)
    out["movements"][name] = {
      "robots_not_fallen": round(float(alive.float().mean()), 4),
      "joints": {
        j: {"max_frac_of_stall": round(float(mx[i] / stall), 3), "p99_frac_of_stall": round(float(p99[i] / stall), 3), "time_above_limit": round(float(over[i]), 4)}
        for i, j in enumerate(joints)
      },
    }
    env.close()
    legs = [i for i, j in enumerate(joints) if __import__("re").search(LEG_JOINT, j)]
    worst = max(legs, key=lambda i: float(p99[i]))
    print(f"{name:9s} pierna peor (p99): {joints[worst]} {float(p99[worst] / stall):.2f} del bloqueo (límite {LIMIT_FRACTION[args.vin]:.2f}); máx {float(mx[worst] / stall):.2f}", flush=True)
  RESULTS.mkdir(parents=True, exist_ok=True)
  path = RESULTS / f"training_torque_{args.name}_{args.vin}V.json"
  path.write_text(json.dumps(out, indent=2) + "\n", encoding="utf-8")
  print(f"Escrito: {path}")


if __name__ == "__main__":
  main()
