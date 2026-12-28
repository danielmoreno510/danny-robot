"""Mide cómo se queda la marcha al parar después de andar: brazos, balanceo y caídas, y guarda el resultado en results/.

Anda 3 s en cada dirección, recibe orden cero y se mira el último segundo de 4. Criterio (28 dic 2026, mío): al menos el 95 % sin caer, con hombros y cuello
a 0,3 rad o menos de la postura de pie y velocidad media de 0,01 m/s o menos.

Uso (desde training/):
    .venv/Scripts/python.exe scripts/measure_stop.py --checkpoint policies/<modelo>.pt --name <nombre> --vin 7.4
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import torch

from danny_training.evaluation import RESULTS, eval_env_cfg, fix_command, load_policy
from danny_training.skills import upper_joints

ORDERS = {"adelante": (0.117, 0.0, 0.0), "atras": (-0.078, 0.0, 0.0), "lateral_izquierda": (0.0, 0.03, 0.0), "giro_izquierda": (0.0, 0.0, 0.5), "quieto": (0.0, 0.0, 0.0)}
WALK_S, STOP_S = 3.0, 4.0
FRACTION_MIN, ARM_MAX_RAD, SPEED_MAX_M_S = 0.95, 0.3, 0.01


def main() -> None:
  parser = argparse.ArgumentParser()
  parser.add_argument("--checkpoint", required=True, type=Path)
  parser.add_argument("--name", required=True)
  parser.add_argument("--vin", type=float, default=7.4)
  parser.add_argument("--robots-per-order", type=int, default=64)
  args = parser.parse_args()

  n = len(ORDERS) * args.robots_per_order
  cfg = eval_env_cfg(n, WALK_S + STOP_S + 1.0, args.vin)
  fix_command(cfg, 0.0)
  cfg.commands["twist"].resampling_time_range = (1e6, 1e6)
  env, policy = load_policy(cfg, args.checkpoint)
  u = env.unwrapped
  robot, twist = u.scene["robot"], u.command_manager.get_term("twist")
  upper = upper_joints(list(robot.joint_names))
  orders = torch.tensor(list(ORDERS.values()), device=u.device).repeat_interleave(args.robots_per_order, dim=0)
  walk, stop, last = (round(s / u.step_dt) for s in (WALK_S, STOP_S, 1.0))
  fallen = torch.zeros(n, dtype=torch.bool, device=u.device)
  arm, speed = torch.zeros(n, device=u.device), torch.zeros(n, 2, device=u.device)
  obs = env.get_observations()
  with torch.inference_mode():
    for step in range(walk + stop):
      twist.vel_command_b[:] = orders if step < walk else 0.0
      obs, _, dones, _ = env.step(policy(obs))
      fallen |= dones.bool()
      if step >= walk + stop - last:
        arm += (robot.data.joint_pos - robot.data.default_joint_pos)[:, upper].abs().max(dim=1).values / last
        speed += robot.data.root_com_lin_vel_b[:, :2] / last
  speed = speed.norm(dim=1)
  ok = ~fallen & (arm <= ARM_MAX_RAD) & (speed <= SPEED_MAX_M_S)
  results = {}
  for i, label in enumerate(ORDERS):
    m = slice(i * args.robots_per_order, (i + 1) * args.robots_per_order)
    results[label] = {
      "fraction_ok": round(float(ok[m].float().mean()), 4), "fraction_not_fallen": round(float((~fallen[m]).float().mean()), 4),
      "upper_joint_offset_median_p95_rad": [round(float(arm[m].quantile(q)), 3) for q in (0.5, 0.95)], "speed_p95_m_s": round(float(speed[m].quantile(0.95)), 5),
    }
  result = {
    "checkpoint": args.checkpoint.name, "vin_v": args.vin, "robots_per_order": args.robots_per_order,
    "criteria": {"fraction_min": FRACTION_MIN, "upper_joint_offset_max_rad": ARM_MAX_RAD, "speed_max_m_s": SPEED_MAX_M_S},
    "passes": all(r["fraction_ok"] >= FRACTION_MIN for r in results.values()), "after": results,
  }
  (RESULTS / f"training_stop_{args.name}_{args.vin}V.json").write_text(json.dumps(result, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
  for label, r in results.items():
    print("RES", label, r)


if __name__ == "__main__":
  main()
