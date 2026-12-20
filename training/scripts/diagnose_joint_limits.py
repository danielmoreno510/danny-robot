"""Diagnostica si una articulación de pierna llega a su límite de recorrido o de par en un movimiento de M1.

Por articulación y movimiento (robots que no caen, tras 1 s) da: posición mínima y máxima frente al rango del modelo, fracción del tiempo a menos de
0,03 rad de un tope, amplitud de oscilación (p95 - p5), par medio y fracción del tiempo por encima del 90 % del bloqueo, y la acción cruda máxima de la
política (fracción del tiempo con |acción| > 0,95). Sirve para ver si la marcha lateral se queda corta por tope de rango, por par o por la política.

Uso (desde training/):
    uv run python scripts/diagnose_joint_limits.py --checkpoint logs/rsl_rl/danny_walk/<run>/model_XXXX.pt --name marcha_nueva_g --vin 7.4
"""

from __future__ import annotations

import argparse
import json
import re
from pathlib import Path

import torch

from danny_training.actuator import stall_torque_nm
from danny_training.evaluation import RESULTS, eval_env_cfg, fix_command, load_policy

MOVEMENTS = (
  ("adelante", 0.117, 0.0, 0.0),
  ("lateral_izquierda", 0.0, 0.03, 0.0),
  ("lateral_derecha", 0.0, -0.03, 0.0),
)
NEAR_LIMIT_RAD = 0.03


def main() -> None:
  parser = argparse.ArgumentParser()
  parser.add_argument("--checkpoint", required=True, type=Path)
  parser.add_argument("--name", required=True)
  parser.add_argument("--vin", type=float, default=7.4)
  parser.add_argument("--num-envs", type=int, default=128)
  parser.add_argument("--seconds", type=float, default=20.0)
  args = parser.parse_args()
  stall = stall_torque_nm(args.vin)
  out = {"checkpoint": str(args.checkpoint), "vin_v": args.vin, "stall_torque_nm": round(stall, 4), "movements": {}}
  for name, forward, lateral, turn in MOVEMENTS:
    cfg = eval_env_cfg(args.num_envs, args.seconds, args.vin)
    fix_command(cfg, forward, turn, lateral)
    env, policy = load_policy(cfg, args.checkpoint)
    u = env.unwrapped
    robot = u.scene["robot"]
    joints = list(robot.joint_names)
    limits = robot.data.soft_joint_pos_limits[0].clone()  # (articulación, 2)
    alive = torch.ones(args.num_envs, dtype=torch.bool, device=u.device)
    pos, tau, act = [], [], []
    obs = env.get_observations()
    with torch.inference_mode():
      for step in range(int(args.seconds / u.step_dt)):
        action = policy(obs)
        obs, _, _, _ = env.step(action)
        alive &= ~u.reset_terminated.bool()
        if step >= int(1.0 / u.step_dt):
          pos.append(robot.data.joint_pos.clone())
          tau.append(robot.data.actuator_force.abs().clone())
          act.append(action.abs().clone())
    env.close()
    pos = torch.stack(pos, 1)[alive].reshape(-1, len(joints))
    tau = torch.stack(tau, 1)[alive].reshape(-1, len(joints))
    act = torch.stack(act, 1)[alive].reshape(-1, len(joints))
    res = {}
    for i, j in enumerate(joints):
      if not re.search(r"(hip|knee|ankle)", j):
        continue
      lo, hi = float(limits[i, 0]), float(limits[i, 1])
      p = pos[:, i]
      res[j] = {
        "rango_modelo": [round(lo, 3), round(hi, 3)],
        "pos_min_max": [round(float(p.min()), 3), round(float(p.max()), 3)],
        "amplitud_p5_p95_rad": round(float(torch.quantile(p, 0.95) - torch.quantile(p, 0.05)), 3),
        "tiempo_en_tope": round(float(((p < lo + NEAR_LIMIT_RAD) | (p > hi - NEAR_LIMIT_RAD)).float().mean()), 4),
        "par_medio_frac_bloqueo": round(float(tau[:, i].mean() / stall), 3),
        "tiempo_par_sobre_90": round(float((tau[:, i] > 0.9 * stall).float().mean()), 4),
        "tiempo_accion_saturada": round(float((act[:, i] > 0.95).float().mean()), 4),
      }
    out["movements"][name] = {"robots_not_fallen": round(float(alive.float().mean()), 4), "joints": res}
    print(f"== {name} (sin caer {float(alive.float().mean()):.3f})", flush=True)
    for j, r in res.items():
      if j.startswith("left_"):
        print(f"  {j:18s} amplitud {r['amplitud_p5_p95_rad']:.2f} rad  tope {r['tiempo_en_tope']:.3f}  par medio {r['par_medio_frac_bloqueo']:.2f}  par>0.9 {r['tiempo_par_sobre_90']:.3f}  acción sat {r['tiempo_accion_saturada']:.3f}", flush=True)
  RESULTS.mkdir(parents=True, exist_ok=True)
  path = RESULTS / f"diagnostico_limites_{args.name}_{args.vin}V.json"
  path.write_text(json.dumps(out, indent=2) + "\n", encoding="utf-8")
  print(f"Escrito: {path}")


if __name__ == "__main__":
  main()
