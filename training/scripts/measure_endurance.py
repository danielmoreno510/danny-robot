"""Mide cuánto aguanta la marcha de Danny sin caer con empujones, por movimiento, a la tensión pedida y con la aleatorización completa.

Criterio de esta prueba, fijado antes de mirar los resultados (provisional, mío, no sale de los requisitos): un movimiento aguanta si el 95 % o más
de los robots no cae durante todo el tiempo medido. Se informa además de la fracción que sigue en pie a los 60 s y de cuándo cae el primero. La
velocidad lograda no se mide aquí (para eso está measure_movements.py). Los empujones son de ±`--push` m/s en XY, cada 3 a 6 s.

Uso (desde training/):
    .venv/Scripts/python.exe scripts/measure_endurance.py --checkpoint logs/rsl_rl/danny_walk/<run>/model_XXXX.pt --name marcha_nueva_h_300s_push012 --vin 7.4 --push 0.12 --seconds 300
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import torch

from danny_training.evaluation import RESULTS, eval_env_cfg, fix_command, load_policy

NOT_FALLEN_MIN = 0.95

# nombre, avance (m/s), lateral (m/s), giro (rad/s)
MOVEMENTS = {
  "adelante": (0.117, 0.0, 0.0),
  "atras": (-0.078, 0.0, 0.0),
  "lateral_izquierda": (0.0, 0.03, 0.0),
  "giro_izquierda": (0.0, 0.0, 0.5),
  "quieto": (0.0, 0.0, 0.0),
}


def main() -> None:
  parser = argparse.ArgumentParser()
  parser.add_argument("--checkpoint", required=True, type=Path)
  parser.add_argument("--name", required=True)
  parser.add_argument("--vin", type=float, default=7.4)
  parser.add_argument("--push", type=float, default=0.12, help="fuerza de los empujones, m/s en XY")
  parser.add_argument("--seconds", type=float, default=300.0)
  parser.add_argument("--num-envs", type=int, default=64)
  parser.add_argument("--movements", nargs="+", default=list(MOVEMENTS))
  args = parser.parse_args()
  out = {"checkpoint": str(args.checkpoint), "vin_v": args.vin, "push_m_s": args.push, "seconds": args.seconds, "movements": {}}
  all_ok = True
  for name in args.movements:
    forward, lateral, turn = MOVEMENTS[name]
    cfg = eval_env_cfg(args.num_envs, args.seconds + 1.0, args.vin, push_speed=args.push)
    fix_command(cfg, forward, turn, lateral)
    env, policy = load_policy(cfg, args.checkpoint)
    u = env.unwrapped
    n, dt = args.num_envs, u.step_dt
    steps = int(args.seconds / dt)
    alive = torch.ones(n, dtype=torch.bool, device=u.device)
    first_fall = torch.full((n,), float("inf"), device=u.device)
    obs = env.get_observations()
    at_60 = None
    with torch.inference_mode():
      for i in range(steps):
        obs, _, _, _ = env.step(policy(obs))
        fell = u.reset_terminated.bool() & alive
        first_fall[fell] = i * dt
        alive &= ~fell
        if i == int(60.0 / dt) - 1:
          at_60 = float(alive.float().mean())
    env.close()
    frac = float(alive.float().mean())
    fell_times = first_fall[torch.isfinite(first_fall)]
    ok = frac >= NOT_FALLEN_MIN
    all_ok &= ok
    out["movements"][name] = {
      "fraction_not_fallen": round(frac, 4),
      "fraction_not_fallen_at_60s": None if at_60 is None else round(at_60, 4),
      "first_fall_s": round(float(fell_times.min()), 1) if len(fell_times) else None,
      "median_fall_s": round(float(fell_times.median()), 1) if len(fell_times) else None,
      "passes": ok,
    }
    print(f"{name:18s} sin caer {frac:.3f}  a 60 s {at_60 if at_60 is None else round(at_60, 3)}  primera caída {out['movements'][name]['first_fall_s']} s  -> {'CUMPLE' if ok else 'NO CUMPLE'}", flush=True)
  out["all_pass"] = all_ok
  RESULTS.mkdir(exist_ok=True)
  path = RESULTS / f"training_endurance_{args.name}.json"
  path.write_text(json.dumps(out, indent=2))
  print(f"Todos aguantan: {all_ok}. Escrito: {path}", flush=True)


if __name__ == "__main__":
  main()
