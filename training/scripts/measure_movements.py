"""Mide cada movimiento de M1 de Danny por separado con una orden fija, a la tensión pedida y con la aleatorización del entrenamiento.

Órdenes (requirements.md, M1): adelante 0,117 m/s, atrás 0,078 m/s, de lado 0,03 m/s a cada lado, giro de 0,5 rad/s a cada lado y orden cero.

Criterio de esta prueba, fijado antes de mirar los resultados del entrenamiento (provisional; el de M1 completo incluye también el par de las
articulaciones y 5 minutos sin caer, que se miden aparte): un movimiento cumple si el 95 % o más de los robots no cae en 20 s y, entre los que
no caen, la velocidad lograda en la dirección de la orden es el 90 % de la orden o más (giro: velocidad de giro igual de exigente). Con orden
cero cumple si la velocidad media es de 0,01 m/s o menos y el giro medio de 0,05 rad/s o menos. Se miden también el error de velocidad, los
apoyos alternos y la altura máxima de la suela, que informan y no deciden.

Uso (desde training/):
    uv run python scripts/measure_movements.py --checkpoint logs/rsl_rl/danny_walk/<run>/model_XXXX.pt --name marcha_nueva_a_1000 [--vin 7.4]

Cada movimiento se mide en su propio proceso, `--jobs` a la vez. Con `--only lateral_izquierda giro_derecha` mide solo esos y no escribe el resultado.
"""

from __future__ import annotations

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from multiprocessing import get_context
from pathlib import Path

import torch

from danny_training.evaluation import RESULTS, eval_env_cfg, fix_command, load_policy

NOT_FALLEN_MIN = 0.95
ACHIEVED_MIN_FRACTION = 0.90
STAND_SPEED_MAX_M_S = 0.01
STAND_YAW_MAX_RAD_S = 0.05
WARMUP_S = 2.0

# nombre, avance (m/s), lateral (m/s, positivo a la izquierda), giro (rad/s, positivo a la izquierda)
MOVEMENTS = (
  ("adelante", 0.117, 0.0, 0.0),
  ("atras", -0.078, 0.0, 0.0),
  ("lateral_izquierda", 0.0, 0.03, 0.0),
  ("lateral_derecha", 0.0, -0.03, 0.0),
  ("giro_izquierda", 0.0, 0.0, 0.5),
  ("giro_derecha", 0.0, 0.0, -0.5),
  ("quieto", 0.0, 0.0, 0.0),
)


def measure(checkpoint: Path, forward: float, lateral: float, turn: float, vin: float | None, num_envs: int, seconds: float) -> dict:
  cfg = eval_env_cfg(num_envs, seconds, vin)
  fix_command(cfg, forward, turn, lateral)
  env, policy = load_policy(cfg, checkpoint)
  u = env.unwrapped
  robot = u.scene["robot"]
  contact = u.scene["feet_ground_contact"]
  sole_ids = robot.find_sites(["left_sole", "right_sole"], preserve_order=True)[0]
  dt, n, device = u.step_dt, num_envs, u.device
  warm = int(WARMUP_S / dt)
  alive = torch.ones(n, dtype=torch.bool, device=device)
  cmd_dir = torch.tensor([forward, lateral], device=device)
  norm = cmd_dir.norm()
  along_sum = torch.zeros(n, device=device)
  err_sum = torch.zeros(n, device=device)
  speed_sum = torch.zeros(n, device=device)
  yaw_sum = torch.zeros(n, device=device)
  yaw_err_sum = torch.zeros(n, device=device)
  peak_sole = torch.zeros(n, device=device)
  prev = None
  last_foot = torch.full((n,), -1, dtype=torch.long, device=device)
  touchdowns = torch.zeros(n, device=device)
  alternating = torch.zeros(n, device=device)
  counted = 0
  obs = env.get_observations()
  with torch.inference_mode():
    for i in range(int(seconds / dt)):
      obs, _, _, _ = env.step(policy(obs))
      alive &= ~u.reset_terminated.bool()
      found = contact.data.found.reshape(n, -1)[:, :2] > 0
      if i >= warm:
        counted += 1
        vel = robot.data.root_com_lin_vel_b[:, :2]
        yaw = robot.data.root_link_ang_vel_b[:, 2]
        if norm > 0:
          along_sum += (vel * (cmd_dir / norm)).sum(dim=1)
        err_sum += (vel - cmd_dir).norm(dim=1)
        speed_sum += vel.norm(dim=1)
        yaw_sum += yaw
        yaw_err_sum += (yaw - turn).abs()
        peak_sole = torch.maximum(peak_sole, robot.data.site_pos_w[:, sole_ids, 2].max(dim=1).values)
        if prev is not None:
          for foot in (0, 1):
            down = found[:, foot] & ~prev[:, foot]
            touchdowns += down.float()
            alternating += (down & (last_foot == 1 - foot)).float()
            last_foot = torch.where(down, torch.full_like(last_foot, foot), last_foot)
      prev = found.clone()
  env.close()
  ok = alive

  def mean(x):
    return round(float(x[ok].mean() / counted), 4) if ok.any() else None

  return {
    "fraction_envs_not_fallen": round(float(ok.float().mean()), 4),
    "mean_speed_along_command_m_s": mean(along_sum) if norm > 0 else None,
    "mean_xy_velocity_error_m_s": mean(err_sum),
    "mean_xy_speed_m_s": mean(speed_sum),
    "mean_yaw_rate_rad_s": mean(yaw_sum),
    "mean_yaw_rate_error_rad_s": mean(yaw_err_sum),
    "fraction_alternating_touchdowns": round(float((alternating[ok] / (touchdowns[ok] - 1).clamp(min=1)).mean()), 4) if ok.any() else None,
    "peak_sole_height_m": round(float(peak_sole[ok].mean()), 4) if ok.any() else None,
  }


def passes(forward: float, lateral: float, turn: float, r: dict) -> bool:
  if r["fraction_envs_not_fallen"] < NOT_FALLEN_MIN or r["mean_xy_speed_m_s"] is None:
    return False
  if forward == lateral == turn == 0.0:
    return r["mean_xy_speed_m_s"] <= STAND_SPEED_MAX_M_S and abs(r["mean_yaw_rate_rad_s"]) <= STAND_YAW_MAX_RAD_S
  if turn != 0.0:
    return r["mean_yaw_rate_rad_s"] * (1 if turn > 0 else -1) >= ACHIEVED_MIN_FRACTION * abs(turn)
  command = (forward**2 + lateral**2) ** 0.5
  return r["mean_speed_along_command_m_s"] >= ACHIEVED_MIN_FRACTION * command


def main() -> None:
  parser = argparse.ArgumentParser()
  parser.add_argument("--checkpoint", required=True, type=Path)
  parser.add_argument("--name", required=True, help="Nombre del resultado en results/")
  parser.add_argument("--vin", type=float, default=7.4, help="Tensión fija de los servos en V")
  parser.add_argument("--num-envs", type=int, default=256)
  parser.add_argument("--seconds", type=float, default=20.0)
  parser.add_argument("--jobs", type=int, default=3, help="Movimientos que se miden a la vez")
  parser.add_argument("--only", nargs="+", choices=[m[0] for m in MOVEMENTS], help="Mide solo estos y no escribe el resultado")
  args = parser.parse_args()
  movements = [m for m in MOVEMENTS if not args.only or m[0] in args.only]
  with ProcessPoolExecutor(args.jobs, mp_context=get_context("spawn")) as pool:
    futures = [pool.submit(measure, args.checkpoint, *m[1:], args.vin, args.num_envs, args.seconds) for m in movements]
    measured = [f.result() for f in futures]
  results = {}
  for (name, forward, lateral, turn), r in zip(movements, measured):
    r["command"] = {"forward_m_s": forward, "lateral_m_s": lateral, "turn_rad_s": turn}
    r["passes"] = passes(forward, lateral, turn, r)
    results[name] = r
    print(
      f"{name:18s} sin caer {r['fraction_envs_not_fallen']:.3f}  logrado {r['mean_speed_along_command_m_s']}  error lineal {r['mean_xy_velocity_error_m_s']}"
      f"  giro medio {r['mean_yaw_rate_rad_s']}  alterno {r['fraction_alternating_touchdowns']}  suela máx {r['peak_sole_height_m']}  -> {'CUMPLE' if r['passes'] else 'NO CUMPLE'}",
      flush=True,
    )
  if args.only:
    return
  summary = {
    "checkpoint": str(args.checkpoint),
    "vin_v": args.vin,
    "criteria": {
      "fraction_not_fallen_min": NOT_FALLEN_MIN,
      "achieved_min_fraction_of_command": ACHIEVED_MIN_FRACTION,
      "stand_speed_max_m_s": STAND_SPEED_MAX_M_S,
      "stand_yaw_max_rad_s": STAND_YAW_MAX_RAD_S,
    },
    "all_movements_pass": all(r["passes"] for r in results.values()),
    "movements": results,
  }
  RESULTS.mkdir(parents=True, exist_ok=True)
  out = RESULTS / f"training_movements_{args.name}.json"
  out.write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
  print(f"\nTodos los movimientos cumplen: {summary['all_movements_pass']}. Escrito: {out}")


if __name__ == "__main__":
  main()
