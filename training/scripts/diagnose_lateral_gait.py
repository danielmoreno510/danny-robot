"""Diagnostica por qué la marcha lateral se queda por debajo de la orden (0,03 m/s): mide, con orden lateral fija, qué límite toca la política.

Criterio fijado antes de medir (provisional, mío): un candidato explica el techo si, entre los robots que no caen, ocurre en más del 50 % del
tiempo (o la mitad de los pasos) a la vez que la velocidad lateral logrados queda por debajo del 90 % de la orden:
  - separación lateral entre suelas (marco del cuerpo, centro a centro menos ancho de suela, 0,036 m) negativa o pies cruzados (centros invertidos);
  - criterio contra el cruce de pies (fijado el 21 dic 2026, antes de reentrenar): pies cruzados menos del 5 % del tiempo en todos los movimientos;
  - cadera en balanceo (hip_roll) a menos del 5 % del rango blando de uno de sus topes;
  - un pie en el aire menos del 20 % del tiempo (no levanta, arrastra).
Se informan también la amplitud de paso lateral (rango de la posición lateral de cada suela respecto al tronco) y el reparto de apoyos.

Uso (desde training/):
    .venv/Scripts/python.exe scripts/diagnose_lateral_gait.py --checkpoint training/policies/marcha_nueva_k_model_8995.pt --name k [--lateral 0.03]
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import torch

from danny_training.evaluation import RESULTS, eval_env_cfg, fix_command, load_policy

WARMUP_S = 2.0
SOLE_WIDTH_M = 0.036  # ancho de la caja de choque de la planta (model/danny.xml)


def diagnose(checkpoint: Path, lateral: float, vin: float, num_envs: int, seconds: float, forward: float = 0.0, turn: float = 0.0) -> dict:
  cfg = eval_env_cfg(num_envs, seconds, vin)
  fix_command(cfg, forward, turn, lateral)
  env, policy = load_policy(cfg, checkpoint)
  u = env.unwrapped
  robot = u.scene["robot"]
  contact = u.scene["feet_ground_contact"]
  sole_ids = robot.find_sites(["left_sole", "right_sole"], preserve_order=True)[0]
  roll_ids = robot.find_joints([r".*hip_roll.*"], preserve_order=True)[0]
  roll_names = [robot.joint_names[i] for i in roll_ids]
  limits = robot.data.soft_joint_pos_limits[0, roll_ids]  # (2, 2)
  dt, n, device = u.step_dt, num_envs, u.device
  warm = int(WARMUP_S / dt)
  alive = torch.ones(n, dtype=torch.bool, device=device)
  counted = 0
  speed_sum = torch.zeros(n, device=device)
  gap_sum = torch.zeros(n, device=device)
  gap_min = torch.full((n,), 1e9, device=device)
  gap_close = torch.zeros(n, device=device)
  crossed = torch.zeros(n, device=device)
  air_left = torch.zeros(n, device=device)
  air_right = torch.zeros(n, device=device)
  both_air = torch.zeros(n, device=device)
  roll_near_limit = torch.zeros(n, 2, device=device)
  lat_min = torch.full((n, 2), 1e9, device=device)
  lat_max = torch.full((n, 2), -1e9, device=device)
  obs = env.get_observations()
  with torch.inference_mode():
    for i in range(int(seconds / dt)):
      obs, _, _, _ = env.step(policy(obs))
      alive &= ~u.reset_terminated.bool()
      if i < warm:
        continue
      counted += 1
      found = contact.data.found.reshape(n, -1)[:, :2] > 0
      air_left += (~found[:, 0]).float()
      air_right += (~found[:, 1]).float()
      both_air += (~found[:, 0] & ~found[:, 1]).float()
      speed_sum += robot.data.root_com_lin_vel_b[:, 1]
      pos = robot.data.site_pos_w[:, sole_ids, :2]
      delta = pos[:, 0] - pos[:, 1]
      heading = robot.data.heading_w
      cos, sin = torch.cos(heading), torch.sin(heading)
      lateral_sep = -sin * delta[:, 0] + cos * delta[:, 1]
      gap_sum += lateral_sep
      gap_min = torch.minimum(gap_min, lateral_sep)
      gap_close += (lateral_sep - SOLE_WIDTH_M < 0.0).float()
      crossed += (lateral_sep < 0.0).float()
      root = robot.data.root_link_pos_w[:, :2]
      rel = pos - root.unsqueeze(1)
      rel_lat = -sin.unsqueeze(1) * rel[..., 0] + cos.unsqueeze(1) * rel[..., 1]
      lat_min = torch.minimum(lat_min, rel_lat)
      lat_max = torch.maximum(lat_max, rel_lat)
      q = robot.data.joint_pos[:, roll_ids]
      span = (limits[:, 1] - limits[:, 0]).unsqueeze(0)
      near = ((q - limits[:, 0].unsqueeze(0)) < 0.05 * span) | ((limits[:, 1].unsqueeze(0) - q) < 0.05 * span)
      roll_near_limit += near.float()
  env.close()
  ok = alive

  def m(x):
    return round(float((x[ok] / counted).mean()), 4) if ok.any() else None

  return {
    "fraction_envs_not_fallen": round(float(ok.float().mean()), 4),
    "mean_lateral_speed_m_s": m(speed_sum),
    "mean_sole_lateral_separation_m": m(gap_sum),
    "min_sole_lateral_separation_m": round(float(gap_min[ok].mean()), 4) if ok.any() else None,
    "fraction_time_soles_overlapping_laterally": m(gap_close),
    "fraction_time_feet_crossed": m(crossed),
    "fraction_time_left_foot_in_air": m(air_left),
    "fraction_time_right_foot_in_air": m(air_right),
    "fraction_time_both_feet_in_air": m(both_air),
    "hip_roll_joints": roll_names,
    "fraction_time_hip_roll_within_5pct_of_limit": [round(float((roll_near_limit[ok, j] / counted).mean()), 4) for j in range(2)],
    "sole_lateral_range_vs_trunk_m": [
      round(float((lat_max[ok, j] - lat_min[ok, j]).mean()), 4) for j in range(2)
    ],
  }


def main() -> None:
  parser = argparse.ArgumentParser()
  parser.add_argument("--checkpoint", required=True, type=Path)
  parser.add_argument("--name", required=True)
  parser.add_argument("--lateral", type=float, default=0.03)
  parser.add_argument("--vin", type=float, default=7.4)
  parser.add_argument("--num-envs", type=int, default=128)
  parser.add_argument("--seconds", type=float, default=20.0)
  parser.add_argument("--all", action="store_true", help="Incluye adelante, atrás y giro como comparación")
  args = parser.parse_args()
  out = {}
  cases = (
    ("lateral_izquierda", args.lateral, 0.0, 0.0),
    ("lateral_derecha", -args.lateral, 0.0, 0.0),
    ("adelante", 0.0, 0.117, 0.0),
    ("atras", 0.0, -0.078, 0.0),
    ("giro_izquierda", 0.0, 0.0, 0.5),
  ) if args.all else (("lateral_izquierda", args.lateral, 0.0, 0.0), ("lateral_derecha", -args.lateral, 0.0, 0.0))
  for name, lat, fwd, trn in cases:
    r = diagnose(args.checkpoint, lat, args.vin, args.num_envs, args.seconds, fwd, trn)
    out[name] = r
    print(name, json.dumps(r, ensure_ascii=False), flush=True)
  RESULTS.mkdir(parents=True, exist_ok=True)
  path = RESULTS / f"training_lateral_diagnosis_{args.name}.json"
  path.write_text(json.dumps({"checkpoint": str(args.checkpoint), "vin_v": args.vin, "movements": out}, indent=2) + "\n", encoding="utf-8")
  print("Escrito:", path)


if __name__ == "__main__":
  main()
