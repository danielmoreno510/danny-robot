"""Mide si, durante la marcha de una política, las piernas se tocarían: distancia entre cada caja de choque de la pierna izquierda y de la derecha.

Las cajas de choque (grupo 3 de model/danny.xml) rodean cada servo, brazo de eslabón, espinilla y planta; no se cargan en la simulación como
choque entre piernas (sin `<pair>`), así que la política puede cruzarlas. Aquí se graban las poses de la marcha y se calcula, con MuJoCo en CPU
y `mj_geomDistance`, la distancia mínima entre cajas de piernas opuestas. Negativa = las cajas se atraviesan (en el robot real chocarían).

Criterio fijado antes de medir (provisional, mío): una política es físicamente posible solo si, con las cajas de choque, las dos piernas se atraviesan
más de 5 mm en menos del 1 % de los pasos (a menos de 5 mm es un roce que las cajas, envolvente conservadora, exageran). Más del 1 % de los pasos
con más de 5 mm de penetración: en el robot las piernas chocarían y esa política no sirve tal cual.

Uso (desde training/):
    .venv/Scripts/python.exe scripts/measure_leg_interference.py --checkpoint policies/marcha_nueva_k_model_8995.pt --name k [--all]
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import mujoco
import numpy as np
import torch

from danny_training.evaluation import RESULTS, eval_env_cfg, fix_command, load_policy

WARMUP_S = 2.0
MAX_DISTANCE_M = 0.05  # más allá de esta distancia no se calcula (se toma como lejos)
RECORD_ENVS = 24


def leg_geoms(model: mujoco.MjModel) -> tuple[list[int], list[int]]:
  """Cajas de choque de cada pierna: las de los cuerpos que cuelgan de left_hip_yaw o de right_hip_yaw (incluidos ellos)."""
  groups: dict[str, list[int]] = {"left": [], "right": []}
  roots = {}
  for side in ("left", "right"):
    for b in range(model.nbody):
      if mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, b).endswith(f"{side}_hip_yaw"):
        roots[side] = b
  for g in range(model.ngeom):
    if model.geom_group[g] != 3:
      continue
    body = model.geom_bodyid[g]
    while body > 0:
      for side, root in roots.items():
        if body == root:
          groups[side].append(g)
      body = model.body_parentid[body]
  return groups["left"], groups["right"]


def record_poses(checkpoint: Path, lateral: float, forward: float, turn: float, vin: float, num_envs: int, seconds: float):
  cfg = eval_env_cfg(num_envs, seconds, vin)
  fix_command(cfg, forward, turn, lateral)
  env, policy = load_policy(cfg, checkpoint)
  u = env.unwrapped
  dt = u.step_dt
  warm = int(WARMUP_S / dt)
  alive = torch.ones(num_envs, dtype=torch.bool, device=u.device)
  frames = []
  obs = env.get_observations()
  with torch.inference_mode():
    for i in range(int(seconds / dt)):
      obs, _, _, _ = env.step(policy(obs))
      alive &= ~u.reset_terminated.bool()
      if i >= warm:
        frames.append((u.sim.data.qpos[:RECORD_ENVS].clone().cpu().numpy(), alive[:RECORD_ENVS].clone().cpu().numpy()))
  model = u.sim.mj_model
  env.close()
  return model, frames[:-1]  # el último fotograma es el reinicio por fin de episodio (pose de pie)


def measure(model: mujoco.MjModel, frames) -> dict:
  left, right = leg_geoms(model)
  name = lambda g: mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, g)
  data = mujoco.MjData(model)
  fromto = np.zeros(6)
  steps = 0
  pen_steps = 0
  deeper = {0.005: 0, 0.010: 0}
  min_dist = np.full(len(frames[0][0]), 1e9)
  pair_pen: dict[tuple[str, str], int] = {}
  pair_min: dict[tuple[str, str], float] = {}
  worst = 1e9
  for qpos_all, alive in frames:
    for e in range(qpos_all.shape[0]):
      if not alive[e]:
        continue
      data.qpos[:] = qpos_all[e]
      mujoco.mj_kinematics(model, data)
      steps += 1
      step_min = MAX_DISTANCE_M
      for gl in left:
        for gr in right:
          d = mujoco.mj_geomDistance(model, data, gl, gr, MAX_DISTANCE_M, fromto)
          if d < step_min:
            step_min = d
          if d < 0.0:
            key = (name(gl), name(gr))
            pair_pen[key] = pair_pen.get(key, 0) + 1
            pair_min[key] = min(pair_min.get(key, 0.0), d)
      min_dist[e] = min(min_dist[e], step_min)
      worst = min(worst, step_min)
      if step_min < 0.0:
        pen_steps += 1
      for depth in deeper:
        if step_min < -depth:
          deeper[depth] += 1
  top = sorted(pair_pen.items(), key=lambda kv: -kv[1])[:8]
  return {
    "steps_counted": steps,
    "fraction_steps_legs_interpenetrating": round(pen_steps / max(steps, 1), 4),
    "fraction_steps_penetration_over_5mm": round(deeper[0.005] / max(steps, 1), 4),
    "fraction_steps_penetration_over_10mm": round(deeper[0.010] / max(steps, 1), 4),
    "min_distance_between_legs_m": round(float(worst), 4),
    "most_frequent_interpenetrating_pairs": [
      {"geom_left": k[0], "geom_right": k[1], "fraction_steps": round(v / max(steps, 1), 4), "worst_penetration_m": round(pair_min[k], 4)} for k, v in top
    ],
    "left_geoms": len(left),
    "right_geoms": len(right),
  }


def main() -> None:
  parser = argparse.ArgumentParser()
  parser.add_argument("--checkpoint", required=True, type=Path)
  parser.add_argument("--name", required=True)
  parser.add_argument("--lateral", type=float, default=0.03)
  parser.add_argument("--vin", type=float, default=7.4)
  parser.add_argument("--num-envs", type=int, default=64)
  parser.add_argument("--seconds", type=float, default=12.0)
  parser.add_argument("--all", action="store_true", help="Incluye adelante, atrás y giro como comparación")
  args = parser.parse_args()
  cases = (
    ("lateral_izquierda", args.lateral, 0.0, 0.0),
    ("lateral_derecha", -args.lateral, 0.0, 0.0),
    ("adelante", 0.0, 0.117, 0.0),
    ("atras", 0.0, -0.078, 0.0),
    ("giro_izquierda", 0.0, 0.0, 0.5),
  ) if args.all else (("lateral_izquierda", args.lateral, 0.0, 0.0), ("lateral_derecha", -args.lateral, 0.0, 0.0))
  out = {}
  for name, lat, fwd, trn in cases:
    model, frames = record_poses(args.checkpoint, lat, fwd, trn, args.vin, args.num_envs, args.seconds)
    r = measure(model, frames)
    out[name] = r
    print(name, json.dumps(r, ensure_ascii=False), flush=True)
  RESULTS.mkdir(parents=True, exist_ok=True)
  path = RESULTS / f"training_leg_interference_{args.name}.json"
  path.write_text(json.dumps({"checkpoint": str(args.checkpoint), "vin_v": args.vin, "movements": out}, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
  print("Escrito:", path)


if __name__ == "__main__":
  main()
