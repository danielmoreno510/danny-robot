"""Mide si la política de levantarse atraviesa piezas del robot y qué tan rápido mueve los servos.

La simulación solo choca contra el suelo (y, si no se quita con DANNY_SELF_COLLISION=0, contra sí misma), así que una subida que atraviese brazos, tronco o cabeza no
se nota en el entrenamiento. Aquí se corre la política de levantarse con pocos robots, y en cada paso se calcula con MuJoCo la distancia entre todos
los pares de cajas de choque (grupo 3) de eslabones que no son vecinos en el árbol: la penetración es la distancia negativa. También se guardan el
instante en que cada robot cumple «de pie» (pelvis, tronco, dos pies; sin los 3 s de espera) y la velocidad máxima de cada articulación.

Uso (desde training/, sin variables DANNY_* de marcha):
    .venv/Scripts/python.exe scripts/measure_getup_interference.py --checkpoint policies/levantarse_g_model_4998.pt --name levantarse_g --vin 7.4
"""

from __future__ import annotations

import argparse
import itertools
import json
from collections import defaultdict
from pathlib import Path

import mujoco
import numpy as np
import torch

from danny_training import getup
from danny_training.evaluation import RESULTS, eval_env_cfg, load_policy

GETUP_TASK = "Mjlab-GetUp-Danny"
OVER_M = 0.005


def main() -> None:
  parser = argparse.ArgumentParser()
  parser.add_argument("--checkpoint", required=True, type=Path)
  parser.add_argument("--name", required=True)
  parser.add_argument("--vin", type=float, default=7.4)
  parser.add_argument("--num-envs", type=int, default=32)
  parser.add_argument("--seconds", type=float, default=8.0)
  parser.add_argument("--every", type=int, default=2, help="Comprueba los choques cada tantos pasos de 20 ms")
  args = parser.parse_args()

  cfg = eval_env_cfg(args.num_envs, args.seconds + 1.0, args.vin, task=GETUP_TASK)
  cfg.events["reset_lying"].params["prone_fraction"] = 0.5
  env, policy = load_policy(cfg, args.checkpoint, task=GETUP_TASK)
  u = env.unwrapped
  robot = u.scene["robot"]
  n, dt = args.num_envs, u.step_dt
  model = u.sim.mj_model
  data = mujoco.MjData(model)
  pelvis_id = robot.find_sites(["pelvis"])[0][0]
  joint_names = list(robot.joint_names)

  geoms = [g for g in range(model.ngeom) if (model.geom_group[g] == 3 and (model.geom_contype[g] or model.geom_conaffinity[g] or True))
           and mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, g) and mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, g).split("/")[-1].startswith("choque")]
  parent = model.body_parentid
  def neighbours(a: int, b: int) -> bool:
    return a == b or parent[a] == b or parent[b] == a
  pairs = [(a, b) for a, b in itertools.combinations(geoms, 2) if not neighbours(model.geom_bodyid[a], model.geom_bodyid[b])]
  name = lambda g: mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, g).split("/")[-1]
  # Cajas que ya se solapan en el propio diseño (articulaciones en cero o en la pose de pie): no son choques de la política y se apartan.
  fromto = np.zeros(6)
  structural = {}
  stand = {j: robot.data.default_joint_pos[0, k].item() for k, j in enumerate(joint_names)}
  for pose in ({}, stand):
    mujoco.mj_resetData(model, data)
    for j in range(model.njnt):
      if model.jnt_type[j] != mujoco.mjtJoint.mjJNT_FREE:
        data.qpos[model.jnt_qposadr[j]] = pose.get(mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_JOINT, j).split("/")[-1], 0.0)
    mujoco.mj_kinematics(model, data)
    mujoco.mj_comPos(model, data)
    for a, b in pairs:
      d = mujoco.mj_geomDistance(model, data, a, b, 0.0, fromto)
      if d < -0.0005:
        structural[(a, b)] = max(structural.get((a, b), 0.0), -d)
  pairs = [q for q in pairs if q not in structural]
  print(f"{len(geoms)} cajas de choque, {len(pairs)} pares de eslabones no vecinos; {len(structural)} pares apartados por solaparse ya en el diseño")

  pair_array = np.array(pairs)
  pair_a, pair_b = pair_array[:, 0], pair_array[:, 1]
  steps = int(args.seconds / dt)
  depth = defaultdict(lambda: np.zeros(n))   # profundidad máxima por par y robot
  over_steps = defaultdict(lambda: np.zeros(n))
  any_over = np.zeros((n, steps), dtype=bool)
  max_depth_t = np.zeros((n, steps))
  first_up = np.full(n, -1)
  z_hist = np.zeros((n, steps))
  vmax = np.zeros((n, len(joint_names)))
  obs = env.get_observations()
  with torch.inference_mode():
    for step in range(steps):
      obs, _, _, _ = env.step(policy(obs))
      z = robot.data.site_pos_w[:, pelvis_id, 2].cpu().numpy()
      tilt = torch.acos((-robot.data.projected_gravity_b[:, 2]).clamp(-1.0, 1.0)).cpu().numpy()
      z_hist[:, step] = z
      up = (z >= getup.STOOD_PELVIS_M) & (tilt <= getup.STOOD_TILT_RAD) & (first_up < 0)
      first_up[up] = step
      vmax = np.maximum(vmax, robot.data.joint_vel.abs().cpu().numpy())
      if step % args.every:
        max_depth_t[:, step], any_over[:, step] = max_depth_t[:, step - 1], any_over[:, step - 1]
        continue
      qpos = u.sim.data.qpos.cpu().numpy()
      for i in range(n):
        data.qpos[:] = qpos[i]
        mujoco.mj_kinematics(model, data)
        mujoco.mj_comPos(model, data)
        worst = 0.0
        gap = np.linalg.norm(data.geom_xpos[pair_a] - data.geom_xpos[pair_b], axis=1) - model.geom_rbound[pair_a] - model.geom_rbound[pair_b]
        for a, b in pair_array[gap < 0.0]:
          d = mujoco.mj_geomDistance(model, data, int(a), int(b), 0.0, fromto)
          if d < 0.0:
            p = -d
            key = (name(a), name(b))
            depth[key][i] = max(depth[key][i], p)
            if p > OVER_M:
              over_steps[key][i] += args.every
              any_over[i, step] = True
            worst = max(worst, p)
        max_depth_t[i, step] = worst

  stood_s = np.where(first_up >= 0, first_up * dt, np.nan)
  time_index = np.arange(steps)[None, :]
  rising = time_index < np.where(first_up >= 0, first_up, steps)[:, None]
  rows = sorted(((k, float(v.max()), float(over_steps[k].sum() / (n * steps))) for k, v in depth.items()), key=lambda r: -r[1])
  result = {
    "checkpoint": str(args.checkpoint), "vin_v": args.vin, "robots": n, "seconds": args.seconds, "pairs_checked": len(pairs),
    "definition": "penetración = distancia negativa entre cajas de choque de eslabones no vecinos (mm); sin tocar los pies con el suelo",
    "fraction_robot_steps_any_pair_over_5mm": float(any_over.mean()),
    "fraction_rising_steps_over_5mm": float(any_over[rising].mean()),
    "fraction_standing_steps_over_5mm": float(any_over[~rising].mean()) if (~rising).any() else None,
    "max_penetration_rising_m": float(max_depth_t[rising].max()),
    "max_penetration_standing_m": float(max_depth_t[~rising].max()) if (~rising).any() else None,
    "structural_pairs_excluded": [{"pair": [name(a), name(b)], "overlap_m": round(d, 4)} for (a, b), d in sorted(structural.items(), key=lambda r: -r[1])],
    "fraction_robots_with_any_over_5mm": float(any_over.any(axis=1).mean()),
    "max_penetration_m": float(max_depth_t.max()),
    "seconds_to_first_stood_median": float(np.nanmedian(stood_s)),
    "seconds_to_first_stood_min": float(np.nanmin(stood_s)),
    "seconds_to_first_stood_max": float(np.nanmax(stood_s)),
    "pelvis_z_at_1s_median_m": float(np.median(z_hist[:, int(1.0 / dt)])),
    "top_pairs": [{"pair": list(k), "max_penetration_m": round(d, 4), "fraction_robot_steps_over_5mm": round(f, 4)} for k, d, f in rows[:15]],
    "most_frequent_pairs": [{"pair": list(k), "max_penetration_m": round(d, 4), "fraction_robot_steps_over_5mm": round(f, 4)} for k, d, f in sorted(rows, key=lambda r: -r[2])[:15]],
    "peak_joint_speed_rad_s": {j: round(float(vmax[:, k].max()), 2) for k, j in enumerate(joint_names)},
  }
  out = RESULTS / f"training_getup_interference_{args.name}_{args.vin}V.json"
  out.write_text(json.dumps(result, indent=2, ensure_ascii=False), encoding="utf-8")
  for k, v in result.items():
    if isinstance(v, list):
      print(k)
      for item in v:
        print("  ", item)
    elif k != "peak_joint_speed_rad_s":
      print(k, v)
  print("velocidad pico por articulación:", result["peak_joint_speed_rad_s"])


if __name__ == "__main__":
  main()
