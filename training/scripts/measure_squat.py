"""Mide agacharse y sentarse en cuclillas (M3) y guarda el resultado en results/. Criterio en documentation/squat-training.md.

Secuencia, con la aleatorización completa y sin empujones: de pie 2 s, a media profundidad 4 s, en cuclillas 5 s y de pie otra vez 5 s. En el último
segundo de cada postura se mira, por robot: rodillas, inclinación del tronco, contactos con el suelo y par medio de cada articulación de las piernas.

Uso (desde training/, con DANNY_SELF_COLLISION=1):
    .venv/Scripts/python.exe scripts/measure_squat.py --checkpoint policies/<modelo>.pt --name <nombre> --vin 7.4 [--push-speed 0.12]
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import mujoco
import torch

from danny_training import squat
from danny_training.actuator import stall_torque_nm
from danny_training.evaluation import RESULTS, eval_env_cfg, load_policy
from danny_training.robot import SELF_COLLISION

SQUAT_TASK = "Mjlab-Squat-Danny"
SEQUENCE = (("de_pie", 0.0, 2.0), ("media", 0.5, 4.0), ("cuclillas", 1.0, 5.0), ("de_pie_otra_vez", 0.0, 5.0))
KNEE_ERROR_MAX_RAD, TILT_MAX_RAD = 0.1, 0.2
TORQUE_LIMIT = {7.4: 0.66, 6.0: 0.90}
FRACTION_MIN = 0.95


def main() -> None:
  parser = argparse.ArgumentParser()
  parser.add_argument("--checkpoint", required=True, type=Path)
  parser.add_argument("--name", required=True)
  parser.add_argument("--vin", type=float, default=7.4, choices=sorted(TORQUE_LIMIT))
  parser.add_argument("--num-envs", type=int, default=256)
  parser.add_argument("--push-speed", type=float, default=None, help="Empujones en XY de esta velocidad (m/s) cada 3 a 6 s; sin ella, ninguno")
  args = parser.parse_args()

  cfg = eval_env_cfg(args.num_envs, sum(s for _, _, s in SEQUENCE) + 1.0, args.vin, push_speed=args.push_speed, task=SQUAT_TASK)
  cfg.commands["depth"].resampling_time_range = (1e6, 1e6)
  env, policy = load_policy(cfg, args.checkpoint, task=SQUAT_TASK)
  u = env.unwrapped
  robot, command, model = u.scene["robot"], u.command_manager.get_term("depth"), u.sim.mj_model
  n, device = args.num_envs, u.device
  joints = list(robot.joint_names)
  knees = [i for i, j in enumerate(joints) if j.endswith("knee")]
  legs = [i for i, j in enumerate(joints) if any(k in j for k in ("hip", "knee", "ankle"))]
  floor = torch.tensor([g for g in range(model.ngeom) if model.geom_type[g] == mujoco.mjtGeom.mjGEOM_PLANE], device=device)
  soles = torch.tensor([g for g in range(model.ngeom) if model.geom(g).name.endswith("_planta")], device=device)
  last = int(1.0 / u.step_dt)

  fallen = torch.zeros(n, dtype=torch.bool, device=device)
  phases, all_ok = {}, torch.ones(n, dtype=torch.bool, device=device)
  obs = env.get_observations()
  with torch.inference_mode():
    for label, depth, seconds in SEQUENCE:
      steps = int(seconds / u.step_dt)
      knee_error, tilt = torch.zeros(n, device=device), torch.zeros(n, device=device)
      torque, height = torch.zeros(n, len(joints), device=device), torch.zeros(n, device=device)
      other_floor = torch.zeros(n, dtype=torch.bool, device=device)
      feet = torch.ones(n, dtype=torch.bool, device=device)
      target = squat.reference(torch.full((n,), depth, device=device), "knee")
      for step in range(steps):
        command.goal[:] = depth
        obs, _, dones, _ = env.step(policy(obs))
        fallen |= dones.bool()
        if step < steps - last:
          continue
        knee_error += (robot.data.joint_pos[:, knees] - target[:, None]).abs().max(dim=1).values / last
        tilt += torch.acos((-robot.data.projected_gravity_b[:, 2]).clamp(-1.0, 1.0)) / last
        torque += robot.data.actuator_force.abs() / last
        height += robot.data.site_pos_w[:, robot.find_sites(["pelvis"])[0][0], 2] / last
        feet &= (u.scene["feet_ground_contact"].data.found.reshape(n, -1)[:, :2] > 0).all(dim=1)
        contact = u.sim.data.contact
        geom = contact.geom.long()
        active = (torch.arange(geom.shape[0], device=device) < u.sim.data.nacon[0]) & (contact.dist < 0.0)
        first, second = torch.isin(geom[:, 0], floor), torch.isin(geom[:, 1], floor)
        other = torch.where(first, geom[:, 1], geom[:, 0])
        other_floor[contact.worldid[active & (first | second) & ~torch.isin(other, soles)].long()] = True
      use = torque / stall_torque_nm(args.vin)
      ok = ~fallen & (knee_error <= KNEE_ERROR_MAX_RAD) & (tilt <= TILT_MAX_RAD) & feet & ~other_floor & (use[:, legs].max(dim=1).values <= TORQUE_LIMIT[args.vin])
      all_ok &= ok
      standing = ~fallen
      p95 = lambda x: round(float(torch.quantile(x[standing], 0.95)), 4) if standing.any() else None
      worst = max(legs, key=lambda i: float(use[standing][:, i].quantile(0.95))) if standing.any() else None
      phases[label] = {
        "depth": depth, "fraction_ok": round(float(ok.float().mean()), 4), "fraction_not_fallen": round(float(standing.float().mean()), 4),
        "knee_error_p95_rad": p95(knee_error), "tilt_p95_rad": p95(tilt), "pelvis_height_mean_m": round(float(height[standing].mean()), 4) if standing.any() else None,
        "fraction_both_feet_down": round(float(feet.float().mean()), 4), "fraction_other_part_on_floor": round(float(other_floor.float().mean()), 4),
        "worst_leg_joint_mean_torque_over_stall_p95": [joints[worst], p95(use[:, worst])] if worst is not None else None,
      }
  result = {
    "checkpoint": str(args.checkpoint), "vin_v": args.vin, "robots": n, "push_m_s": args.push_speed, "self_collision": SELF_COLLISION,
    "criteria": {"fraction_min": FRACTION_MIN, "knee_error_max_rad": KNEE_ERROR_MAX_RAD, "tilt_max_rad": TILT_MAX_RAD, "torque_over_stall_max": TORQUE_LIMIT[args.vin]},
    "fraction_whole_sequence_ok": round(float(all_ok.float().mean()), 4), "passes": bool(all_ok.float().mean() >= FRACTION_MIN), "phases": phases,
  }
  (RESULTS / f"training_squat_{args.name}_{args.vin}V.json").write_text(json.dumps(result, indent=2, ensure_ascii=False), encoding="utf-8")
  print(json.dumps(result, indent=1, ensure_ascii=False))


if __name__ == "__main__":
  main()
