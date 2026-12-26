"""Mide la patada con el pie derecho (M3) y guarda el resultado en results/. Criterio en documentation/kick-training.md.

Cada robot está de pie 1 s, da una patada y sigue de pie 2 s, con la aleatorización completa y sin empujones.

Uso (desde training/, con DANNY_SELF_COLLISION=1):
    .venv/Scripts/python.exe scripts/measure_kick.py --checkpoint policies/<modelo>.pt --name <nombre> --vin 7.4
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import mujoco
import torch

from danny_training import kick
from danny_training.evaluation import RESULTS, eval_env_cfg, load_policy
from danny_training.robot import SELF_COLLISION

KICK_TASK = "Mjlab-Kick-Danny"
WAIT_S, AFTER_S = 1.0, 2.0
STRIKE_S = (2.1, 2.55)  # del pie recogido al final del golpe.
REACH_MIN_M, TILT_MAX_RAD, FRACTION_MIN = 0.06, 0.2, 0.95


def main() -> None:
  parser = argparse.ArgumentParser()
  parser.add_argument("--checkpoint", required=True, type=Path)
  parser.add_argument("--name", required=True)
  parser.add_argument("--vin", type=float, default=7.4)
  parser.add_argument("--num-envs", type=int, default=256)
  args = parser.parse_args()

  total = WAIT_S + kick.DURATION_S + AFTER_S
  cfg = eval_env_cfg(args.num_envs, total + 1.0, args.vin, task=KICK_TASK)
  cfg.commands["kick"].resampling_time_range = (1e6, 1e6)
  env, policy = load_policy(cfg, args.checkpoint, task=KICK_TASK)
  u = env.unwrapped
  robot, command, model = u.scene["robot"], u.command_manager.get_term("kick"), u.sim.mj_model
  n, device = args.num_envs, u.device
  left, right = (robot.find_sites([f"{side}_sole"])[0][0] for side in ("left", "right"))
  floor = torch.tensor([g for g in range(model.ngeom) if model.geom_type[g] == mujoco.mjtGeom.mjGEOM_PLANE], device=device)
  soles = torch.tensor([g for g in range(model.ngeom) if model.geom(g).name.endswith("_planta")], device=device)

  flag = lambda value: torch.full((n,), value, dtype=torch.bool, device=device)
  fallen, touched, other_floor, both_down = flag(False), flag(False), flag(False), flag(True)
  reach, speed, tilt = torch.full((n,), -1.0, device=device), torch.zeros(n, device=device), torch.zeros(n, device=device)
  previous, last = None, int(1.0 / u.step_dt)
  steps = int(total / u.step_dt)
  # La primera orden la sortea el entorno al reiniciar: se anula para esperar de pie.
  command.time[:] = -1.0
  obs = env.get_observations()
  with torch.inference_mode():
    for step in range(steps):
      if step == int(WAIT_S / u.step_dt):
        command.trigger(slice(None))
      obs, _, dones, _ = env.step(policy(obs))
      fallen |= dones.bool()
      contact = u.sim.data.contact
      geom = contact.geom.long()
      active = (torch.arange(geom.shape[0], device=device) < u.sim.data.nacon[0]) & (contact.dist < 0.0)
      first, second = torch.isin(geom[:, 0], floor), torch.isin(geom[:, 1], floor)
      other = torch.where(first, geom[:, 1], geom[:, 0])
      if step >= int(WAIT_S / u.step_dt):  # antes, la caída de 1 mm al colocar el robot hace rozar la montura del pie.
        other_floor[contact.worldid[active & (first | second) & ~torch.isin(other, soles)].long()] = True
      found = u.scene["feet_ground_contact"].data.found.reshape(n, -1)[:, :2] > 0
      heading = robot.data.heading_w
      offset = robot.data.site_pos_w[:, right] - robot.data.site_pos_w[:, left]
      forward = offset[:, 0] * torch.cos(heading) + offset[:, 1] * torch.sin(heading)
      strike = (command.time >= STRIKE_S[0]) & (command.time <= STRIKE_S[1])
      touched |= strike & found[:, 1]
      reach = torch.where(strike, torch.maximum(reach, forward), reach)
      if previous is not None:
        speed = torch.where(strike, torch.maximum(speed, (forward - previous) / u.step_dt), speed)
      previous = forward
      if step >= steps - last:
        both_down &= found.all(dim=1)
        tilt += torch.acos((-robot.data.projected_gravity_b[:, 2]).clamp(-1.0, 1.0)) / last
  ok = ~fallen & ~touched & ~other_floor & both_down & (reach >= REACH_MIN_M) & (tilt <= TILT_MAX_RAD)
  share = lambda x: round(float(x.float().mean()), 4)
  quantile = lambda x, q: round(float(torch.quantile(x, q)), 4)
  result = {
    "checkpoint": str(args.checkpoint), "vin_v": args.vin, "robots": n, "self_collision": SELF_COLLISION,
    "criteria": {"fraction_min": FRACTION_MIN, "reach_min_m": REACH_MIN_M, "tilt_max_rad": TILT_MAX_RAD},
    "fraction_ok": share(ok), "passes": share(ok) >= FRACTION_MIN,
    "fraction_not_fallen": share(~fallen), "fraction_kicking_foot_in_air": share(~touched), "fraction_only_soles_on_floor": share(~other_floor),
    "fraction_both_feet_down_at_end": share(both_down),
    "reach_p5_median_m": [quantile(reach, 0.05), quantile(reach, 0.5)],
    "foot_speed_p5_median_m_s": [quantile(speed, 0.05), quantile(speed, 0.5)],
    "final_tilt_p95_rad": quantile(tilt, 0.95),
  }
  (RESULTS / f"training_kick_{args.name}_{args.vin}V.json").write_text(json.dumps(result, indent=2, ensure_ascii=False), encoding="utf-8")
  print(json.dumps(result, indent=1, ensure_ascii=False))


if __name__ == "__main__":
  main()
