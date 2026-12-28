"""Mide señalar (M4) y mirar (M5) moviendo el brazo o el cuello mientras la marcha, con orden cero, mantiene al robot de pie, y guarda el resultado en
results/. Criterio en documentation/point-and-look.md. Antes, el robot anda 2 s y para otros 2. Cada caso usa su grupo de robots y todos se miden a la vez.

Uso (desde training/):
    .venv/Scripts/python.exe scripts/measure_point_and_look.py --name marcha_brazos_b --vin 7.4 --observe hidden
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import mujoco
import torch
from mjlab.utils.lab_api.math import quat_apply

from danny_training.actuator import stall_torque_nm
from danny_training.evaluation import RESULTS
from danny_training.robot import SIDES
from danny_training.skills import POLICIES, Skills, upper_joints

POINTING = {
  "delante": {"shoulder_pitch": -1.6}, "delante_y_arriba": {"shoulder_pitch": -2.4},
  "en_diagonal": {"shoulder_pitch": -1.6, "shoulder_roll": 0.8}, "al_lado": {"shoulder_roll": 1.5},
}
LOOK = (1.4, -1.4, 0.0)
FORWARD_M_S = 0.117
WALK_S, SETTLE_S, MOVE_S, HOLD_S, END_S = 2.0, 2.0, 1.0, 2.0, 0.5
FRACTION_MIN, TILT_MAX_RAD, AIM_MAX_RAD = 0.95, 0.05, 0.2
NECK_ERROR_MAX_RAD, TURN_MAX_RAD, SLIP_MAX_M = 0.1, 0.02, 0.002
TORQUE_LIMIT = {7.4: 0.66, 6.0: 0.90}


def main() -> None:
  parser = argparse.ArgumentParser()
  parser.add_argument("--checkpoint", type=Path, default=POLICIES["walk"])
  parser.add_argument("--name", required=True)
  parser.add_argument("--vin", type=float, default=7.4, choices=sorted(TORQUE_LIMIT))
  parser.add_argument("--observe", choices=("real", "hidden"), default="hidden", help="Qué ve la marcha en brazos y cuello: lo real o la postura de pie")
  parser.add_argument("--robots-per-case", type=int, default=64)
  args = parser.parse_args()

  cases = ["quieto", "mirar"] + [f"{side}_{label}" for side in SIDES for label in POINTING]
  n = len(cases) * args.robots_per_case
  total = WALK_S + SETTLE_S + 2 * MOVE_S + HOLD_S + END_S
  skills = Skills(n, total + 1.0, args.vin, {"walk": args.checkpoint}, hide_upper=args.observe == "hidden")
  env, u = skills.env, skills.env.unwrapped
  robot, model, device = u.scene["robot"], u.sim.mj_model, u.device
  joints = list(robot.joint_names)
  upper = upper_joints(joints)
  neck = joints.index("neck_yaw")
  group = torch.arange(len(cases), device=device).repeat_interleave(args.robots_per_case)
  pose = torch.zeros(n, len(joints), device=device)
  aim = torch.zeros(n, 3, device=device)
  arm_body = torch.zeros(n, dtype=torch.long, device=device)
  for c, case in enumerate(cases):
    if case in ("quieto", "mirar"):
      continue
    side, label = case.split("_", 1)
    for joint in ("shoulder_pitch", "shoulder_roll"):
      index = joints.index(f"{side}_{joint}")
      pose[group == c, index] = POINTING[label].get(joint, 0.0)
    pitch, roll = (torch.tensor(POINTING[label].get(k, 0.0)) for k in ("shoulder_pitch", "shoulder_roll"))
    lateral = roll.sin() if side == "left" else -roll.sin()
    aim[group == c] = torch.stack([-pitch.sin() * roll.cos(), lateral, -pitch.cos() * roll.cos()]).to(device)
    arm_body[group == c] = robot.body_names.index(f"{side}_arm")
  pointing, looking = group >= 2, group == 1

  size = len(joints)
  floor = torch.tensor([g for g in range(model.ngeom) if model.geom_type[g] == mujoco.mjtGeom.mjGEOM_PLANE], device=device)
  soles = torch.tensor([g for g in range(model.ngeom) if model.geom(g).name.endswith("_planta")], device=device)
  feet = [robot.find_sites([f"{side}_sole"])[0][0] for side in SIDES]

  zeros = lambda: torch.zeros(n, device=device)
  flag = lambda: torch.zeros(n, dtype=torch.bool, device=device)
  fallen, other_floor, self_touch = flag(), flag(), flag()
  tilt, turn, slip, aim_error, neck_error = zeros(), zeros(), zeros(), zeros(), zeros()
  torque = torch.zeros(n, size, device=device)
  walk, settle, move, hold, end = (round(s / u.step_dt) for s in (WALK_S, SETTLE_S, MOVE_S, HOLD_S, END_S))
  look_steps = round(1.0 / u.step_dt)
  obs = env.get_observations()
  with torch.inference_mode():
    for step in range(walk + settle + 2 * move + hold + end):
      t = step - walk - settle
      skills.walk(FORWARD_M_S if step < walk else 0.0)
      if t == 0:
        gravity, heading, sole_xy = robot.data.projected_gravity_b.clone(), robot.data.heading_w.clone(), robot.data.site_pos_w[:, feet, :2].clone()
      phase = t // look_steps
      if t >= 0:
        skills.upper_goal = pose.clone() if t < move + hold else torch.zeros_like(pose)
        skills.upper_goal[looking, neck] = LOOK[min(phase, len(LOOK) - 1)]
      obs, _, dones, _ = env.step(skills.act(obs))
      fallen |= dones.bool()
      if t < 0:
        continue
      cosine = (robot.data.projected_gravity_b * gravity).sum(dim=1).clamp(-1.0, 1.0)
      tilt = torch.maximum(tilt, torch.acos(cosine))
      turn = torch.maximum(turn, torch.remainder(robot.data.heading_w - heading + torch.pi, 2 * torch.pi).sub(torch.pi).abs())
      slip = torch.maximum(slip, (robot.data.site_pos_w[:, feet, :2] - sole_xy).norm(dim=2).max(dim=1).values)
      contact = u.sim.data.contact
      geom = contact.geom.long()
      active = (torch.arange(geom.shape[0], device=device) < u.sim.data.nacon[0]) & (contact.dist < 0.0)
      first, second = torch.isin(geom[:, 0], floor), torch.isin(geom[:, 1], floor)
      other = torch.where(first, geom[:, 1], geom[:, 0])
      other_floor[contact.worldid[active & (first | second) & ~torch.isin(other, soles)].long()] = True
      self_touch[contact.worldid[active & ~first & ~second].long()] = True
      if move <= t < move + hold:
        torque += robot.data.actuator_force.abs() / hold
      if move + hold // 2 <= t < move + hold:
        down = torch.zeros(n, 3, device=device)
        down[:, 2] = -1.0
        world = quat_apply(robot.data.body_link_quat_w[torch.arange(n, device=device), arm_body], down)
        c, s = torch.cos(robot.data.heading_w), torch.sin(robot.data.heading_w)
        local = torch.stack([c * world[:, 0] + s * world[:, 1], -s * world[:, 0] + c * world[:, 1], world[:, 2]], dim=1)
        aim_error += torch.acos((local * aim).sum(dim=1).clamp(-1.0, 1.0)) / (hold - hold // 2)
      if (t + 1) % look_steps == 0 and phase < len(LOOK):
        neck_error = torch.maximum(neck_error, (robot.data.joint_pos[:, neck] - LOOK[phase]).abs())
  use = (torque / stall_torque_nm(args.vin))[:, upper].max(dim=1).values
  ok = ~fallen & (tilt <= TILT_MAX_RAD)
  ok &= ~pointing | (~other_floor & ~self_touch & (aim_error <= AIM_MAX_RAD) & (use <= TORQUE_LIMIT[args.vin]))
  ok &= ~looking | ((neck_error <= NECK_ERROR_MAX_RAD) & (turn < TURN_MAX_RAD) & (slip < SLIP_MAX_M))
  p95 = lambda x, m: round(float(torch.quantile(x[m], 0.95)), 5)
  share = lambda x, m: round(float(x[m].float().mean()), 4)
  results = {}
  for c, case in enumerate(cases):
    m = group == c
    results[case] = {
      "fraction_ok": share(ok, m), "passes": share(ok, m) >= FRACTION_MIN, "fraction_not_fallen": share(~fallen, m), "tilt_change_p95_rad": p95(tilt, m),
      "trunk_turn_p95_rad": p95(turn, m), "feet_move_p95_m": p95(slip, m), "fraction_other_part_on_floor": share(other_floor, m),
      "fraction_parts_touching": share(self_touch, m), "upper_joint_torque_over_stall_p95": p95(use, m),
      "aim_error_p95_rad": p95(aim_error, m) if case not in ("quieto", "mirar") else None, "neck_error_p95_rad": p95(neck_error, m) if case == "mirar" else None,
    }
  result = {
    "checkpoint": args.checkpoint.name, "vin_v": args.vin, "observe": args.observe, "robots_per_case": args.robots_per_case,
    "criteria": {
      "fraction_min": FRACTION_MIN, "tilt_change_max_rad": TILT_MAX_RAD, "aim_error_max_rad": AIM_MAX_RAD, "torque_over_stall_max": TORQUE_LIMIT[args.vin],
      "neck_error_max_rad": NECK_ERROR_MAX_RAD, "trunk_turn_max_rad": TURN_MAX_RAD, "feet_move_max_m": SLIP_MAX_M,
    },
    "passes": all(r["passes"] for k, r in results.items() if k != "quieto"), "cases": results,
  }
  path = RESULTS / f"training_point_and_look_{args.name}_{args.observe}_{args.vin}V.json"
  path.write_text(json.dumps(result, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
  for case, r in results.items():
    print("RES", case, *(f"{k}={v}" for k, v in r.items() if v is not None))


if __name__ == "__main__":
  main()
