"""Mide si el robot encadena andar, sentarse en cuclillas, andar, dar la patada y andar (M3), cambiando de política sobre la marcha, y guarda el resultado
en results/. Criterio en documentation/transitions.md.

Cada política ve las mismas observaciones salvo las últimas: reloj de marcha, profundidad o fase de la patada. Antes de cada cambio la marcha recibe orden
cero durante `STOP_S`, y en el cambio las acciones de las dos políticas se mezclan durante `--blend` segundos. Con la aleatorización completa y sin empujones.

Uso (desde training/):
    .venv/Scripts/python.exe scripts/measure_transitions.py --name marcha_brazos_b --vin 7.4 [--blend 0]
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import torch

from danny_training import kick, squat
from danny_training.evaluation import RESULTS
from danny_training.skills import BLEND_S, POLICIES, Skills

FORWARD_M_S = 0.117
STOP_S = 1.0
# (tramo, política, duración en s)
SEQUENCE = (
  ("andar", "walk", 4.0), ("parar_1", "walk", STOP_S), ("asentar_1", "squat", 1.0), ("bajar", "squat", 4.0), ("subir", "squat", 3.0), ("quieto_1", "walk", 1.0),
  ("andar_tras_cuclillas", "walk", 4.0), ("parar_2", "walk", STOP_S), ("asentar_2", "kick", 1.0), ("patada", "kick", kick.DURATION_S + 0.5), ("quieto_2", "walk", 1.0),
  ("andar_tras_patada", "walk", 4.0),
)
STRIKE_S = (kick.KICK_S - 0.1, kick.KICK_S + 0.1)
FRACTION_MIN, SPEED_MIN_FRACTION, KNEE_ERROR_MAX_RAD, REACH_MIN_M = 0.95, 0.90, 0.1, 0.06


def main() -> None:
  parser = argparse.ArgumentParser()
  parser.add_argument("--walk", type=Path, default=POLICIES["walk"])
  parser.add_argument("--squat", type=Path, default=POLICIES["squat"])
  parser.add_argument("--kick", type=Path, default=POLICIES["kick"])
  parser.add_argument("--name", required=True)
  parser.add_argument("--vin", type=float, default=7.4)
  parser.add_argument("--num-envs", type=int, default=256)
  parser.add_argument("--blend", type=float, default=BLEND_S, help="Segundos de mezcla entre la política que sale y la que entra; 0 = cambio de golpe")
  args = parser.parse_args()

  policies = {name: getattr(args, name) for name in POLICIES}
  skills = Skills(args.num_envs, sum(s for *_, s in SEQUENCE) + 1.0, args.vin, policies, args.blend)
  env, depth, kicking = skills.env, skills.depth, skills.kicking
  u = env.unwrapped
  robot, n, device = u.scene["robot"], args.num_envs, u.device
  knees = robot.find_joints([".*knee"])[0]
  left, right = (robot.find_sites([f"{side}_sole"])[0][0] for side in ("left", "right"))

  fallen = torch.zeros(n, dtype=torch.bool, device=device)
  reach = torch.full((n,), -1.0, device=device)
  fallen_in, speeds, knee_error = {}, {}, torch.zeros(n, device=device)
  obs = env.get_observations()
  with torch.inference_mode():
    for label, kind, seconds in SEQUENCE:
      steps = round(seconds / u.step_dt)
      walking = label.startswith("andar")
      skills.walk(FORWARD_M_S if walking else 0.0)
      depth.goal[:] = float(label == "bajar")
      if label == "patada":
        kicking.trigger(slice(None))
      skills.switch(kind)
      before, speed, half = fallen.clone(), torch.zeros(n, device=device), steps // 2
      for step in range(steps):
        obs, _, dones, _ = env.step(skills.act(obs))
        fallen |= dones.bool()
        if walking and step >= half:
          speed += robot.data.root_com_lin_vel_b[:, 0] / (steps - half)
        if label == "bajar" and step >= steps - 50:
          target = squat.reference(torch.ones(n, device=device), "knee")
          knee_error += (robot.data.joint_pos[:, knees] - target[:, None]).abs().max(dim=1).values / 50
        if label == "patada" and STRIKE_S[0] <= float(kicking.time[~fallen].max() if (~fallen).any() else -1.0) <= STRIKE_S[1]:
          heading = robot.data.heading_w
          offset = robot.data.site_pos_w[:, right] - robot.data.site_pos_w[:, left]
          reach = torch.maximum(reach, offset[:, 0] * torch.cos(heading) + offset[:, 1] * torch.sin(heading))
      fallen_in[label] = int((fallen & ~before).sum())
      if walking:
        speeds[label] = speed
  standing = ~fallen
  ok = standing & (knee_error <= KNEE_ERROR_MAX_RAD) & (reach >= REACH_MIN_M)
  mean = lambda x: round(float(x[standing].mean()), 4) if standing.any() else None
  walk_speed = {k: mean(v) for k, v in speeds.items()}
  fast = all(v is not None and v >= SPEED_MIN_FRACTION * FORWARD_M_S for v in walk_speed.values())
  share = round(float(ok.float().mean()), 4)
  result = {
    "walk": args.walk.name, "squat": args.squat.name, "kick": args.kick.name, "vin_v": args.vin, "blend_s": args.blend, "robots": n,
    "criteria": {
      "fraction_min": FRACTION_MIN, "knee_error_max_rad": KNEE_ERROR_MAX_RAD, "reach_min_m": REACH_MIN_M,
      "walk_speed_min_m_s": round(SPEED_MIN_FRACTION * FORWARD_M_S, 4),
    },
    "fraction_ok": share, "passes": share >= FRACTION_MIN and fast, "fraction_not_fallen": round(float(standing.float().mean()), 4),
    "falls_by_stage": fallen_in, "walk_speed_mean_m_s": walk_speed, "squat_knee_error_mean_rad": mean(knee_error), "kick_reach_mean_m": mean(reach),
  }
  (RESULTS / f"training_transitions_{args.name}_{args.vin}V.json").write_text(json.dumps(result, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
  print(json.dumps(result, indent=1, ensure_ascii=False))


if __name__ == "__main__":
  main()
