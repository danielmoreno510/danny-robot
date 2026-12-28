"""Graba en results/videos/ a Danny haciendo seguidos los movimientos de M1, M3, M4 y M5: andar, cuclillas, andar, patada, señalar con cada brazo y mirar.

Uso (desde training/):
    .venv/Scripts/python.exe scripts/record_sequence_video.py --name secuencia --vin 7.4
"""

from __future__ import annotations

import argparse

import imageio.v2 as imageio
import torch

from danny_training import kick
from danny_training.evaluation import RESULTS
from danny_training.skills import Skills

FORWARD_M_S = 0.117
UP = {"shoulder_pitch": -1.6, "shoulder_roll": 0.0}
SIDE = {"shoulder_pitch": 0.0, "shoulder_roll": 1.5}
# (qué hace, política, segundos)
SEQUENCE = (
  ("andar", "walk", 3.0), ("parar", "walk", 1.0), ("asentar", "squat", 1.0), ("bajar", "squat", 3.0), ("subir", "squat", 3.0), ("quieto", "walk", 1.0),
  ("andar", "walk", 3.0), ("parar", "walk", 1.0), ("asentar", "kick", 1.0), ("patada", "kick", kick.DURATION_S + 0.5), ("quieto", "walk", 1.5),
)
# (ángulos pedidos, segundos), con la marcha parada; lo que no se nombra vuelve abajo o al frente.
UPPER = (
  ({f"left_{k}": v for k, v in UP.items()}, 2.5), ({f"right_{k}": v for k, v in SIDE.items()}, 2.5), ({}, 1.0),
  ({"neck_yaw": 1.4}, 1.2), ({"neck_yaw": -1.4}, 1.5), ({}, 1.5),
)


def main() -> None:
  parser = argparse.ArgumentParser()
  parser.add_argument("--name", required=True, help="Nombre del vídeo en results/videos/")
  parser.add_argument("--vin", type=float, default=7.4)
  args = parser.parse_args()

  skills = Skills(1, sum(s for *_, s in SEQUENCE) + sum(s for _, s in UPPER) + 2.0, args.vin, render_mode="rgb_array")
  env, u = skills.env, skills.env.unwrapped
  joints = list(u.scene["robot"].joint_names)
  path = RESULTS / "videos" / f"{args.name}.mp4"
  fell = False
  obs = env.get_observations()
  with imageio.get_writer(path, fps=int(round(u.metadata["render_fps"])), macro_block_size=1) as writer, torch.inference_mode():
    for label, kind, seconds in SEQUENCE:
      skills.switch(kind)
      skills.walk(FORWARD_M_S if label == "andar" else 0.0)
      skills.depth.goal[:] = float(label == "bajar")
      if label == "patada":
        skills.kicking.trigger(slice(None))
      for _ in range(round(seconds / u.step_dt)):
        obs, _, dones, _ = env.step(skills.act(obs))
        fell |= bool(dones.any())
        writer.append_data(u.render())
    for angles, seconds in UPPER:
      skills.upper_goal[:] = 0.0
      for name, angle in angles.items():
        skills.upper_goal[:, joints.index(name)] = angle
      for _ in range(round(seconds / u.step_dt)):
        obs, _, dones, _ = env.step(skills.act(obs))
        fell |= bool(dones.any())
        writer.append_data(u.render())
  env.close()
  print(f"{path.name}: {path.stat().st_size / 1e6:.2f} MB; {'SE CAE' if fell else 'no se cae'}")


if __name__ == "__main__":
  main()
