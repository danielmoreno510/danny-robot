"""Graba en results/videos/ a Danny agachándose: de pie, media profundidad, en cuclillas y otra vez de pie.

Uso (desde training/, con DANNY_SELF_COLLISION=1):
    .venv/Scripts/python.exe scripts/record_squat_video.py --checkpoint policies/<modelo>.pt --name <nombre> --vin 7.4
"""

from __future__ import annotations

import argparse
from pathlib import Path

import imageio.v2 as imageio
import torch

from danny_training.evaluation import RESULTS, eval_env_cfg, load_policy

SQUAT_TASK = "Mjlab-Squat-Danny"
SEQUENCE = ((0.0, 1.5), (0.5, 3.0), (1.0, 4.0), (0.0, 3.5))


def main() -> None:
  parser = argparse.ArgumentParser()
  parser.add_argument("--checkpoint", required=True, type=Path)
  parser.add_argument("--name", required=True, help="Nombre del vídeo en results/videos/")
  parser.add_argument("--vin", type=float, default=7.4)
  args = parser.parse_args()

  cfg = eval_env_cfg(1, sum(s for _, s in SEQUENCE) + 1.0, args.vin, task=SQUAT_TASK)
  cfg.commands["depth"].resampling_time_range = (1e6, 1e6)
  env, policy = load_policy(cfg, args.checkpoint, render_mode="rgb_array", task=SQUAT_TASK)
  u = env.unwrapped
  path = RESULTS / "videos" / f"{args.name}.mp4"
  path.parent.mkdir(parents=True, exist_ok=True)
  obs = env.get_observations()
  with imageio.get_writer(path, fps=int(round(u.metadata["render_fps"])), macro_block_size=1) as writer, torch.inference_mode():
    for depth, seconds in SEQUENCE:
      for _ in range(int(seconds / u.step_dt)):
        u.command_manager.get_term("depth").goal[:] = depth
        obs, _, _, _ = env.step(policy(obs))
        writer.append_data(u.render())
  env.close()
  print(f"{path.name}: {path.stat().st_size / 1e6:.2f} MB")


if __name__ == "__main__":
  main()
