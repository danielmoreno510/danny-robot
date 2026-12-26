"""Graba en results/videos/ a Danny dando dos patadas con el pie derecho.

Uso (desde training/, con DANNY_SELF_COLLISION=1):
    .venv/Scripts/python.exe scripts/record_kick_video.py --checkpoint policies/<modelo>.pt --name <nombre> --vin 7.4
"""

from __future__ import annotations

import argparse
from pathlib import Path

import imageio.v2 as imageio
import torch

from danny_training import kick
from danny_training.evaluation import RESULTS, eval_env_cfg, load_policy

KICK_TASK = "Mjlab-Kick-Danny"
KICKS, WAIT_S = 2, 1.0


def main() -> None:
  parser = argparse.ArgumentParser()
  parser.add_argument("--checkpoint", required=True, type=Path)
  parser.add_argument("--name", required=True, help="Nombre del vídeo en results/videos/")
  parser.add_argument("--vin", type=float, default=7.4)
  args = parser.parse_args()

  period = WAIT_S + kick.DURATION_S
  cfg = eval_env_cfg(1, KICKS * period + 2.0, args.vin, task=KICK_TASK)
  cfg.commands["kick"].resampling_time_range = (1e6, 1e6)
  env, policy = load_policy(cfg, args.checkpoint, render_mode="rgb_array", task=KICK_TASK)
  u = env.unwrapped
  command = u.command_manager.get_term("kick")
  command.time[:] = -1.0
  triggers = {int((k * period + WAIT_S) / u.step_dt) for k in range(KICKS)}
  path = RESULTS / "videos" / f"{args.name}.mp4"
  path.parent.mkdir(parents=True, exist_ok=True)
  obs = env.get_observations()
  with imageio.get_writer(path, fps=int(round(u.metadata["render_fps"])), macro_block_size=1) as writer, torch.inference_mode():
    for step in range(int((KICKS * period + 1.0) / u.step_dt)):
      if step in triggers:
        command.trigger(slice(None))
      obs, _, _, _ = env.step(policy(obs))
      writer.append_data(u.render())
  env.close()
  print(f"{path.name}: {path.stat().st_size / 1e6:.2f} MB")


if __name__ == "__main__":
  main()
