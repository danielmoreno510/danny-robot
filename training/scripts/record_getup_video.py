"""Graba vídeos cortos de la política de levantarse en simulación: un robot por inicio (boca abajo y boca arriba), sin ayuda y sin empujones.

Un MP4 por inicio en `results/videos/`, de `--seconds` s (12 por defecto), a la tensión fija `--vin`.

Uso (desde training/):
  .venv/Scripts/python.exe scripts/record_getup_video.py --checkpoint policies/levantarse_a_model_2999.pt --name levantarse_a --vin 7.4
"""

from __future__ import annotations

import argparse
from pathlib import Path

import imageio.v2 as imageio
import torch

from danny_training.evaluation import RESULTS, eval_env_cfg, load_policy

GETUP_TASK = "Mjlab-GetUp-Danny"
STARTS = (("boca_abajo", 1.0), ("boca_arriba", 0.0))
MAX_BYTES = 25 * 1024 * 1024


def main() -> None:
  parser = argparse.ArgumentParser()
  parser.add_argument("--checkpoint", required=True, type=Path)
  parser.add_argument("--name", required=True, help="Prefijo de los vídeos en results/videos/")
  parser.add_argument("--vin", type=float, default=7.4)
  parser.add_argument("--seconds", type=float, default=12.0)
  args = parser.parse_args()

  out_dir = RESULTS / "videos"
  out_dir.mkdir(parents=True, exist_ok=True)
  for label, prone_fraction in STARTS:
    cfg = eval_env_cfg(1, args.seconds + 1.0, args.vin, task=GETUP_TASK)
    cfg.events["reset_lying"].params["prone_fraction"] = prone_fraction
    env, policy = load_policy(cfg, args.checkpoint, render_mode="rgb_array", task=GETUP_TASK)
    path = out_dir / f"{args.name}_{label}.mp4"
    obs = env.get_observations()
    with imageio.get_writer(path, fps=int(round(env.unwrapped.metadata["render_fps"])), macro_block_size=1) as writer, torch.inference_mode():
      for _ in range(int(args.seconds / env.unwrapped.step_dt)):
        obs, _, _, _ = env.step(policy(obs))
        writer.append_data(env.unwrapped.render())
    env.close()
    size = path.stat().st_size
    print(f"{path.name}: {size / 1e6:.2f} MB {'OK' if size < MAX_BYTES else 'DEMASIADO GRANDE'}", flush=True)


if __name__ == "__main__":
  main()
