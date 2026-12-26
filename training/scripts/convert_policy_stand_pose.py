"""Convierte un punto de control entrenado con la postura de partida a cero para que haga lo mismo con la postura de pie de verdad.

Hasta el 26 dic 2026 un error dejaba a cero la postura por defecto (robot.py). La postura por defecto es el centro de las acciones y de las posiciones
observadas, así que cambiarla solo las desplaza: basta con mover la media de la normalización y el sesgo de la última capa. La política convertida pide los
mismos ángulos ante el mismo robot. El script lo comprueba con observaciones al azar.

Uso (desde training/):
    .venv/Scripts/python.exe scripts/convert_policy_stand_pose.py --checkpoint policies/<modelo>.pt --task Mjlab-GetUp-Danny --output policies/<nuevo>.pt
"""

from __future__ import annotations

import argparse
import copy
from pathlib import Path

import torch
from mjlab.envs import ManagerBasedRlEnv

from danny_training.evaluation import eval_env_cfg


def forward(state: dict, obs: torch.Tensor) -> torch.Tensor:
  x = (obs - state["obs_normalizer._mean"]) / (state["obs_normalizer._std"] + 1e-2)
  for layer in (0, 2, 4, 6):
    x = x @ state[f"mlp.{layer}.weight"].T + state[f"mlp.{layer}.bias"]
    if layer != 6:
      x = torch.nn.functional.elu(x)
  return x


def main() -> None:
  parser = argparse.ArgumentParser()
  parser.add_argument("--checkpoint", required=True, type=Path)
  parser.add_argument("--task", required=True)
  parser.add_argument("--output", required=True, type=Path)
  args = parser.parse_args()

  env = ManagerBasedRlEnv(cfg=eval_env_cfg(1, 1.0, 7.4, task=args.task), device="cuda:0" if torch.cuda.is_available() else "cpu")
  pose = env.scene["robot"].data.default_joint_pos[0].cpu()
  assert pose.abs().max() > 0.5, "la postura por defecto sigue a cero"
  shift = {"joint_pos": pose, "actions": pose / env.cfg.actions["joint_pos"].scale}
  manager = env.observation_manager

  saved = torch.load(args.checkpoint, map_location="cpu", weights_only=False)
  assert "stand_pose_converted" not in (saved["infos"] or {}), "este punto de control ya está convertido"
  new = copy.deepcopy(saved)
  shifts = {}
  for group in ("actor", "critic"):
    names, sizes = manager.active_terms[group], [int(torch.tensor(d).prod()) for d in manager.group_obs_term_dim[group]]
    state = new[f"{group}_state_dict"]
    assert sum(sizes) == state["obs_normalizer._mean"].shape[1], f"{group}: {dict(zip(names, sizes))}"
    delta, start = torch.zeros(sum(sizes)), 0
    for name, size in zip(names, sizes):
      if name in shift:
        delta[start : start + size] = shift[name]
      start += size
    state["obs_normalizer._mean"] = state["obs_normalizer._mean"] - delta
    shifts[group] = delta
  new["actor_state_dict"]["mlp.6.bias"] = new["actor_state_dict"]["mlp.6.bias"] - shift["actions"]
  new["infos"] = {**(saved["infos"] or {}), "stand_pose_converted": True}

  obs = torch.randn(4096, len(shifts["actor"]))
  old_action = forward(saved["actor_state_dict"], obs)
  new_action = forward(new["actor_state_dict"], obs - shifts["actor"])
  error = float((old_action - (new_action + shift["actions"])).abs().max())
  assert error < 1e-3, f"la conversión cambia la acción: {error}"
  torch.save(new, args.output)
  print(f"{args.output}: error máximo de la acción {error:.1e}")


if __name__ == "__main__":
  main()
