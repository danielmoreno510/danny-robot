"""Configuración de PPO para la marcha de Danny."""

from __future__ import annotations

import os
from dataclasses import dataclass
from typing import Any

from mjlab.rl import RslRlModelCfg, RslRlOnPolicyRunnerCfg, RslRlPpoAlgorithmCfg


# Peso de la pérdida que pide a la política hacer lo mismo en espejo (symmetry.py); 0 = sin ella. Solo con las observaciones de la marcha.
MIRROR_LOSS = float(os.environ.get("DANNY_MIRROR_LOSS", "0"))

# Premio a explorar: cuanto mayor, más ruido en las acciones durante el entrenamiento.
ENTROPY_COEF = float(os.environ.get("DANNY_ENTROPY_COEF", "0.01"))


@dataclass
class DannyPpoAlgorithmCfg(RslRlPpoAlgorithmCfg):
  """PPO de mjlab con la opción de simetría de rsl-rl, que mjlab no expone."""

  symmetry_cfg: Any = None


def danny_flat_ppo_runner_cfg() -> RslRlOnPolicyRunnerCfg:
  """Runner PPO con la misma arquitectura que la referencia de mjlab para humanoides."""
  return RslRlOnPolicyRunnerCfg(
    actor=RslRlModelCfg(
      hidden_dims=(512, 256, 128),
      activation="elu",
      obs_normalization=True,
      distribution_cfg={"class_name": "GaussianDistribution", "init_std": 0.5, "std_type": "scalar"},
    ),
    critic=RslRlModelCfg(hidden_dims=(512, 256, 128), activation="elu", obs_normalization=True),
    algorithm=DannyPpoAlgorithmCfg(
      value_loss_coef=1.0,
      use_clipped_value_loss=True,
      clip_param=0.2,
      entropy_coef=ENTROPY_COEF,
      num_learning_epochs=5,
      num_mini_batches=4,
      learning_rate=1.0e-3,
      schedule="adaptive",
      gamma=0.99,
      lam=0.95,
      desired_kl=0.01,
      max_grad_norm=1.0,
      symmetry_cfg={
        "use_data_augmentation": False,
        "use_mirror_loss": True,
        "mirror_loss_coeff": MIRROR_LOSS,
        "data_augmentation_func": "danny_training.symmetry:mirror_left_right",
      }
      if MIRROR_LOSS > 0
      else None,
    ),
    experiment_name="danny_walk",
    save_interval=50,
    num_steps_per_env=24,
    max_iterations=30_000,
  )
