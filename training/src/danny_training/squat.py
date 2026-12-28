"""Agacharse y sentarse en cuclillas (M3): la política sigue una orden de profundidad, de 0 (de pie) a 1 (en cuclillas), y vuelve a ponerse de pie.

En este robot sentarse es ponerse en cuclillas con las plantas en el suelo (documentation/robot-model.md), así que es la misma tarea que agacharse.
Para cada profundidad, la postura de referencia sale de la cinemática del modelo: pies planos, tronco lo más recto posible y centro de masas
que pasa de donde está de pie al centro de la planta. La orden que ve la política ya viene suavizada (`RATE_PER_S`): en el robot hay que suavizarla igual.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import mujoco
import numpy as np
import torch
from mjlab.entity import Entity
from mjlab.envs import ManagerBasedRlEnv, ManagerBasedRlEnvCfg
from mjlab.envs.mdp.observations import generated_commands
from mjlab.managers.command_manager import CommandTerm, CommandTermCfg
from mjlab.managers.observation_manager import ObservationTermCfg
from mjlab.managers.reward_manager import RewardTermCfg
from mjlab.managers.scene_entity_config import SceneEntityCfg

from danny_training import env_cfgs, mdp as danny_mdp
from danny_training.robot import KNEE_RAD, PELVIS_SITE, SIDES, get_danny_spec

# Los topes son rodilla 2,4 y tobillo -1,05; se deja margen para no trabajar contra ellos (estimación). Con 2,4 y -1,05 la postura también existe.
DEEPEST_KNEE_RAD = 2.2
ANKLE_LIMIT_RAD = -1.0
RATE_PER_S = 0.6  # de 0 a 1 en 1,7 s (estimación).
_POINTS = 11


def _reference_table() -> dict[str, tuple[float, ...]]:
  """Cadera, rodilla, tobillo, altura de la pelvis y gravedad en el tronco (componente x) para cada profundidad de la rejilla."""
  model = get_danny_spec().compile()
  data = mujoco.MjData(model)
  sole, pelvis, plant, torso = model.site("left_sole").id, model.site(PELVIS_SITE).id, model.geom("choque left_planta").id, model.body("torso").id

  def pose(hip: float, knee: float, ankle: float) -> tuple[float, float, float]:
    data.qpos[:] = 0.0
    data.qpos[3] = 1.0
    for side in SIDES:
      for joint, angle in (("hip_pitch", hip), ("knee", knee), ("ankle_pitch", ankle)):
        data.qpos[model.jnt_qposadr[model.joint(f"{side}_{joint}").id]] = angle
    mujoco.mj_fwdPosition(model, data)
    foot = data.geom_xmat[plant].reshape(3, 3)
    com = foot.T @ (data.subtree_com[torso] - data.site_xpos[sole])
    height = foot.T @ (data.site_xpos[pelvis] - data.site_xpos[sole])
    return float(com[0]), float(height[2]), float(-foot[0, 2])

  def solve(function, low: float, high: float) -> float:
    start = function(low)
    assert start * function(high) <= 0, "la postura en cuclillas no tiene solución en el rango"
    for _ in range(40):
      middle = (low + high) / 2
      low, high = (middle, high) if function(middle) * start > 0 else (low, middle)
    return low

  stand_com = pose(-KNEE_RAD / 2, KNEE_RAD, -KNEE_RAD / 2)[0]
  table: dict[str, list[float]] = {"hip_pitch": [], "knee": [], "ankle_pitch": [], "pelvis_z": [], "gravity_x": []}
  for depth in np.linspace(0.0, 1.0, _POINTS):
    knee = KNEE_RAD + depth * (DEEPEST_KNEE_RAD - KNEE_RAD)
    com = (1.0 - depth) * stand_com
    ankle = solve(lambda a: pose(-(knee + a), knee, a)[0] - com, -1.5, 0.3)
    hip = -(knee + ankle)
    if ankle < ANKLE_LIMIT_RAD:
      ankle = ANKLE_LIMIT_RAD
      hip = solve(lambda h: pose(h, knee, ankle)[0] - com, -1.8, -0.2)
    _, height, gravity_x = pose(hip, knee, ankle)
    for key, value in zip(table, (hip, knee, ankle, height, gravity_x)):
      table[key].append(float(value))
  return {key: tuple(values) for key, values in table.items()}


TABLE = _reference_table()


def reference(depth: torch.Tensor, key: str) -> torch.Tensor:
  """Interpolación lineal de una columna de `TABLE` en la profundidad pedida (de 0 a 1)."""
  values = torch.tensor(TABLE[key], device=depth.device)
  position = depth.clamp(0.0, 1.0) * (_POINTS - 1)
  low = position.floor().long().clamp(max=_POINTS - 2)
  return values[low] + (values[low + 1] - values[low]) * (position - low)


class DepthCommand(CommandTerm):
  """Profundidad de 0 a 1, una por robot. `goal` es la pedida y `command` la suavizada, que es la que ve la política."""

  cfg: DepthCommandCfg

  def __init__(self, cfg: DepthCommandCfg, env: ManagerBasedRlEnv):
    super().__init__(cfg, env)
    self.goal = torch.zeros(self.num_envs, 1, device=self.device)
    self.depth = torch.zeros(self.num_envs, 1, device=self.device)

  @property
  def command(self) -> torch.Tensor:
    return self.depth

  def reset(self, env_ids: torch.Tensor | slice | None = None):
    self.depth[slice(None) if env_ids is None else env_ids] = 0.0  # cada episodio empieza de pie.
    return super().reset(env_ids)

  def _update_metrics(self) -> None:
    pass

  def _resample_command(self, env_ids: torch.Tensor) -> None:
    n = len(env_ids)
    kind = torch.rand(n, 1, device=self.device)
    goal = torch.rand(n, 1, device=self.device)
    goal = torch.where(kind < 0.3, torch.zeros_like(goal), goal)
    self.goal[env_ids] = torch.where(kind > 0.7, torch.ones_like(goal), goal)

  def _update_command(self) -> None:
    step = RATE_PER_S * self._env.step_dt
    self.depth += (self.goal - self.depth).clamp(-step, step)


@dataclass(kw_only=True)
class DepthCommandCfg(CommandTermCfg):
  resampling_time_range: tuple[float, float] = (3.0, 6.0)

  def build(self, env: ManagerBasedRlEnv) -> DepthCommand:
    return DepthCommand(self, env)


def _depth(env: ManagerBasedRlEnv) -> torch.Tensor:
  return env.command_manager.get_command("depth")[:, 0]


def reference_joints(robot: Entity, depth: torch.Tensor) -> torch.Tensor:
  """Postura de referencia de las 17 articulaciones: la de pie, con cadera, rodilla y tobillo según la profundidad."""
  target = robot.data.default_joint_pos.clone()
  for index, name in enumerate(robot.joint_names):
    for joint in ("hip_pitch", "knee", "ankle_pitch"):
      if name.endswith(joint):
        target[:, index] = reference(depth, joint)
  return target


def track_joints(env: ManagerBasedRlEnv, std: float) -> torch.Tensor:
  robot: Entity = env.scene["robot"]
  return torch.exp(-(robot.data.joint_pos - reference_joints(robot, _depth(env))).square().sum(dim=1) / std**2)


def track_pelvis_height(env: ManagerBasedRlEnv, std: float, asset_cfg: SceneEntityCfg) -> torch.Tensor:
  height = env.scene["robot"].data.site_pos_w[:, asset_cfg.site_ids[0], 2]
  return torch.exp(-(height - reference(_depth(env), "pelvis_z")).square() / std**2)


def track_trunk_lean(env: ManagerBasedRlEnv, std: float) -> torch.Tensor:
  gravity = env.scene["robot"].data.projected_gravity_b
  return torch.exp(-((gravity[:, 0] - reference(_depth(env), "gravity_x")).square() + gravity[:, 1].square()) / std**2)


def stay_in_place(env: ManagerBasedRlEnv, std: float) -> torch.Tensor:
  return torch.exp(-env.scene["robot"].data.root_com_lin_vel_b[:, :2].square().sum(dim=1) / std**2)


def both_feet_down(env: ManagerBasedRlEnv, sensor_name: str) -> torch.Tensor:
  return (env.scene[sensor_name].data.found.reshape(env.num_envs, -1)[:, :2] > 0).all(dim=1).float()


def danny_squat_env_cfg(play: bool = False) -> ManagerBasedRlEnvCfg:
  """Tarea de agacharse. Parte de la de marcha (robot, suelo, aleatorización y empujones) con la orden de velocidad siempre a cero."""
  cfg = env_cfgs.danny_flat_env_cfg(play=play)
  if not play:
    cfg.episode_length_s = 20.0
  cfg.commands.pop("gait")
  cfg.commands["twist"].rel_standing_envs = 1.0
  cfg.commands["depth"] = DepthCommandCfg()
  for group in ("actor", "critic"):
    cfg.observations[group].terms.pop("gait_clock")
    cfg.observations[group].terms["depth"] = ObservationTermCfg(func=generated_commands, params={"command_name": "depth"})

  keep = {name: cfg.rewards[name] for name in ("dof_pos_limits", "action_rate_l2", "leg_torque_excess", "body_ang_vel")}
  keep["dof_pos_limits"].weight = -1.0
  keep["leg_torque_excess"].weight = -20.0
  keep["leg_torque_excess"].params["limit_nm"] = 0.45
  cfg.rewards = keep | {
    "track_joints": RewardTermCfg(func=track_joints, weight=4.0, params={"std": 1.0}),
    "track_pelvis_height": RewardTermCfg(
      func=track_pelvis_height, weight=2.0, params={"std": 0.01, "asset_cfg": SceneEntityCfg("robot", site_names=(PELVIS_SITE,))}
    ),
    "track_trunk_lean": RewardTermCfg(func=track_trunk_lean, weight=2.0, params={"std": math.sin(0.15)}),
    "stay_in_place": RewardTermCfg(func=stay_in_place, weight=1.0, params={"std": 0.1}),
    "both_feet_down": RewardTermCfg(func=both_feet_down, weight=1.0, params={"sensor_name": "feet_ground_contact"}),
    "feet_slip": RewardTermCfg(
      func=danny_mdp.feet_slip_in_contact,
      weight=-0.5,
      params={"sensor_name": "feet_ground_contact", "asset_cfg": SceneEntityCfg("robot", site_names=env_cfgs.FOOT_SITES)},
    ),
  }
  return cfg
