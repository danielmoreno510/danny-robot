"""Patada con el pie derecho (M3): al recibir la orden, la política pasa el peso al pie izquierdo, levanta el derecho, lo lanza y vuelve a quedarse de pie.

La referencia son posturas clave unidas por interpolación suave, con los tiempos de `KEYFRAMES`. Las fases son las de `analysis/check_motions.py`, pero desde la
postura de pie de la marcha (rodilla 1,15 rad) en vez de piernas rectas. La política ve la fase (de 0 a 1) y si la patada está en curso.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import mujoco
import torch
from mjlab.entity import Entity
from mjlab.envs import ManagerBasedRlEnv, ManagerBasedRlEnvCfg
from mjlab.envs.mdp.observations import generated_commands
from mjlab.managers.command_manager import CommandTerm, CommandTermCfg
from mjlab.managers.observation_manager import ObservationTermCfg
from mjlab.managers.reward_manager import RewardTermCfg
from mjlab.managers.scene_entity_config import SceneEntityCfg

from danny_training import env_cfgs, mdp as danny_mdp
from danny_training.robot import KNEE_RAD, SIDES, get_danny_spec

KICK_ARM = {"right_shoulder_roll": 0.4}  # el brazo del lado que patea, abierto: si no, la cadera roll lo empuja (check_motions.py).
LIFTED = {"right_hip_pitch": -1.0, "right_knee": 2.0, "right_ankle_pitch": -1.0}
KICKED = {"right_hip_pitch": -1.4, "right_knee": 0.7, "right_ankle_pitch": -0.1}


def _stand() -> dict[str, float]:
  return {f"{side}_{joint}": angle for side in SIDES for joint, angle in (("hip_pitch", -KNEE_RAD / 2), ("knee", KNEE_RAD), ("ankle_pitch", -KNEE_RAD / 2))}


class Kinematics:
  """Centro de masas y pies en una postura, en el sistema de la suela izquierda (la de apoyo)."""

  def __init__(self) -> None:
    self.model = get_danny_spec().compile()
    self.data = mujoco.MjData(self.model)

  def measure(self, angles: dict[str, float]) -> tuple[list[float], list[float]]:
    model, data = self.model, self.data
    data.qpos[:] = 0.0
    data.qpos[3] = 1.0
    for joint, angle in angles.items():
      data.qpos[model.jnt_qposadr[model.joint(joint).id]] = angle
    mujoco.mj_fwdPosition(model, data)
    foot = data.geom_xmat[model.geom("choque left_planta").id].reshape(3, 3)
    origin = data.site_xpos[model.site("left_sole").id]
    com = foot.T @ (data.subtree_com[model.body("torso").id] - origin)
    other = foot.T @ (data.site_xpos[model.site("right_sole").id] - origin)
    return com.tolist(), other.tolist()

  def over_left_foot(self, extra: dict[str, float]) -> dict[str, float]:
    """`extra` con las caderas y los tobillos roll que llevan el centro de masas sobre el pie izquierdo, con ese pie plano."""

    def angles(roll: float) -> dict[str, float]:
      return extra | {"left_hip_roll": roll, "left_ankle_roll": -roll, "right_hip_roll": -roll, "right_ankle_roll": roll}

    low, high = -0.6, 0.6
    start = self.measure(angles(low))[0][1]
    assert start * self.measure(angles(high))[0][1] < 0, "la cadera roll no lleva el centro de masas sobre el pie"
    for _ in range(40):
      middle = (low + high) / 2
      low, high = (middle, high) if self.measure(angles(middle))[0][1] * start > 0 else (low, middle)
    return angles(low)


def _keyframes() -> tuple[tuple[float, dict[str, float]], ...]:
  """(instante en s, postura). Entre dos, interpolación suave."""
  kinematics, stand = Kinematics(), _stand()
  shift = kinematics.over_left_foot(stand | KICK_ARM)
  lifted = kinematics.over_left_foot(stand | KICK_ARM | LIFTED)
  kicked = kinematics.over_left_foot(stand | KICK_ARM | KICKED)
  return ((0.0, stand), (1.0, shift), (1.3, shift), (1.8, lifted), (2.1, lifted), (2.35, kicked), (2.55, kicked), (2.95, lifted), (3.4, shift), (3.6, shift), (4.6, stand))


KEYFRAMES = _keyframes()
DURATION_S = KEYFRAMES[-1][0]
AIR_S = (1.65, 3.05)  # entre estos instantes el pie derecho va en el aire.
KICK_S = 2.45  # centro de la patada.
_STEP_S = 0.02


def _table(joint_names: list[str], device: str) -> torch.Tensor:
  """Postura de referencia (instantes, articulaciones) cada 20 ms."""
  rows = []
  for i in range(int(round(DURATION_S / _STEP_S)) + 1):
    t = min(i * _STEP_S, DURATION_S)
    k = next(k for k in range(1, len(KEYFRAMES)) if t <= KEYFRAMES[k][0] + 1e-9)
    (t0, a), (t1, b) = KEYFRAMES[k - 1], KEYFRAMES[k]
    w = (1.0 - math.cos(math.pi * (t - t0) / (t1 - t0))) / 2.0
    rows.append([a.get(j, 0.0) + (b.get(j, 0.0) - a.get(j, 0.0)) * w for j in joint_names])
  return torch.tensor(rows, device=device)


class KickCommand(CommandTerm):
  """Fase de la patada: `time` en segundos desde la orden, o negativo si está de pie esperando. La orden visible es (fase de 0 a 1, en curso)."""

  cfg: KickCommandCfg

  def __init__(self, cfg: KickCommandCfg, env: ManagerBasedRlEnv):
    super().__init__(cfg, env)
    self.time = torch.full((self.num_envs,), -1.0, device=self.device)
    self.table = _table(list(env.scene["robot"].joint_names), self.device)

  @property
  def active(self) -> torch.Tensor:
    return self.time >= 0.0

  @property
  def command(self) -> torch.Tensor:
    return torch.stack([self.time.clamp(min=0.0) / DURATION_S, self.active.float()], dim=1)

  @property
  def reference(self) -> torch.Tensor:
    return self.table[(self.time.clamp(min=0.0) / _STEP_S).round().long().clamp(max=len(self.table) - 1)]

  @property
  def in_air(self) -> torch.Tensor:
    return (self.time >= AIR_S[0]) & (self.time <= AIR_S[1])

  def trigger(self, env_ids: torch.Tensor | slice) -> None:
    self.time[env_ids] = 0.0

  def reset(self, env_ids: torch.Tensor | slice | None = None):
    extras = super().reset(env_ids)
    self.time[slice(None) if env_ids is None else env_ids] = -1.0  # cada episodio empieza de pie, esperando.
    return extras

  def _update_metrics(self) -> None:
    pass

  def _resample_command(self, env_ids: torch.Tensor) -> None:
    self.trigger(env_ids)

  def _update_command(self) -> None:
    moving = self.active
    self.time[moving] += self._env.step_dt
    self.time[self.time > DURATION_S] = -1.0


@dataclass(kw_only=True)
class KickCommandCfg(CommandTermCfg):
  resampling_time_range: tuple[float, float] = (DURATION_S + 0.5, DURATION_S + 2.5)

  def build(self, env: ManagerBasedRlEnv) -> KickCommand:
    return KickCommand(self, env)


def _kick(env: ManagerBasedRlEnv) -> KickCommand:
  return env.command_manager.get_term("kick")


def track_joints(env: ManagerBasedRlEnv, std: float) -> torch.Tensor:
  return torch.exp(-(env.scene["robot"].data.joint_pos - _kick(env).reference).square().sum(dim=1) / std**2)


def track_kicking_leg(env: ManagerBasedRlEnv, std: float, asset_cfg: SceneEntityCfg) -> torch.Tensor:
  """Precisión de cadera, rodilla y tobillo de la pierna que patea, para que no se quede en levantar el pie."""
  ids = asset_cfg.joint_ids
  return torch.exp(-(env.scene["robot"].data.joint_pos[:, ids] - _kick(env).reference[:, ids]).square().sum(dim=1) / std**2)


def feet_as_planned(env: ManagerBasedRlEnv, sensor_name: str) -> torch.Tensor:
  """1 si el pie izquierdo apoya y el derecho está en el aire o en el suelo según toque."""
  found = env.scene[sensor_name].data.found.reshape(env.num_envs, -1)[:, :2] > 0
  return (found[:, 0] & (found[:, 1] != _kick(env).in_air)).float()


def trunk_upright(env: ManagerBasedRlEnv, std: float) -> torch.Tensor:
  return torch.exp(-env.scene["robot"].data.projected_gravity_b[:, :2].square().sum(dim=1) / std**2)


def support_foot_slip(env: ManagerBasedRlEnv, asset_cfg: SceneEntityCfg) -> torch.Tensor:
  robot: Entity = env.scene["robot"]
  return robot.data.site_lin_vel_w[:, asset_cfg.site_ids[0], :2].square().sum(dim=1)


def danny_kick_env_cfg(play: bool = False) -> ManagerBasedRlEnvCfg:
  """Tarea de la patada. Parte de la de marcha (robot, suelo, aleatorización y empujones) con la orden de velocidad siempre a cero."""
  cfg = env_cfgs.danny_flat_env_cfg(play=play)
  if not play:
    cfg.episode_length_s = 20.0
  cfg.commands.pop("gait")
  cfg.commands["twist"].rel_standing_envs = 1.0
  cfg.commands["kick"] = KickCommandCfg()
  for group in ("actor", "critic"):
    cfg.observations[group].terms.pop("gait_clock")
    cfg.observations[group].terms["kick"] = ObservationTermCfg(func=generated_commands, params={"command_name": "kick"})

  keep = {name: cfg.rewards[name] for name in ("dof_pos_limits", "action_rate_l2", "leg_torque_excess", "body_ang_vel")}
  keep["dof_pos_limits"].weight = -1.0
  keep["leg_torque_excess"].weight = -20.0
  keep["leg_torque_excess"].params["limit_nm"] = 0.45
  cfg.rewards = keep | {
    "track_joints": RewardTermCfg(func=track_joints, weight=3.0, params={"std": 1.0}),
    "track_kicking_leg": RewardTermCfg(
      func=track_kicking_leg,
      weight=2.0,
      params={"std": 0.4, "asset_cfg": SceneEntityCfg("robot", joint_names=("right_hip_pitch", "right_knee", "right_ankle_pitch"))},
    ),
    "feet_as_planned": RewardTermCfg(func=feet_as_planned, weight=2.0, params={"sensor_name": "feet_ground_contact"}),
    "trunk_upright": RewardTermCfg(func=trunk_upright, weight=2.0, params={"std": 0.2}),
    "support_foot_slip": RewardTermCfg(func=support_foot_slip, weight=-1.0, params={"asset_cfg": SceneEntityCfg("robot", site_names=("left_sole",))}),
  }
  return cfg
