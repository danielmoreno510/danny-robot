"""Encadenar las políticas de marcha, cuclillas y patada en un mismo robot, y mover brazos y cuello mientras la marcha lo mantiene de pie.

Es lo que tiene que hacer el programa del robot: al cambiar de política, mezclar medio segundo las acciones de la que sale y la que entra
(documentation/transitions.md), y con la marcha parada, mandar aparte hombros y cuello y enseñárselos a la política como si
estuvieran en la postura de pie (documentation/point-and-look.md). Sin eso, al parar después de andar la marcha se queda con los brazos levantados.
"""

from __future__ import annotations

from pathlib import Path

import torch

from danny_training import kick, squat
from danny_training.env_cfgs import ACTION_SCALE
from danny_training.evaluation import eval_env_cfg, fix_command, load_policy

BLEND_S = 0.5
ARM_SPEED_RAD_S, NECK_SPEED_RAD_S = 2.4, 4.0  # a lo que se mueven brazos y cuello mandados: un brazo llega en 1 s como mucho (elección mía).
POLICIES = {
  "walk": Path("policies/marcha_brazos_b_model_19889.pt"),
  "squat": Path("policies/cuclillas_a_model_2999.pt"),
  "kick": Path("policies/patada_a_model_2999.pt"),
}
_OBSERVATIONS = ["base_ang_vel", "projected_gravity", "joint_pos", "joint_vel", "actions"]


def upper_joints(joint_names: list[str]) -> list[int]:
  """Índices de las articulaciones que no sostienen al robot: hombros y cuello."""
  return [i for i, name in enumerate(joint_names) if "shoulder" in name or name == "neck_yaw"]


def upper_columns(env) -> torch.Tensor:
  """Columnas de la observación con ángulo, velocidad y acción de hombros y cuello; se ponen a cero (postura de pie) cuando se mandan por fuera de la política."""
  u = env.unwrapped
  assert u.observation_manager.active_terms["actor"][:5] == _OBSERVATIONS
  names = list(u.scene["robot"].joint_names)
  return torch.tensor([6 + block * len(names) + i for block in range(3) for i in upper_joints(names)], device=u.device)


class Skills:
  """Las políticas de `policies` sobre el entorno de la marcha. `act` da la acción de la elegida, mezclada con la anterior durante `blend_s` tras cada cambio.

  Con la marcha parada, hombros y cuello van a `upper_goal` (ángulos de todas las articulaciones; cero = brazos abajo y mirada al frente).
  """

  def __init__(self, num_envs: int, seconds: float, vin: float, policies: dict[str, Path] = POLICIES, blend_s: float = BLEND_S, hide_upper: bool = True, render_mode: str | None = None):
    never = (1e6, 1e6)
    cfg = eval_env_cfg(num_envs, seconds, vin)
    fix_command(cfg, 0.0)
    cfg.commands["twist"].resampling_time_range = never
    cfg.commands["depth"] = squat.DepthCommandCfg(resampling_time_range=never)
    cfg.commands["kick"] = kick.KickCommandCfg(resampling_time_range=never)
    self.env, walk = load_policy(cfg, policies["walk"], render_mode=render_mode)
    self.policies = {"walk": walk}
    # Las otras dos se cargan sobre su propio entorno de un robot, que da la forma de sus observaciones.
    for name, task in (("squat", "Mjlab-Squat-Danny"), ("kick", "Mjlab-Kick-Danny")):
      if name not in policies:
        continue
      self.policies[name] = load_policy(eval_env_cfg(1, 1.0, vin, task=task), policies[name], task=task)[1]
    u = self.env.unwrapped
    assert u.observation_manager.active_terms["actor"][-1] == "gait_clock"
    self.twist, self.depth, self.kicking = (u.command_manager.get_term(k) for k in ("twist", "depth", "kick"))
    self.depth.goal[:], self.depth.depth[:], self.kicking.time[:] = 0.0, 0.0, -1.0
    self.blend_steps = round(blend_s / u.step_dt)
    self.robot, self.hide_upper = u.scene["robot"], hide_upper
    names = list(self.robot.joint_names)
    self.upper, self.columns = upper_joints(names), upper_columns(self.env)
    self.upper_goal = torch.zeros_like(self.robot.data.joint_pos)
    self.upper_target = self.robot.data.joint_pos.clone()
    self.upper_step = torch.tensor([NECK_SPEED_RAD_S if name == "neck_yaw" else ARM_SPEED_RAD_S for name in names], device=u.device) * u.step_dt
    self.current = self.previous = "walk"
    self.since = self.blend_steps

  def switch(self, name: str) -> None:
    if name != self.current:
      self.previous, self.current, self.since = self.current, name, 0

  def _action(self, name: str, obs) -> torch.Tensor:
    if name != "walk":  # las observaciones solo difieren en las dos últimas: reloj de marcha, profundidad o fase de la patada.
      command = self.depth.command if name == "squat" else self.kicking.command
      obs = obs.clone()
      obs["actor"] = torch.cat([obs["actor"][:, :-2], command], dim=1)
      return self.policies[name](obs)
    if bool(self.twist.vel_command_b.any()):
      return self.policies["walk"](obs)
    if self.hide_upper:
      obs = obs.clone()
      obs["actor"] = obs["actor"].clone()
      obs["actor"][:, self.columns] = 0.0
    action = self.policies["walk"](obs).clone()
    action[:, self.upper] = ((self.upper_target - self.robot.data.default_joint_pos) / ACTION_SCALE)[:, self.upper]
    return action

  def walk(self, forward_m_s: float) -> None:
    self.twist.vel_command_b[:] = 0.0
    self.twist.vel_command_b[:, 0] = forward_m_s

  def act(self, obs) -> torch.Tensor:
    if self.current == "walk" and not bool(self.twist.vel_command_b.any()):
      self.upper_target += torch.clamp(self.upper_goal - self.upper_target, -self.upper_step, self.upper_step)
    else:
      self.upper_target = self.robot.data.joint_pos.clone()
    action = self._action(self.current, obs)
    self.since += 1
    if self.since < self.blend_steps:
      action = torch.lerp(self._action(self.previous, obs), action, self.since / self.blend_steps)
    return action
