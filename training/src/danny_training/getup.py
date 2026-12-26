"""Levantarse (M2): el robot empieza tumbado y debe ponerse de pie y quedarse quieto. Portado de la v1 (fase 4) al modelo de v2.

Parte de la tarea de marcha (`danny_flat_env_cfg`) sin reloj de marcha, sin empujones y sin terminación por caída.
El inicio es el de la búsqueda sin realimentación (`analysis/search_get_up.py`): boca abajo con el tronco girado 1,5 rad, o boca arriba
con -1,5 rad, articulaciones en la pose cero y guiñada aleatoria. La fracción boca abajo se elige con DANNY_PRONE_FRACTION (1 por defecto).
"""

from __future__ import annotations

import math
import os
import re

import mujoco
import torch
from mjlab.entity import Entity
from mjlab.envs import ManagerBasedRlEnv, ManagerBasedRlEnvCfg
from mjlab.managers.event_manager import EventTermCfg
from mjlab.managers.reward_manager import RewardTermCfg
from mjlab.managers.scene_entity_config import SceneEntityCfg
from mjlab.tasks.velocity import mdp as velocity_mdp
from mjlab.utils.lab_api.math import quat_from_euler_xyz, quat_mul, sample_uniform

import numpy as np

from danny_training import env_cfgs, mdp as danny_mdp
from danny_training.robot import DANNY_STAND_FRAME, DANNY_XML, PELVIS_SITE, STAND_JOINTS, get_danny_spec

PRONE_FRACTION = float(os.environ.get("DANNY_PRONE_FRACTION", "1.0"))
START_PITCH_RAD = 1.5  # boca abajo +1,5; boca arriba -1,5 (igual que la búsqueda).
START_JOINT_NOISE_RAD = 0.05
# Ayuda vertical del entrenamiento (corrida 2): fuerza hacia arriba en la pelvis, como fracción del peso, que se mantiene y se quita. Solo
# con DANNY_GETUP_ASSIST=1; las medidas y los vídeos la dejan apagada. Pasos de entorno por iteración de PPO: 24.
# Peso de la recompensa de pose de pie (v1: 2). `levantarse_b` acababa más agachado (pelvis a 0,135-0,146 m, de pie 0,169) y la política de marcha se caía al tomar el relevo.
POSE_STAND_WEIGHT = float(os.environ.get("DANNY_GETUP_POSE_WEIGHT", "2.0"))
ASSIST = os.environ.get("DANNY_GETUP_ASSIST", "0") == "1"
# Para reanudar una corrida cortada sin que la ayuda vuelva a empezar: se cuenta desde la iteración 0 del punto de control.
ASSIST_FROM_ZERO = os.environ.get("DANNY_GETUP_ASSIST_FROM_ZERO", "0") == "1"
ASSIST_FRACTION = 0.8
ASSIST_HOLD_ITERATIONS = 500
ASSIST_END_ITERATIONS = 2500
STEPS_PER_ITERATION = 24
ROBOT_MASS_KG = 0.811  # modelo de MuJoCo de v2 (documentation/robot-model.md).
SOFT_LIMIT_FACTOR = 0.9  # el mismo de `robot.py`.
# Umbrales de la definición de «se levanta» (PROJECT_HANDOFF.md de la v1, Fase 4; sin repasar para v2).
STOOD_PELVIS_M = 0.20  # v1 (pelvis de pie a 0,228 m); aquí se reescalan con la altura de v2 más abajo
STOOD_TILT_RAD = math.radians(15.0)
RISEN_PELVIS_M = 0.10
# Comprobación de avance (5 de noviembre): pelvis a 0,15 m o más con el tronco a 45° o menos. La de 0,10 m sola la pasaba el 99 % tumbado o boca abajo.
UP_PELVIS_M = 0.15
UP_TILT_RAD = math.radians(45.0)


def _model_heights() -> tuple[float, dict[str, float]]:
  """Altura de la pelvis de pie y altura de la raíz para tumbarse (boca abajo y boca arriba, tronco girado 1,5 rad, articulaciones a cero).

  La raíz se coloca con la esquina más baja de las cajas de choque a 2 mm del suelo: la v1 usaba 0,045 y 0,03 m para su modelo, que aquí no valen.
  """
  model = get_danny_spec().compile()
  data = mujoco.MjData(model)
  for j in range(1, model.njnt):
    name = model.joint(j).name
    for pattern, angle in STAND_JOINTS.items():
      if re.search(pattern, name):
        data.qpos[model.jnt_qposadr[j]] = angle
  data.qpos[2] = DANNY_STAND_FRAME.pos[2]
  mujoco.mj_forward(model, data)
  stand_pelvis = float(data.site_xpos[model.site(PELVIS_SITE).id][2])
  boxes = [g for g in range(model.ngeom) if model.geom_group[g] == 3]
  heights = {}
  for label, pitch in (("prone", START_PITCH_RAD), ("supine", -START_PITCH_RAD)):
    data.qpos[:] = 0.0
    data.qpos[3:7] = [math.cos(pitch / 2), 0.0, math.sin(pitch / 2), 0.0]  # giro de `pitch` en torno a y
    mujoco.mj_forward(model, data)
    low = 1e9
    for g in boxes:
      corners = np.array([[sx, sy, sz] for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)]) * model.geom_size[g]
      low = min(low, float((data.geom_xpos[g] + corners @ data.geom_xmat[g].reshape(3, 3).T)[:, 2].min()))
    heights[label] = 0.002 - low
  return stand_pelvis, heights


STAND_PELVIS_Z_M, START_HEIGHT_M = _model_heights()
# Umbrales de altura de la v1, reescalados con la altura de la pelvis de pie (0,228 m en la v1).
_HEIGHT_SCALE = STAND_PELVIS_Z_M / 0.228
STOOD_PELVIS_M *= _HEIGHT_SCALE
RISEN_PELVIS_M *= _HEIGHT_SCALE
UP_PELVIS_M *= _HEIGHT_SCALE


def reset_lying(env: ManagerBasedRlEnv, env_ids: torch.Tensor | None, prone_fraction: float, joint_noise_rad: float) -> None:
  """Coloca el robot tumbado (boca abajo con probabilidad `prone_fraction`, si no boca arriba), con guiñada aleatoria y articulaciones en cero más ruido."""
  if env_ids is None:
    env_ids = torch.arange(env.num_envs, device=env.device, dtype=torch.int)
  asset: Entity = env.scene["robot"]
  n = len(env_ids)
  prone = torch.rand(n, device=env.device) < prone_fraction
  pitch = torch.where(prone, START_PITCH_RAD, -START_PITCH_RAD)
  yaw = sample_uniform(-math.pi, math.pi, (n,), env.device)
  quat = quat_from_euler_xyz(torch.zeros_like(yaw), pitch, yaw)
  z = torch.where(prone, START_HEIGHT_M["prone"], START_HEIGHT_M["supine"])
  pos = torch.zeros(n, 3, device=env.device)
  pos[:, 2] = z
  pos += env.scene.env_origins[env_ids]
  asset.write_root_link_pose_to_sim(torch.cat([pos, quat], dim=-1), env_ids=env_ids)
  asset.write_root_link_velocity_to_sim(torch.zeros(n, 6, device=env.device), env_ids=env_ids)

  limits = asset.data.soft_joint_pos_limits[env_ids]
  joint_pos = sample_uniform(-joint_noise_rad, joint_noise_rad, (n, limits.shape[1]), env.device)
  joint_pos = joint_pos.clamp(limits[..., 0], limits[..., 1])
  asset.write_joint_state_to_sim(joint_pos, torch.zeros_like(joint_pos), env_ids=env_ids)


def reset_from_lie_end(env: ManagerBasedRlEnv, env_ids: torch.Tensor | None, states_path: str) -> None:
  """Coloca el robot en uno de los estados reales con que acaba la política de tumbarse (`scripts/export_lie_end_states.py`): articulaciones, altura de la raíz y orientación sin guiñada; guiñada aleatoria.

  Solo para medir levantarse tras tumbarse (la política de levantarse se entrena con `reset_lying`).
  """
  if env_ids is None:
    env_ids = torch.arange(env.num_envs, device=env.device, dtype=torch.int)
  cache = env.extras.setdefault("_lie_end_states", {})
  if "joint_pos" not in cache:
    saved = torch.load(states_path)
    assert saved["joint_names"] == list(env.scene["robot"].joint_names), "el orden de articulaciones de los estados guardados no coincide con el robot"
    cache.update({k: saved[k].to(env.device) for k in ("joint_pos", "root_z", "tilt_quat_wxyz")})
  asset: Entity = env.scene["robot"]
  n = len(env_ids)
  pick = torch.randint(0, cache["joint_pos"].shape[0], (n,), device=env.device)
  yaw = sample_uniform(-math.pi, math.pi, (n,), env.device)
  quat = quat_mul(quat_from_euler_xyz(torch.zeros_like(yaw), torch.zeros_like(yaw), yaw), cache["tilt_quat_wxyz"][pick])
  pos = torch.zeros(n, 3, device=env.device)
  pos[:, 2] = cache["root_z"][pick] + 0.002
  pos += env.scene.env_origins[env_ids]
  asset.write_root_link_pose_to_sim(torch.cat([pos, quat], dim=-1), env_ids=env_ids)
  asset.write_root_link_velocity_to_sim(torch.zeros(n, 6, device=env.device), env_ids=env_ids)
  joint_pos = cache["joint_pos"][pick]
  asset.write_joint_state_to_sim(joint_pos, torch.zeros_like(joint_pos), env_ids=env_ids)


def assist_lift(env: ManagerBasedRlEnv, env_ids: torch.Tensor | None, asset_cfg: SceneEntityCfg) -> None:
  """Empuja la pelvis hacia arriba con una fracción del peso: constante hasta ASSIST_HOLD_ITERATIONS y lineal hasta 0 en ASSIST_END_ITERATIONS."""
  # Al reanudar un entrenamiento el contador de pasos continúa desde el punto de control: la ayuda se cuenta desde el primer paso de esta corrida.
  start = env.extras.setdefault("_assist_start_step", 0 if ASSIST_FROM_ZERO else env.common_step_counter)
  iteration = (env.common_step_counter - start) / STEPS_PER_ITERATION
  fade = min(1.0, max(0.0, (ASSIST_END_ITERATIONS - iteration) / (ASSIST_END_ITERATIONS - ASSIST_HOLD_ITERATIONS)))
  forces = torch.zeros(env.num_envs, len(asset_cfg.body_ids), 3, device=env.device)
  forces[..., 2] = ASSIST_FRACTION * fade * ROBOT_MASS_KG * 9.81
  env.scene[asset_cfg.name].write_external_wrench_to_sim(forces, torch.zeros_like(forces), body_ids=asset_cfg.body_ids)
  env.extras["log"]["Metrics/getup_assist_fraction"] = torch.tensor(ASSIST_FRACTION * fade, device=env.device)


def soft_limit_clip() -> dict[str, tuple[float, float]]:
  """Rango de cada articulación (límite blando) en el que se acota el objetivo de posición pedido por la política."""
  model = mujoco.MjModel.from_xml_path(str(DANNY_XML))
  clip = {}
  for joint in range(model.njnt):
    if model.jnt_type[joint] == mujoco.mjtJoint.mjJNT_HINGE:
      low, high = model.jnt_range[joint]
      mid, half = (low + high) / 2, (high - low) / 2 * SOFT_LIMIT_FACTOR
      clip[mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_JOINT, joint)] = (float(mid - half), float(mid + half))
  return clip


def _pelvis_z(env: ManagerBasedRlEnv, asset_cfg: SceneEntityCfg) -> torch.Tensor:
  asset: Entity = env.scene[asset_cfg.name]
  return asset.data.site_pos_w[:, asset_cfg.site_ids[0], 2]


def pelvis_height_progress(env: ManagerBasedRlEnv, asset_cfg: SceneEntityCfg) -> torch.Tensor:
  """Altura de la pelvis respecto a la de pie, de 0 a 1 (lineal, para que haya pendiente desde el suelo), por (1 + cos del tronco) / 2.

  Sin el factor de tronco, la corrida 1 se quedó del revés sobre la cabeza (pelvis a 0,152 m, tronco a 147°) cobrando casi todo.
  """
  cos_tilt = -env.scene["robot"].data.projected_gravity_b[:, 2]
  return (_pelvis_z(env, asset_cfg) / STAND_PELVIS_Z_M).clamp(0.0, 1.0) * (1.0 + cos_tilt) / 2.0


def feet_down_when_up(env: ManagerBasedRlEnv, sensor_name: str, asset_cfg: SceneEntityCfg, min_height: float | None = None) -> torch.Tensor:
  """Fracción de pies apoyados (0, 0,5 o 1), solo con la pelvis sobre `min_height`."""
  min_height = UP_PELVIS_M if min_height is None else min_height
  found = env.scene[sensor_name].data.found.reshape(env.num_envs, -1)[:, :2] > 0
  return found.float().mean(dim=1) * (_pelvis_z(env, asset_cfg) > min_height).float()


def stand_still(env: ManagerBasedRlEnv, std: float, asset_cfg: SceneEntityCfg, min_height: float | None = None) -> torch.Tensor:
  """Premia estar quieto (velocidad lineal y angular del tronco) una vez la pelvis pasa de `min_height`."""
  min_height = STOOD_PELVIS_M if min_height is None else min_height
  robot: Entity = env.scene["robot"]
  speed2 = robot.data.root_com_lin_vel_b.square().mean(dim=1) + 0.1 * robot.data.root_link_ang_vel_b.square().mean(dim=1)
  return (_pelvis_z(env, asset_cfg) > min_height).float() * torch.exp(-speed2 / std**2)


def pose_stand(env: ManagerBasedRlEnv, std: float, asset_cfg: SceneEntityCfg) -> torch.Tensor:
  """exp(-suma de errores cuadráticos / std²) respecto a la pose de pie de la fase 2, por el avance de altura y tronco.

  Positiva y multiplicada por `pelvis_height_progress`: no hay escalón de altura y solo cobra cuando el robot está levantado y vertical.
  Sustituye al castigo `pose_when_up` de las corridas 2 a 4 (media de errores, demasiado débil: un error de 40° en una articulación de 23
  costaba 0,02) y evita el escalón de la corrida 3 (ver PROJECT_HANDOFF.md). Con std² = 1 rad² (corrida 5) la postura de topes (suma de
  unos 4 rad²) cobraba 0,02 y no había pendiente; con std² = 4 rad² (corrida 6) cobra 0,37 y la pose de pie cobra 1.
  """
  robot: Entity = env.scene["robot"]
  error = (robot.data.joint_pos - robot.data.default_joint_pos).square().sum(dim=1)
  return torch.exp(-error / std**2) * pelvis_height_progress(env, asset_cfg)


def action_out_of_range_l1(env: ManagerBasedRlEnv) -> torch.Tensor:
  """Suma, en rad, de lo que el objetivo sin recortar (defecto + escala × acción cruda) sale del rango recortado de cada articulación (L1).

  El recorte de `soft_limit_clip` deja a la política sin señal en las articulaciones cuya acción media queda fuera del rango (corridas 1 a 6: la
  recompensa de pose no podía moverlas). Este castigo crece con la distancia, así que da pendiente aunque toda la muestra caiga recortada.
  """
  robot: Entity = env.scene["robot"]
  cache = env.extras.setdefault("_action_range", {})
  if "low" not in cache:
    clip = soft_limit_clip()
    cache["low"] = torch.tensor([clip[name][0] for name in robot.joint_names], device=env.device)
    cache["high"] = torch.tensor([clip[name][1] for name in robot.joint_names], device=env.device)
  target = robot.data.default_joint_pos + env.cfg.actions["joint_pos"].scale * env.action_manager.action
  return ((target - cache["high"]).clamp(min=0.0) + (cache["low"] - target).clamp(min=0.0)).sum(dim=1)


def servo_torque_excess_when_up(env: ManagerBasedRlEnv, threshold: float, asset_cfg: SceneEntityCfg, pelvis_cfg: SceneEntityCfg) -> torch.Tensor:
  """Como `servo_torque_excess` en todas las articulaciones, pero solo con la pelvis sobre 0,20 m: levantarse puede exigir picos, quedarse de pie no."""
  return danny_mdp.servo_torque_excess(env, threshold, asset_cfg) * (_pelvis_z(env, pelvis_cfg) > STOOD_PELVIS_M).float()


def leg_torque_when_up(env: ManagerBasedRlEnv, limit_nm: float, asset_cfg: SceneEntityCfg, pelvis_cfg: SceneEntityCfg) -> torch.Tensor:
  """Par de las piernas sobre `limit_nm`, al cuadrado, solo de pie. Sin él, levantarse_d se quedaba con una cadera yaw empujando 0,55 N·m sin parar."""
  return danny_mdp.leg_torque_excess(env, limit_nm, asset_cfg) * (_pelvis_z(env, pelvis_cfg) > STOOD_PELVIS_M).float()


class getup_progress:
  """Recompensa sin efecto (peso casi nulo) que registra cuánto se ha levantado cada entorno.

  Guarda la altura máxima de la pelvis de cada entorno desde su último reinicio y registra, para TensorBoard, la fracción de entornos que
  alguna vez pasaron de 0,10 m (`Metrics/getup_risen_fraction`) y la que está ahora de pie según el criterio de altura e inclinación
  (`Metrics/getup_stood_fraction`) y la que supera la comprobación de avance (`Metrics/getup_up_fraction`: pelvis 0,15 m, tronco 45°).
  """

  def __init__(self, cfg: RewardTermCfg, env: ManagerBasedRlEnv):
    self.max_z = torch.zeros(env.num_envs, device=env.device)

  def __call__(self, env: ManagerBasedRlEnv, asset_cfg: SceneEntityCfg) -> torch.Tensor:
    z = _pelvis_z(env, asset_cfg)
    self.max_z = torch.maximum(self.max_z, z)
    tilt = torch.acos((-env.scene["robot"].data.projected_gravity_b[:, 2]).clamp(-1.0, 1.0))
    env.extras["log"]["Metrics/getup_risen_fraction"] = (self.max_z >= RISEN_PELVIS_M).float().mean()
    env.extras["log"]["Metrics/getup_stood_fraction"] = ((z >= STOOD_PELVIS_M) & (tilt <= STOOD_TILT_RAD)).float().mean()
    env.extras["log"]["Metrics/getup_up_fraction"] = ((z >= UP_PELVIS_M) & (tilt <= UP_TILT_RAD)).float().mean()
    return torch.zeros(env.num_envs, device=env.device)

  def reset(self, env_ids: torch.Tensor | slice | None = None) -> None:
    self.max_z[env_ids if env_ids is not None else slice(None)] = 0.0


def danny_getup_env_cfg(play: bool = False) -> ManagerBasedRlEnvCfg:
  """Tarea de levantarse. Parte de la de marcha y quita lo que no se usa."""
  cfg = env_cfgs.danny_flat_env_cfg(play=play)
  cfg.episode_length_s = 20.0 if not play else int(1e9)

  # Sin reloj de marcha: aquí no existe.
  cfg.commands.pop("gait")
  for group in ("actor", "critic"):
    cfg.observations[group].terms.pop("gait_clock")
  cfg.commands["twist"].rel_standing_envs = 1.0  # orden de velocidad siempre cero.

  cfg.events.pop("push_robot", None)
  cfg.events.pop("reset_base")
  cfg.events.pop("reset_robot_joints", None)
  cfg.events["reset_lying"] = EventTermCfg(
    func=reset_lying,
    mode="reset",
    params={"prone_fraction": PRONE_FRACTION, "joint_noise_rad": START_JOINT_NOISE_RAD},
  )

  # Sin terminación por caída: estar tumbado es el inicio.
  cfg.terminations.pop("fell_over", None)

  # Objetivo de posición acotado al rango blando: en la corrida 1 la política pidió -308° en una cadera de -94°.
  cfg.actions["joint_pos"].clip = soft_limit_clip()

  pelvis = SceneEntityCfg("robot", site_names=(PELVIS_SITE,))
  trunk = SceneEntityCfg("robot", body_names=(env_cfgs.TRUNK_BODY,))
  if ASSIST:
    cfg.events["assist_lift"] = EventTermCfg(func=assist_lift, mode="step", params={"asset_cfg": SceneEntityCfg("robot", body_names=(env_cfgs.TRUNK_BODY,))})

  cfg.rewards = {
    "pelvis_height": RewardTermCfg(func=pelvis_height_progress, weight=4.0, params={"asset_cfg": pelvis}),
    "upright": RewardTermCfg(func=velocity_mdp.upright, weight=2.0, params={"std": math.sqrt(0.2), "asset_cfg": trunk}),
    "feet_down_when_up": RewardTermCfg(
      func=feet_down_when_up, weight=1.0, params={"sensor_name": "feet_ground_contact", "asset_cfg": pelvis}
    ),
    "stand_still": RewardTermCfg(func=stand_still, weight=2.0, params={"std": 0.3, "asset_cfg": pelvis}),
    "pose_stand": RewardTermCfg(func=pose_stand, weight=POSE_STAND_WEIGHT, params={"std": 2.0, "asset_cfg": pelvis}),
    # La anterior orienta de lejos; esta distingue entre posturas ya cercanas a la de pie.
    "pose_stand_fine": RewardTermCfg(func=pose_stand, weight=2.0, params={"std": 0.7, "asset_cfg": pelvis}),
    "leg_torque_when_up": RewardTermCfg(
      func=leg_torque_when_up,
      weight=-40.0,
      params={"limit_nm": 0.35, "asset_cfg": SceneEntityCfg("robot", joint_names=(r".*hip.*", r".*knee.*", r".*ankle.*")), "pelvis_cfg": pelvis},
    ),
    "action_out_of_range": RewardTermCfg(func=action_out_of_range_l1, weight=-0.035),
    "dof_pos_limits": RewardTermCfg(func=velocity_mdp.joint_pos_limits, weight=-1.0),
    "action_rate_l2": RewardTermCfg(func=velocity_mdp.action_rate_l2, weight=-0.1),
    "servo_torque_excess_when_up": RewardTermCfg(
      func=servo_torque_excess_when_up,
      weight=-317.0,
      params={"threshold": 0.8, "asset_cfg": SceneEntityCfg("robot", joint_names=(r".*",)), "pelvis_cfg": pelvis},
    ),
    # Corrida 10: par de rodillas siempre activo (sin umbral de altura, para no crear un escalon), como en la fase 2. Boca arriba la rodilla derecha
    # llegaba al tope hasta 1,34 s en algun robot suelto (results/training_getup_fase4_final_boca_arriba_6.6V_1024.json).
    "servo_torque_excess_knees": RewardTermCfg(
      func=danny_mdp.servo_torque_excess,
      weight=-317.0,
      params={"threshold": 0.8, "asset_cfg": SceneEntityCfg("robot", joint_names=(r".*knee.*",))},
    ),
    "getup_progress": RewardTermCfg(func=getup_progress, weight=1e-9, params={"asset_cfg": pelvis}),
  }
  return cfg
