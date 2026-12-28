"""Eventos y recompensas propios de Danny para mjlab."""

from __future__ import annotations

import torch
from mjlab.entity import Entity
from mjlab.envs import ManagerBasedRlEnv
from mjlab.managers.event_manager import requires_model_fields
from mjlab.managers.reward_manager import RewardTermCfg
from mjlab.managers.scene_entity_config import SceneEntityCfg

from mjlab.tasks.velocity.mdp import variable_posture

from danny_training.actuator import FrictionDRBamActuator, stall_torque_nm

_DEFAULT_ASSET_CFG = SceneEntityCfg("robot")


@requires_model_fields("dof_frictionloss", "dof_damping")
def randomize_bam_friction(
  env: ManagerBasedRlEnv,
  env_ids: torch.Tensor | None,
  scale_range: tuple[float, float],
  asset_cfg: SceneEntityCfg = _DEFAULT_ASSET_CFG,
) -> None:
  """Aleatoriza por episodio la fricción de los servos, sin acumularla.

  Muestrea un escalar por entorno en `scale_range` y lo aplica al presupuesto de fricción del
  actuador BAM. Antes lo devuelve a 1,0 para no acumular entre episodios.
  """
  if env_ids is None:
    env_ids = torch.arange(env.num_envs, device=env.device, dtype=torch.int)
  else:
    env_ids = env_ids.to(env.device, dtype=torch.int)

  asset: Entity = env.scene[asset_cfg.name]
  lo, hi = scale_range
  for actuator in asset.actuators:
    if isinstance(actuator, FrictionDRBamActuator):
      actuator.reset_friction_scale(env_ids)
      samples = torch.rand(len(env_ids), 1, device=env.device) * (hi - lo) + lo
      actuator.set_friction_scale(env_ids, samples)


class _MeanOverStep:
  """Media de una magnitud por entorno durante los últimos `window_s` segundos. Tras un reinicio, la de los pasos que haya."""

  def __init__(self, cfg: RewardTermCfg, env: ManagerBasedRlEnv):
    steps = max(1, round(cfg.params["window_s"] / env.step_dt))
    self.history = torch.zeros(steps, env.num_envs, 2, device=env.device)
    self.count = torch.zeros(env.num_envs, device=env.device)
    self.index = 0

  def update(self, value: torch.Tensor) -> torch.Tensor:
    self.history[self.index] = value
    self.index = (self.index + 1) % self.history.shape[0]
    self.count = (self.count + 1).clamp(max=self.history.shape[0])
    return self.history.sum(dim=0) / self.count.unsqueeze(1)

  def reset(self, env_ids: torch.Tensor | slice | None = None) -> None:
    env_ids = slice(None) if env_ids is None else env_ids
    self.history[:, env_ids] = 0.0
    self.count[env_ids] = 0.0


class track_mean_linear_velocity(_MeanOverStep):
  """Premia que la velocidad horizontal media de los últimos `window_s` segundos sea la de la orden. Usa la del centro de masas de `base_link`, no la de su
  origen, que está en el suelo: medida ahí, inclinarse sobre los tobillos casi no cuenta como moverse.

  Al andar el cuerpo se balancea de lado unos 0,02-0,03 m/s, tanto como la orden lateral: con la velocidad instantánea, andar de lado de verdad
  apenas daba más premio que balancearse en el sitio. Con `window_s` igual al ciclo de paso, el balanceo se anula. `sway_factor` es la parte del
  balanceo y del rebote vertical al cuadrado que sí cuenta como error: con 0 el balanceo se duplicó (marcha_lateral_a) y con 0,1 no compensaba
  andar de lado (marcha_lateral_c). Con `wide_std` mayor que 0, la mitad del premio usa esa tolerancia más ancha: con 0,03 m/s sola, quien está casi parado con
  orden de avanzar a 0,117 no recibe nada por acelerar un poco, y marcha_cero_a no aprendió a andar hacia delante.
  """

  def __call__(
    self, env: ManagerBasedRlEnv, std: float, command_name: str, window_s: float, sway_factor: float = 0.0, wide_std: float = 0.0,
    asset_cfg: SceneEntityCfg = _DEFAULT_ASSET_CFG,
  ) -> torch.Tensor:
    velocity = env.scene[asset_cfg.name].data.root_com_lin_vel_b
    mean = self.update(velocity[:, :2])
    command = env.command_manager.get_command(command_name)
    error = torch.sum(torch.square(command[:, :2] - mean), dim=1)
    sway = torch.sum(torch.square(velocity[:, :2] - mean), dim=1) + torch.square(velocity[:, 2])
    total = error + sway_factor * sway
    narrow = torch.exp(-total / std**2)
    return narrow if wide_std <= 0 else 0.5 * (narrow + torch.exp(-total / wide_std**2))


class track_mean_yaw_rate(_MeanOverStep):
  """Como `track_angular_velocity` de mjlab, pero con la velocidad de giro media de los últimos `window_s` segundos.

  La de mjlab suma al error el cabeceo y el balanceo del tronco, que al andar son mayores que la tolerancia y apagan el premio de girar. Aquí esa
  parte, y la oscilación del giro, cuentan solo por `sway_factor`; `upright` y `body_ang_vel` siguen cuidando el tronco.
  """

  def __call__(
    self, env: ManagerBasedRlEnv, std: float, command_name: str, window_s: float, sway_factor: float = 0.0, asset_cfg: SceneEntityCfg = _DEFAULT_ASSET_CFG
  ) -> torch.Tensor:
    rate = env.scene[asset_cfg.name].data.root_link_ang_vel_b
    mean = self.update(rate[:, 2:3].expand(-1, 2))[:, 0]
    command = env.command_manager.get_command(command_name)
    wobble = torch.sum(torch.square(rate[:, :2]), dim=1) + torch.square(rate[:, 2] - mean)
    return torch.exp(-(torch.square(command[:, 2] - mean) + sway_factor * wobble) / std**2)


def absolute_torque_excess_penalty(torque: torch.Tensor, limit_nm: float) -> torch.Tensor:
  """Suma, por entorno, del cuadrado del par que pasa de `limit_nm` N·m. `torque` tiene forma (entornos, articulaciones)."""
  return (torque.abs() - limit_nm).clamp(min=0.0).square().sum(dim=1)


def leg_torque_excess(
  env: ManagerBasedRlEnv,
  limit_nm: float,
  asset_cfg: SceneEntityCfg = _DEFAULT_ASSET_CFG,
) -> torch.Tensor:
  """Penaliza el par de las articulaciones de `asset_cfg` por encima de `limit_nm`, igual a todas las tensiones.

  M1 pide no pasar del 66 % de la curva del servo a 7,4 V (0,49 N·m) ni del 90 % a 6 V (0,55 N·m): un límite absoluto de unos 0,45 N·m
  vale para las dos. Es 0 mientras el par quede por debajo, así que no castiga el par normal.
  """
  asset: Entity = env.scene[asset_cfg.name]
  return absolute_torque_excess_penalty(asset.data.actuator_force[:, asset_cfg.joint_ids], limit_nm)


def raised_arms_when_still(env: ManagerBasedRlEnv, command_name: str, asset_cfg: SceneEntityCfg = _DEFAULT_ASSET_CFG) -> torch.Tensor:
  """Con orden cero, suma por entorno de lo que se apartan las articulaciones de `asset_cfg` de la postura de pie, en rad; andando vale 0.

  El premio de postura de mjlab es una exponencial con 0,05 rad de tolerancia: con los brazos levantados ya vale 0 y no empuja a bajarlos, así que
  `marcha_ciclo_c` se queda con ellos arriba (2,2 rad) al parar después de andar.
  """
  asset: Entity = env.scene[asset_cfg.name]
  still = env.command_manager.get_command(command_name).abs().sum(dim=1) < 0.01
  offset = asset.data.joint_pos[:, asset_cfg.joint_ids] - asset.data.default_joint_pos[:, asset_cfg.joint_ids]
  return offset.abs().sum(dim=1) * still


def knee_straight_penalty(
  env: ManagerBasedRlEnv,
  min_bend_rad: float,
  asset_cfg: SceneEntityCfg = _DEFAULT_ASSET_CFG,
) -> torch.Tensor:
  """Suma, por entorno, del cuadrado de lo que cada rodilla queda por debajo de `min_bend_rad` (pierna casi recta).

  Con el castigo de par la política estiraba las rodillas hasta su tope (results/diagnostico_limites_marcha_nueva_e2_7.4V.json: rodilla en el
  tope el 100 % del tiempo): sin flexión no puede levantar el pie en la marcha lateral y la estructura, no el servo, aguanta el peso. Vale 0
  mientras la rodilla esté más flexionada que `min_bend_rad`.
  """
  asset: Entity = env.scene[asset_cfg.name]
  knee = asset.data.joint_pos[:, asset_cfg.joint_ids]
  return torch.sum(torch.clamp(min_bend_rad - knee, min=0.0) ** 2, dim=1)


def torque_excess_penalty(torque: torch.Tensor, vin: torch.Tensor, threshold: float) -> torch.Tensor:
  """Suma, por entorno, del cuadrado del par que pasa de `threshold` veces el bloqueo a la tensión de cada entorno.

  `torque` tiene forma (entornos, articulaciones) y `vin` (entornos, 1). Vale 0 mientras ningún par pase del umbral.
  """
  excess = (torque.abs() - threshold * stall_torque_nm(vin)).clamp(min=0.0)
  return excess.square().sum(dim=1)


def servo_torque_excess(
  env: ManagerBasedRlEnv,
  threshold: float,
  asset_cfg: SceneEntityCfg = _DEFAULT_ASSET_CFG,
) -> torch.Tensor:
  """Penaliza solo el par de las articulaciones de `asset_cfg` por encima de `threshold` veces el bloqueo de la tensión de su entorno.

  No castiga el par en general: la rodilla satura a 6,6 V (guía 4.2) y esto empuja a quedarse por debajo del 90 % del bloqueo sin
  gastar recompensa en el par normal. Usa la tensión sorteada de cada entorno, sin la caída por la carga (hasta unos 0,15 V).
  """
  asset: Entity = env.scene[asset_cfg.name]
  vin = next(a for a in asset.actuators if isinstance(a, FrictionDRBamActuator)).vin_tensor
  return torque_excess_penalty(asset.data.actuator_force[:, asset_cfg.joint_ids], vin, threshold)


def gait_contact_phase(env: ManagerBasedRlEnv, sensor_name: str, clock_name: str = "gait", swing_fraction: float = 0.5) -> torch.Tensor:
  """Premia el contacto de los pies que marca el reloj de marcha (`gait_clock`). Vale de 0 a 1.

  Con orden de movimiento: en la primera mitad del ciclo apoya el izquierdo y el derecho va en el aire, y en la segunda al
  revés. Con `swing_fraction` menor que 0,5 el pie solo vuela esa fracción del ciclo, centrada en su mitad, y el resto apoyan los dos: con 0,5
  no hay doble apoyo. Cada pie que cumple suma 0,5. Con orden cero la fase está congelada y se premia que apoyen los dos pies.
  El primer pie del sensor es el izquierdo.
  """
  clock = env.command_manager.get_term(clock_name)
  found = env.scene[sensor_name].data.found.reshape(env.num_envs, -1)[:, :2] > 0
  right_stance = (clock.phase - 0.25).abs() >= swing_fraction / 2
  left_stance = (clock.phase - 0.75).abs() >= swing_fraction / 2
  in_phase = 0.5 * ((found[:, 0] == left_stance).float() + (found[:, 1] == right_stance).float())
  both_down = found.float().mean(dim=1)
  return torch.where(clock.moving, in_phase, both_down)

def feet_lateral_clearance(
  env: ManagerBasedRlEnv,
  min_clearance: float,
  sole_width: float,
  sole_length: float,
  asset_cfg: SceneEntityCfg = _DEFAULT_ASSET_CFG,
) -> torch.Tensor:
  """Penaliza que las suelas se acerquen de lado por debajo de `min_clearance`, antes de que choquen.

  Mide en el marco del cuerpo, con los sitios de la suela izquierda y la derecha (en ese orden): separación lateral entre
  centros menos `sole_width`, con signo, así que cruzar los pies cuenta como separación negativa. Solo cuenta si las suelas
  se solapan a lo largo del paso (a menos de `sole_length` en el eje de avance). Vale (hundimiento / min_clearance)², con el
  hundimiento limitado a 3 veces `min_clearance`. De pie hay 16 mm de separación.
  """
  asset: Entity = env.scene[asset_cfg.name]
  delta = asset.data.site_pos_w[:, asset_cfg.site_ids[0], :2] - asset.data.site_pos_w[:, asset_cfg.site_ids[1], :2]
  heading = asset.data.heading_w
  cos, sin = torch.cos(heading), torch.sin(heading)
  forward = cos * delta[:, 0] + sin * delta[:, 1]
  lateral = -sin * delta[:, 0] + cos * delta[:, 1]
  depth = ((min_clearance - (lateral - sole_width)) / min_clearance).clamp(min=0.0, max=3.0)
  return depth.square() * (forward.abs() < sole_length).float()

class link_pair_contacts:
  """Cuenta, por entorno, los contactos activos (penetración) de los `<pair>` del MJCF entre eslabones.

  Son los choques pie con pie, tibia con tibia, cadera con cadera y brazo con pierna que la política antigua atravesaba. El
  sensor de contactos de mjlab no los detecta con sub-árboles, así que se leen de los contactos de la simulación. Registra
  `Metrics/link_contact_fraction`, la fracción de entornos con algún choque.
  """

  def __init__(self, cfg: RewardTermCfg, env: ManagerBasedRlEnv):
    model = env.sim.mj_model
    geom1 = torch.as_tensor(model.pair_geom1, dtype=torch.long)
    geom2 = torch.as_tensor(model.pair_geom2, dtype=torch.long)
    self.num_geoms = model.ngeom
    self.pair_keys = (torch.minimum(geom1, geom2) * self.num_geoms + torch.maximum(geom1, geom2)).to(env.device)

  def __call__(self, env: ManagerBasedRlEnv) -> torch.Tensor:
    data = env.sim.data
    geom = data.contact.geom.long()
    keys = torch.minimum(geom[:, 0], geom[:, 1]) * self.num_geoms + torch.maximum(geom[:, 0], geom[:, 1])
    active = torch.arange(keys.shape[0], device=keys.device) < data.nacon[0]
    hit = active & (data.contact.dist < 0.0) & torch.isin(keys, self.pair_keys)
    count = torch.zeros(env.num_envs, device=keys.device).index_add_(0, data.contact.worldid[hit].long(), torch.ones_like(keys[hit], dtype=torch.float32))
    env.extras["log"]["Metrics/link_contact_fraction"] = (count > 0).float().mean()
    return count

  def reset(self, env_ids: torch.Tensor | slice | None = None) -> None:
    pass


class leg_leg_penetration:
  """Penaliza que las cajas de choque de las dos piernas se atraviesen (hace falta el choque del cuerpo, `robot.SELF_COLLISION`).

  Suma, por entorno, la penetración de cada contacto entre una caja de la pierna izquierda y una de la derecha, en unidades de 1 cm y con
  cada contacto limitado a 3 cm. Las cajas de pierna son las que llevan en `contype` el bit 2 (izquierda) o el 4 (derecha) de `robot.DANNY_COLLISION`.
  Registra `Metrics/leg_contact_fraction`, la fracción de entornos con algún choque entre piernas.
  """

  def __init__(self, cfg: RewardTermCfg, env: ManagerBasedRlEnv):
    model = env.sim.mj_model
    contype = torch.as_tensor(model.geom_contype, dtype=torch.long)
    self.is_left = ((contype & 2) != 0).to(env.device)
    self.is_right = ((contype & 4) != 0).to(env.device)

  def __call__(self, env: ManagerBasedRlEnv) -> torch.Tensor:
    data = env.sim.data
    geom = data.contact.geom.long()
    active = torch.arange(geom.shape[0], device=geom.device) < data.nacon[0]
    first, second = geom[:, 0], geom[:, 1]
    opposite = (self.is_left[first] & self.is_right[second]) | (self.is_right[first] & self.is_left[second])
    hit = active & (data.contact.dist < 0.0) & opposite
    depth = (-data.contact.dist[hit] / 0.01).clamp(max=3.0)
    total = torch.zeros(env.num_envs, device=geom.device).index_add_(0, data.contact.worldid[hit].long(), depth)
    env.extras["log"]["Metrics/leg_contact_fraction"] = (total > 0).float().mean()
    return total

  def reset(self, env_ids: torch.Tensor | slice | None = None) -> None:
    pass


def feet_slip_in_contact(env: ManagerBasedRlEnv, sensor_name: str, asset_cfg: SceneEntityCfg) -> torch.Tensor:
  """Penaliza la velocidad horizontal al cuadrado de cada suela mientras toca el suelo (como `feet_slip` de mjlab, pero siempre activa:
  el seguimiento de movimiento no tiene orden de velocidad)."""
  asset: Entity = env.scene[asset_cfg.name]
  contact_sensor = env.scene[sensor_name]
  in_contact = (contact_sensor.data.found > 0).float()
  vel_xy = asset.data.site_lin_vel_w[:, asset_cfg.site_ids, :2]
  return torch.sum(torch.square(torch.norm(vel_xy, dim=-1)) * in_contact, dim=1)


def reset_from_getup_end(env: ManagerBasedRlEnv, env_ids: torch.Tensor | None, states_path: str, fraction: float) -> None:
  """Con probabilidad `fraction` recoloca al robot en uno de los estados con que acaba la política de levantarse (`scripts/export_getup_end_states.py`), con guiñada aleatoria.

  Se aplica después de los reinicios normales de la marcha: lo que no se elige conserva la pose de pie normal. Sirve para que la marcha aprenda
  a recibir el relevo desde levantarse. Sin velocidad de la raíz (el relevo se hace con velocidad media menor de 0,05 m/s).
  """
  import math

  from mjlab.utils.lab_api.math import quat_from_euler_xyz, quat_mul, sample_uniform

  if env_ids is None:
    env_ids = torch.arange(env.num_envs, device=env.device, dtype=torch.int)
  cache = env.extras.setdefault("_getup_end_states", {})
  if "joint_pos" not in cache:
    saved = torch.load(states_path)
    assert saved["joint_names"] == list(env.scene["robot"].joint_names), "el orden de articulaciones de los estados guardados no coincide con el robot"
    cache.update({k: saved[k].to(env.device) for k in ("joint_pos", "joint_vel", "root_z", "tilt_quat_wxyz")})
  chosen = env_ids[torch.rand(len(env_ids), device=env.device) < fraction]
  n = len(chosen)
  if n == 0:
    return
  asset: Entity = env.scene["robot"]
  pick = torch.randint(0, cache["joint_pos"].shape[0], (n,), device=env.device)
  yaw = sample_uniform(-math.pi, math.pi, (n,), env.device)
  zero = torch.zeros_like(yaw)
  quat = quat_mul(quat_from_euler_xyz(zero, zero, yaw), cache["tilt_quat_wxyz"][pick])
  pos = torch.zeros(n, 3, device=env.device)
  pos[:, 2] = cache["root_z"][pick] + 0.002
  pos += env.scene.env_origins[chosen]
  asset.write_root_link_pose_to_sim(torch.cat([pos, quat], dim=-1), env_ids=chosen)
  asset.write_root_link_velocity_to_sim(torch.zeros(n, 6, device=env.device), env_ids=chosen)
  asset.write_joint_state_to_sim(cache["joint_pos"][pick], cache["joint_vel"][pick], env_ids=chosen)
