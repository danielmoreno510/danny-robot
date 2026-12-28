"""Espejo izquierda-derecha de Danny para la pérdida de simetría de rsl-rl (`DANNY_MIRROR_LOSS`, rl_cfg.py).

El robot es simétrico, pero cada política aprendía a su manera: `marcha_lateral_d` aguantaba el 98 % de los empujones a la derecha y el 41 % a la izquierda. El
espejo respecto al plano vertical de avance intercambia las articulaciones de los dos lados. Los ejes de guiñada y alabeo del lado derecho ya están invertidos en el
modelo, así que no cambian de signo; solo cambia el cuello. El reloj de marcha avanza medio ciclo.
"""

from __future__ import annotations

import torch

# Signo de cada componente al reflejar: vectores (x, y, z), pseudovectores (velocidad de giro) y la orden (avance, lateral, giro).
_VECTOR, _PSEUDOVECTOR, _COMMAND, _CLOCK = (1.0, -1.0, 1.0), (-1.0, 1.0, -1.0), (1.0, -1.0, -1.0), (-1.0, -1.0)
_SIGNS = {
  "base_lin_vel": _VECTOR, "projected_gravity": _VECTOR, "base_ang_vel": _PSEUDOVECTOR, "command": _COMMAND, "gait_clock": _CLOCK,
}
_JOINT_TERMS = ("joint_pos", "joint_vel", "actions")
_FOOT_TERMS = ("foot_height", "foot_air_time", "foot_contact")
_cache: dict = {}


def _joint_mirror(names: tuple[str, ...]) -> tuple[list[int], list[float]]:
  swap = {"left": "right", "right": "left"}
  index, sign = [], []
  for name in names:
    side, _, rest = name.partition("_")
    index.append(names.index(f"{swap[side]}_{rest}") if side in swap else names.index(name))
    sign.append(1.0 if side in swap else -1.0)
  return index, sign


def _term_mirror(name: str, size: int, joints: tuple[list[int], list[float]]) -> tuple[list[int], list[float]]:
  if name in _SIGNS:
    return list(range(size)), list(_SIGNS[name])
  if name in _JOINT_TERMS:
    return joints
  if name in _FOOT_TERMS:
    return [1, 0], [1.0, 1.0]
  if name == "foot_contact_forces":
    return [3, 4, 5, 0, 1, 2], list(_VECTOR) * 2
  raise ValueError(f"No sé reflejar la observación «{name}»: añádela a symmetry.py")


def _tables(env) -> dict[str, tuple[torch.Tensor, torch.Tensor]]:
  u = env.unwrapped
  if _cache.get("env") is not u:
    joints = _joint_mirror(tuple(u.scene["robot"].joint_names))
    manager, groups = u.observation_manager, {"action": joints}
    for group, terms in manager.active_terms.items():
      index, sign = [], []
      for name, (size,) in zip(terms, manager.group_obs_term_dim[group], strict=True):
        term_index, term_sign = _term_mirror(name, size, joints)
        start = len(index)
        index += [start + i for i in term_index]
        sign += term_sign
      groups[group] = (index, sign)
    _cache.update(env=u, tables={k: (torch.tensor(i, device=u.device), torch.tensor(s, device=u.device)) for k, (i, s) in groups.items()})
  return _cache["tables"]


def mirror_left_right(env, obs=None, actions: torch.Tensor | None = None):
  """Devuelve las observaciones y las acciones seguidas de su espejo, como pide rsl-rl."""
  tables = _tables(env)
  if obs is not None:
    mirrored = obs.clone()
    for group in obs.keys():
      index, sign = tables[group]
      mirrored[group] = obs[group][:, index] * sign
    obs = torch.cat((obs, mirrored), dim=0)
  if actions is not None:
    index, sign = tables["action"]
    actions = torch.cat((actions, actions[:, index] * sign), dim=0)
  return obs, actions
