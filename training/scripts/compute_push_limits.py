"""Calcula qué empujón puede aguantar Danny de pie sin dar un paso y cuánto tendría que dar de paso con uno mayor (documentation/push-recovery.md).

Modelo de péndulo invertido lineal con la masa entera a la altura del centro de masas: tras un golpe de impulso J, el punto de captura se aleja J / (m·ω) del centro
de masas, con ω = raíz(g / h). Si se queda dentro de la planta basta con empujar con el pie. Si no, se aleja como e^(ω·t) hasta que el pie nuevo apoya. No cuenta el par
de los servos, ni el giro de los brazos y el tronco, ni los retardos, así que es una cota aproximada y no una simulación.

Uso (desde training/):
    .venv/Scripts/python.exe scripts/compute_push_limits.py
"""

from __future__ import annotations

import json
import re

import mujoco
import numpy as np

from danny_training.evaluation import RESULTS
from danny_training.robot import DANNY_ROBOT_CFG, STAND_JOINTS

IMPULSES_N_S = (0.11, 0.22, 0.32)
STEP_TIMES_S = (0.15, 0.20, 0.30)  # del golpe al apoyo del pie nuevo; 0,3 s es medio ciclo del reloj de marcha

# Andando el cuerpo ya se balancea de lado: media cuadrática de su velocidad lateral, medida en marcha_precisa_a y marcha_ancha_b (0,058 a 0,061 m/s), y periodo del paso.
SWAY_RMS_M_S, GAIT_PERIOD_S = 0.06, 0.6


def main() -> None:
  model = DANNY_ROBOT_CFG.spec_fn().compile()
  data = mujoco.MjData(model)
  for joint in range(model.njnt):
    if model.jnt_type[joint] != mujoco.mjtJoint.mjJNT_HINGE:
      continue
    for pattern, angle in STAND_JOINTS.items():
      if re.fullmatch(pattern, model.joint(joint).name):
        data.qpos[model.jnt_qposadr[joint]] = angle
  mujoco.mj_forward(model, data)
  com, mass = data.subtree_com[0], float(model.body_mass.sum())
  soles = [g for g in range(model.ngeom) if model.geom(g).name.endswith("_planta")]
  low = np.array([data.geom_xpos[g] - model.geom_size[g] for g in soles]).min(axis=0)
  high = np.array([data.geom_xpos[g] + model.geom_size[g] for g in soles]).max(axis=0)
  height = float(com[2] - low[2])
  omega = float(np.sqrt(9.81 / height))
  margins = {"adelante": high[0] - com[0], "atras": com[0] - low[0], "izquierda": high[1] - com[1], "derecha": com[1] - low[1]}
  result = {"mass_kg": round(mass, 4), "com_height_m": round(height, 4), "omega_1_s": round(omega, 3), "directions": {}}
  for name, margin in margins.items():
    steps = {
      str(j): {str(t): round(max(0.0, float((j / mass / omega - margin) * np.exp(omega * t) + margin)), 4) if j / mass / omega > margin else 0.0 for t in STEP_TIMES_S}
      for j in IMPULSES_N_S
    }
    result["directions"][name] = {
      "sole_margin_m": round(float(margin), 4), "max_impulse_without_step_n_s": round(float(mass * omega * margin), 3), "capture_point_when_foot_lands_m": steps,
    }
  # Balanceo senoidal de amplitud A: el punto de captura se aparta como mucho A · raíz(1 + (w / ω)²) en la peor fase, y en la mejor se acerca lo mismo.
  sway_omega = 2 * np.pi / GAIT_PERIOD_S
  shift = float(SWAY_RMS_M_S * np.sqrt(2) / sway_omega * np.sqrt(1 + (sway_omega / omega) ** 2))
  result["walking_lateral"] = {
    "sway_rms_m_s": SWAY_RMS_M_S, "capture_point_shift_m": round(shift, 4),
    "max_impulse_without_wider_step_n_s": {"peor_fase": round(float(mass * omega * (margins["izquierda"] - shift)), 3), "mejor_fase": round(float(mass * omega * (margins["izquierda"] + shift)), 3)},
  }
  (RESULTS / "push_limits.json").write_text(json.dumps(result, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
  print(json.dumps(result, indent=2, ensure_ascii=False))


if __name__ == "__main__":
  main()
