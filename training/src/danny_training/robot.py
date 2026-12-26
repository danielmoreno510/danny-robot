"""Robot Danny para mjlab: el modelo de MuJoCo sacado del CAD (`model/danny.xml`), sensores de IMU y servos HD-1910.

`model/danny.xml` lo escribe `analysis/export_robot_model.py` y no se edita a mano. Aquí se prepara una copia en memoria para entrenar:
se quitan el suelo y los actuadores de posición del modelo (mjlab pone su propio suelo y los servos BAM), se añaden la IMU en el
torso y una suela en cada pie, y se dejan los choques solo contra el suelo.
"""

from __future__ import annotations

import os
import re
from pathlib import Path

import mujoco
import numpy as np
from mjlab.entity import EntityArticulationInfoCfg, EntityCfg
from mjlab.utils.spec_config import CollisionCfg

from danny_training.actuator import FrictionDRBamActuatorCfg

REPO_ROOT: Path = Path(__file__).resolve().parents[3]
DANNY_XML: Path = REPO_ROOT / "model" / "danny.xml"
HD1910_JSON: Path = Path(__file__).resolve().parents[2] / "params" / "hd1910_bam_parameters.json"

assert DANNY_XML.exists(), f"No existe el modelo de MuJoCo: {DANNY_XML}"
assert HD1910_JSON.exists(), f"No existen los parámetros del HD-1910: {HD1910_JSON}"

TRUNK_BODY = "torso"
IMU_SITE = "imu"
PELVIS_SITE = "pelvis"  # a la altura de las caderas (yaw), en el eje del tronco: referencia de altura para levantarse
FOOT_BODIES = r"^(left|right)_foot$"
FOOT_SITES = ("left_sole", "right_sole")
SIDES = ("left", "right")

# Margen en metros con el que se encogen las cajas de choque de las piernas (0 = cajas del CAD). Las cajas del CAD son las piezas reales
# envueltas en cajas; el margen permite el roce que el criterio de documentation/walking-training.md tolera (2,5 mm por lado = 5 mm de solape).
_NOT_LEG = r"(?!shoulder|barra|hip_yaw caja)"  # el hombro, la barra del brazo y la caja del servo de cadera yaw son del tronco/brazo
LEG_BOX_SHRINK_M = float(os.environ.get("DANNY_LEG_BOX_SHRINK_M", "0"))

# Altura de los pies sobre el suelo al empezar, en metros.
SOLE_CLEARANCE = 0.001

# Colores de las mallas visuales (grupo 1) para el visor; no cambian la física.
VISUAL_GEOM_GROUP = 1
COLLISION_GEOM_GROUP = 3


def get_danny_spec() -> mujoco.MjSpec:
    """Modelo de Danny para entrenar: sin suelo ni actuadores, con IMU, suelas y sensores."""
    spec = mujoco.MjSpec.from_file(str(DANNY_XML))

    # El suelo y la luz los pone mjlab.
    for geom in list(spec.geoms):
        if geom.name == "suelo":
            spec.delete(geom)
    for light in list(spec.lights):
        spec.delete(light)
    # Los servos los pone el modelo BAM sobre las articulaciones.
    for actuator in list(spec.actuators):
        spec.delete(actuator)

    torso = spec.body(TRUNK_BODY)
    torso.add_site(name=IMU_SITE, pos=(0.0, 0.0, 0.0), size=(0.003, 0.003, 0.003))
    torso.add_site(name=PELVIS_SITE, pos=(0.0, 0.0, float(spec.body("left_hip_yaw").pos[2])), size=(0.003, 0.003, 0.003))

    # Una suela por pie, en el centro de la cara inferior de la caja de choque de la planta.
    for side in SIDES:
        planta = next(g for g in spec.geoms if g.name == f"choque {side}_planta")
        foot = spec.body(f"{side}_foot")
        pos = np.array(planta.pos) + np.array([0.0, 0.0, -planta.size[2]])
        foot.add_site(name=f"{side}_sole", pos=tuple(pos), size=(0.003, 0.003, 0.003))

    # Con DANNY_LEG_BOX_SHRINK_M > 0 las cajas de las piernas se encogen ese margen por cada lado (como mucho a la mitad de su tamaño; la altura de la
    # planta no cambia para no mover el suelo): dos cajas se pueden solapar hasta el doble del margen antes de chocar en la simulación.
    if LEG_BOX_SHRINK_M > 0:
        for geom in spec.geoms:
            if re.match(rf"^choque (left|right)_{_NOT_LEG}", geom.name):
                size = np.array(geom.size, dtype=float)
                shrunk = np.maximum(size - LEG_BOX_SHRINK_M, size * 0.5)
                if geom.name.endswith("_planta"):
                    shrunk[2] = size[2]
                geom.size = shrunk

    for name, objtype, objname in (
        ("imu_lin_vel", mujoco.mjtSensor.mjSENS_VELOCIMETER, IMU_SITE),
        ("imu_ang_vel", mujoco.mjtSensor.mjSENS_GYRO, IMU_SITE),
        ("imu_accel", mujoco.mjtSensor.mjSENS_ACCELEROMETER, IMU_SITE),
        ("orientation", mujoco.mjtSensor.mjSENS_FRAMEQUAT, IMU_SITE),
    ):
        spec.add_sensor(name=name, type=objtype, objtype=mujoco.mjtObj.mjOBJ_SITE, objname=objname)
    spec.add_sensor(
        name="root_angmom",
        type=mujoco.mjtSensor.mjSENS_SUBTREEANGMOM,
        objtype=mujoco.mjtObj.mjOBJ_BODY,
        objname=TRUNK_BODY,
    )
    return spec


# Postura de partida y pose por defecto de la acción: piernas flexionadas, con el pie plano. Con la pierna recta (todo a cero) la rodilla queda
# en su tope (rango de 0 a 2,4 rad) y la política la empuja contra él con el par de bloqueo todo el tiempo (results/training_torque_marcha_nueva_a_7.4V.json).
# La pelvis baja 16 mm respecto a la pierna recta, como en el punto de partida de requirements.md: rodilla 1,15 rad, cadera pitch y tobillo pitch a -1,15 / 2
# (signos comprobados con la cinemática del modelo: con ellos la planta queda horizontal).
KNEE_RAD = 1.15
STAND_JOINTS = {
    r"^(left|right)_knee$": KNEE_RAD,
    r"^(left|right)_hip_pitch$": -KNEE_RAD / 2,
    r"^(left|right)_ankle_pitch$": -KNEE_RAD / 2,
}


def _stand_height() -> float:
    """Altura de la base con la postura de partida y la planta más baja a SOLE_CLEARANCE del suelo."""
    import re

    model = get_danny_spec().compile()
    data = mujoco.MjData(model)
    for j in range(1, model.njnt):
        name = model.joint(j).name
        for pattern, angle in STAND_JOINTS.items():
            if re.search(pattern, name):
                data.qpos[model.jnt_qposadr[j]] = angle
    mujoco.mj_forward(model, data)
    lowest = min(data.site_xpos[model.site(f"{side}_sole").id][2] for side in SIDES)
    return float(data.qpos[2] + SOLE_CLEARANCE - lowest)


DANNY_STAND_FRAME = EntityCfg.InitialStateCfg(
    pos=(0.0, 0.0, _stand_height()),
    # mjlab usa el primer patrón que encaja: el general va el último. Hasta el 26 dic 2026 iba el primero y la postura de pie quedaba a cero.
    joint_pos={**STAND_JOINTS, ".*": 0.0},
    joint_vel={".*": 0.0},
)

# Choques: las cajas de choque del CAD (grupo 3) tocan el suelo y no chocan entre sí (conaffinity=0). Las plantas llevan la fricción
# de la suela y las demás cajas la del modelo. Con DANNY_LEG_COLLISION=1 chocan además las cajas de la pierna izquierda con las de la derecha
# (no con el tronco ni los brazos): sin eso la política cruza las piernas, que en el robot real se atravesarían (documentation/walking-training.md).
# Bits: 1 = suelo, 2 = pierna izquierda, 4 = pierna derecha. Pierna izquierda: contype 1|2, conaffinity 4; derecha: contype 1|4, conaffinity 2
# (choca con la contraria porque su contype comparte bit con el conaffinity de la otra; no con sí misma).
LEG_COLLISION = os.environ.get("DANNY_LEG_COLLISION", "0") == "1"
_LEFT_LEG = rf"^choque left_{_NOT_LEG}"
_RIGHT_LEG = rf"^choque right_{_NOT_LEG}"
_FRICTION = {r"^choque (left|right)_planta$": (1.0,)}

# Con DANNY_SELF_COLLISION=1 chocan además los brazos con las piernas, el tronco, la cabeza y el otro brazo, y las piernas con el tronco y la cabeza
# (incluye el choque entre piernas). Sin eso `levantarse_b` se quedaba de pie con el brazo izquierdo dentro del muslo (documentation/getup-training.md).
# MuJoCo ya descarta los eslabones vecinos. Bits añadidos: 8 = brazo izquierdo, 16 = tronco y cabeza, 32 = brazo derecho.
SELF_COLLISION = os.environ.get("DANNY_SELF_COLLISION", "0") == "1"
_LEFT_ARM = r"^choque left_(shoulder_pitch placa|shoulder_roll|barra)"
_RIGHT_ARM = r"^choque right_(shoulder_pitch placa|shoulder_roll|barra)"
_TRUNK = r"^choque (carcasa|cabeza|neck_yaw|(left|right)_(hip_yaw|shoulder_pitch) caja)"
# Dentro de una misma pierna chocan la cadera (servos roll y pitch) con la espinilla, el tobillo y el pie: con la rodilla doblada más de unos 1,9 rad y la
# cadera hacia atrás, el servo de la cadera golpea al del tobillo (levantarse_g lo atravesaba 13 mm). Bits 64 = pierna izquierda, 128 = derecha.
# Los patrones de una pierna van antes que el general: vale el primero que encaja.
_LEFT_HIP, _RIGHT_HIP = (rf"^choque {side}_hip_(roll|pitch caja)" for side in SIDES)
_LEFT_LOWER, _RIGHT_LOWER = (rf"^choque {side}_(knee brazo|lomo|ankle|planta)" for side in SIDES)
if SELF_COLLISION:
    _CONTYPE = {_LEFT_LOWER: 1 | 2 | 64, _RIGHT_LOWER: 1 | 4 | 128, _LEFT_LEG: 1 | 2, _RIGHT_LEG: 1 | 4, _LEFT_ARM: 1 | 8, _RIGHT_ARM: 1 | 32, _TRUNK: 1 | 16}
    _CONAFFINITY = {_LEFT_HIP: 4 | 64, _RIGHT_HIP: 2 | 128, _LEFT_LEG: 4, _RIGHT_LEG: 2, _LEFT_ARM: 2 | 4 | 16, _RIGHT_ARM: 2 | 4 | 8 | 16, _TRUNK: 2 | 4}
elif LEG_COLLISION:
    _CONTYPE = {_LEFT_LEG: 3, _RIGHT_LEG: 5, r"^choque .*": 1}
    _CONAFFINITY = {_LEFT_LEG: 4, _RIGHT_LEG: 2, r"^choque .*": 0}
else:
    _CONTYPE, _CONAFFINITY = 1, 0

DANNY_COLLISION = CollisionCfg(
    geom_names_expr=(r"^choque .*",),
    contype=_CONTYPE,
    conaffinity=_CONAFFINITY,
    condim=3,
    priority=1,
    friction=_FRICTION,
)

# Ganancia del firmware del servo, medida en el banco: el HD-1910 en modo 4 usa la de fábrica, 32. Con otra ganancia la política no sirve
# en el robot (documentation/training-setup.md).
KP_FW = 32.0

# Servos HD-1910 con el modelo BAM medido (`params/hd1910_bam_parameters.json`, copia de `analysis/`).
# Tensión de 6 a 8,4 V (batería 2S), retardo de 10 a 30 ms: mjlab usa un paso de física de 5 ms (no el 2 ms del modelo), así que de 2 a 6 pasos.
DANNY_ACTUATORS = FrictionDRBamActuatorCfg(
    json_path=str(HD1910_JSON),
    target_names_expr=(r".*",),
    kp_fw=KP_FW,
    vin_range=(6.0, 8.4),
    vin_drop_gain_range=(0.0, 0.2),
    vin_min=6.0,
    delay_min_lag=2,
    delay_max_lag=6,
)

DANNY_ROBOT_CFG = EntityCfg(
    spec_fn=get_danny_spec,
    init_state=DANNY_STAND_FRAME,
    collisions=(DANNY_COLLISION,),
    articulation=EntityArticulationInfoCfg(
        actuators=(DANNY_ACTUATORS,),
        soft_joint_pos_limit_factor=0.9,
    ),
)
