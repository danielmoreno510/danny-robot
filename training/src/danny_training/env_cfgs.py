"""Configuraciones del entorno de marcha de Danny sobre terreno plano (etapa 4.2).

Parte de la tarea de velocidad de mjlab (`make_velocity_env_cfg`), con los nombres de cuerpos,
sitios y geometrías de Danny. Los valores que no vienen de la guía de entrenamiento están marcados
como primer intento.
"""

from __future__ import annotations

import math
import os
from copy import deepcopy
from dataclasses import replace

from mjlab.envs import ManagerBasedRlEnvCfg
from mjlab.envs.mdp import dr, generated_commands
from mjlab.envs.mdp.actions import JointPositionActionCfg
from mjlab.managers.event_manager import EventTermCfg
from mjlab.managers.observation_manager import ObservationTermCfg
from mjlab.managers.reward_manager import RewardTermCfg
from mjlab.managers.scene_entity_config import SceneEntityCfg
from mjlab.sensor import (
    ContactMatch,
    ContactSensorCfg,
    ObjRef,
    RingPatternCfg,
    TerrainHeightSensorCfg,
)
from mjlab.tasks.velocity.mdp import UniformVelocityCommandCfg
from mjlab.tasks.velocity.velocity_env_cfg import make_velocity_env_cfg
from mjlab.utils.noise import UniformNoiseCfg as Unoise

from danny_training import mdp as danny_mdp
from danny_training.commands import BiasedVelocityCommandCfg
from danny_training.gait_clock import GaitClockCommandCfg
from danny_training.robot import DANNY_ROBOT_CFG, FOOT_BODIES, FOOT_SITES, SELF_COLLISION, TRUNK_BODY

FOOT_GEOMS = (r"^choque (left|right)_planta$",)

# Valores de `marcha_brazos_b` (documentation/walking-training.md). Los que siguen en variables DANNY_* son los que se cambian de un entrenamiento a otro.
FOOT_TARGET_HEIGHT_M = 0.01  # altura objetivo de la suela en el paso
# Premio de velocidad: compara la orden con la velocidad media de un ciclo de paso (mdp.track_mean_linear_velocity y track_mean_yaw_rate).
TRACK_LINEAR_STD = 0.02  # tolerancia estrecha, m/s
TRACK_WIDE_STD = 0.1  # tolerancia ancha de la otra mitad del premio, m/s
TRACK_SWAY_FACTOR = 0.03  # parte del balanceo al cuadrado que cuenta como error
TRACK_YAW_WOBBLE_FACTOR = 0.1
CMD_EXTREME_PROB = 0.8  # fracción de reinicios con un eje (avance, lateral o giro) a la orden máxima
# Corrección de la orden que ve la política (avance, lateral, giro): anda algo más despacio de lo que se le pide, sobre todo de lado y con la batería baja.
# Los premios y las medidas comparan siempre con la orden sin corregir. El robot debe aplicar la misma a la entrada "command". Las políticas de
# marcha anteriores a `marcha_ciclo_c` no la llevan: se miden con DANNY_COMMAND_GAIN=1,1,1; `marcha_ciclo_c`, con 1.1,1.3,1.15. Para entrenar, siempre 1,1,1: si no, la política aprende a deshacerla.
COMMAND_GAIN = tuple(float(x) for x in os.environ.get("DANNY_COMMAND_GAIN", "1.05,1.3,1.15").split(","))
# Duración del ciclo de paso (s). Hay que poner la misma al entrenar y al medir, porque la política ve el reloj: 0,6 en las anteriores a `marcha_ciclo_a`.
GAIT_PERIOD_S = float(os.environ.get("DANNY_GAIT_PERIOD_S", "0.4"))
SWING_FRACTION = 0.4  # fracción del ciclo que el reloj pide a cada pie en el aire; 0,5 = sin doble apoyo
# Par de piernas a partir del cual se castiga (N·m). M1 pide no pasar del 66 % de 0,749 N·m = 0,494 a 7,4 V.
LEG_TORQUE_LIMIT_NM = 0.40
LEG_TORQUE_WEIGHT = 40.0
# Castigo de rodilla casi recta (ver mdp.knee_straight_penalty): flexión mínima en rad y peso. Estimaciones (E).
KNEE_MIN_BEND_RAD = 0.5
KNEE_STRAIGHT_WEIGHT = 5.0
# Castigo por quedarse parado con brazos o cuello fuera de la postura de pie; 0 = sin él, como hasta `marcha_ciclo_d`.
STILL_ARMS_WEIGHT = float(os.environ.get("DANNY_STILL_ARMS_WEIGHT", "0.5"))
JOINT_LIMITS_WEIGHT = 5.0  # castigo por pasar del tope blando de recorrido (mjlab: 1)
# Pies cruzados: k cruzaba las suelas en todos los movimientos (results/training_lateral_diagnosis_k_todos.json).
FEET_CLEARANCE_WEIGHT = 0.2
FEET_MIN_CLEARANCE_M = 0.008
LEG_CONTACT_WEIGHT = 1.0  # penalización por atravesarse las piernas

# Escala de la acción sobre la pose por defecto (rad por unidad de acción). Igual que xgoduck_rl (guía 4.2).
# Con 0,25 y 0,5 no hubo marcha.
ACTION_SCALE = 0.3

# Aleatorización que se añade poco a poco en la fase 2: armadura de los servos (±), holgura mecánica máxima y empujones (± m/s en XY).
# La etapa se elige con DANNY_DR_STAGE al entrenar; sin ella, y al evaluar, vale la 3, la completa de la guía (armadura ±30 %, fuerza del servo del 70 al 100 %, holgura
# de hasta 0,5°). Los empujones llegan a ±0,2 m/s, como en xgoduck_rl.
DR_STAGES = {
    1: {"armature": 0.10, "backlash_deg": 0.15, "push": 0.12, "strength_min": 0.90},
    2: {"armature": 0.20, "backlash_deg": 0.30, "push": 0.16, "strength_min": 0.80},
    3: {"armature": 0.30, "backlash_deg": 0.50, "push": 0.20, "strength_min": 0.70},
}
DR_STAGE = int(os.environ.get("DANNY_DR_STAGE", "3"))
GETUP_END_STATES = os.environ.get("DANNY_GETUP_END_STATES", "")  # ruta de los estados finales de levantarse; vacío = no se usan
GETUP_END_FRACTION = float(os.environ.get("DANNY_GETUP_END_FRACTION", "0.5"))
assert DR_STAGE in DR_STAGES, f"DANNY_DR_STAGE debe ser 1, 2 o 3, no {DR_STAGE}"
# DANNY_PUSH_M_S fija la fuerza de los empujones al entrenar, sea cual sea la etapa (la guía usa 0,12).
PUSH_OVERRIDE_M_S = float(os.environ["DANNY_PUSH_M_S"]) if "DANNY_PUSH_M_S" in os.environ else None
# Segundos mínimos entre empujones al entrenar; el máximo es el doble.
PUSH_INTERVAL_S = float(os.environ.get("DANNY_PUSH_INTERVAL_S", "3"))
# Empujón lateral máximo en m/s; sin poner, igual que el de avance. Se sortea uniforme: con ±0,27 solo el 7 % pasa de 0,25 m/s.
PUSH_LATERAL_M_S = float(os.environ["DANNY_PUSH_LATERAL_M_S"]) if "DANNY_PUSH_LATERAL_M_S" in os.environ else None


def danny_flat_env_cfg(play: bool = False) -> ManagerBasedRlEnvCfg:
    """Marcha de Danny sobre suelo plano, con aleatorización de la guía de entrenamiento."""
    cfg = make_velocity_env_cfg()

    cfg.sim.njmax = 600 if SELF_COLLISION else 300
    cfg.sim.mujoco.ccd_iterations = 50
    cfg.sim.contact_sensor_maxmatch = 64
    # Contactos por robot. Con el valor automático las medidas con pocos robots se quedaban cortas («narrowphase overflow») y perdían contactos.
    cfg.sim.nconmax = 120

    cfg.scene.entities = {"robot": deepcopy(DANNY_ROBOT_CFG)}
    # mjlab suelta al robot desde 1 a 5 cm (pensado para un humanoide de 1,3 m); con 30 cm de altura eso es una caída de verdad. De 0 a 5 mm.
    cfg.events["reset_base"].params["pose_range"]["z"] = (0.0, 0.005)

    # Suelo plano: sin escaneo de terreno ni curriculum de terreno.
    assert cfg.scene.terrain is not None
    cfg.scene.terrain.terrain_type = "plane"
    cfg.scene.terrain.terrain_generator = None
    cfg.scene.sensors = tuple(s for s in (cfg.scene.sensors or ()) if s.name != "terrain_scan")

    # La altura bajo cada pie se mide desde las suelas, con un anillo de rayos.
    for sensor in cfg.scene.sensors or ():
        if sensor.name == "foot_height_scan":
            assert isinstance(sensor, TerrainHeightSensorCfg)
            sensor.frame = tuple(ObjRef(type="site", name=s, entity="robot") for s in FOOT_SITES)
            sensor.pattern = RingPatternCfg.single_ring(radius=0.03, num_samples=6)
    del cfg.observations["actor"].terms["height_scan"]
    del cfg.observations["critic"].terms["height_scan"]

    # El actor no ve la velocidad lineal de la base: el robot real no la mide. Ruido de xgoduck_rl.
    actor_terms = cfg.observations["actor"].terms
    del actor_terms["base_lin_vel"]
    actor_terms["base_ang_vel"].noise = Unoise(n_min=-0.06, n_max=0.06)
    actor_terms["projected_gravity"].noise = Unoise(n_min=-0.03, n_max=0.03)
    actor_terms["joint_vel"].noise = Unoise(n_min=-0.25, n_max=0.25)
    cfg.terminations.pop("out_of_terrain_bounds", None)
    cfg.curriculum.pop("terrain_levels", None)

    # Contacto de los pies con el suelo: lo usan las recompensas de balanceo y deslizamiento.
    feet_ground_cfg = ContactSensorCfg(
        name="feet_ground_contact",
        primary=ContactMatch(mode="subtree", pattern=FOOT_BODIES, entity="robot"),
        secondary=ContactMatch(mode="body", pattern="terrain"),
        fields=("found", "force"),
        reduce="netforce",
        num_slots=1,
        track_air_time=True,
    )
    cfg.scene.sensors = (cfg.scene.sensors or ()) + (feet_ground_cfg,)

    joint_pos_action = cfg.actions["joint_pos"]
    assert isinstance(joint_pos_action, JointPositionActionCfg)
    joint_pos_action.scale = ACTION_SCALE
    joint_pos_action.actuator_names = (".*",)

    cfg.viewer.body_name = TRUNK_BODY
    # Cámara para un robot de 40 cm (la de mjlab es para uno de 1,3 m): cerca, a media altura del cuerpo y de tres cuartos.
    cfg.viewer.distance = 0.9
    cfg.viewer.lookat = (0.0, 0.0, 0.15)
    cfg.viewer.elevation = -10.0
    cfg.viewer.azimuth = 135.0

    # El currículo de velocidad de mjlab fija los rangos en ±1 m/s desde el paso 0 y luego los amplía a 3 m/s,
    # lo que pisaba los rangos de abajo. Para Danny se quita: las órdenes se quedan en las de M1.
    cfg.curriculum.pop("command_vel", None)

    # Órdenes de velocidad de M1 (requirements.md): adelante 0,117 m/s, atrás 0,078, de lado 0,03 y giro 0,5 rad/s.
    twist_cmd = cfg.commands["twist"]
    assert isinstance(twist_cmd, UniformVelocityCommandCfg)
    # Se reemplaza el objeto entero: el Ranges por defecto se comparte entre tareas y otra tarea lo pisaba.
    twist_cmd.ranges = replace(
        twist_cmd.ranges,
        lin_vel_x=(-0.078, 0.117),
        lin_vel_y=(-0.03, 0.03),
        ang_vel_z=(-0.5, 0.5),
    )
    twist_cmd.viz.z_offset = 0.5
    # Avanzar, retroceder, paso lateral, girar y parar. El 20 % de los entornos recibe orden cero; mjlab fuerza por defecto otro
    # 20 % a avanzar a 0,3 m/s sin girar, y aquí se quita para no sesgar las órdenes.
    twist_cmd.rel_standing_envs = 0.2
    twist_cmd.rel_forward_envs = 0.0
    cfg.commands["twist"] = BiasedVelocityCommandCfg.from_uniform(twist_cmd, CMD_EXTREME_PROB)

    # Reloj de marcha: fase que solo avanza con orden de movimiento. La política ve su seno y su coseno.
    cfg.commands["gait"] = GaitClockCommandCfg(period_s=GAIT_PERIOD_S, velocity_command_name="twist")
    for group in ("actor", "critic"):
        cfg.observations[group].terms["gait_clock"] = ObservationTermCfg(
            func=generated_commands, params={"command_name": "gait"}
        )

    cfg.observations["actor"].terms["command"].scale = COMMAND_GAIN

    # Aleatorización de la guía: suelo 0,4 a 1,2; masa ±10 %; centro de masas ±10 mm; servo ±30 %.
    # Masa y centro de masas con `shared_random`: todos los cuerpos comparten la muestra, así que la masa total varía ±10 % y
    # el centro de masas del robot entero ±10 mm. Con una muestra por cuerpo los errores se compensarían entre sí.
    cfg.events["foot_friction"].params["asset_cfg"].geom_names = FOOT_GEOMS
    cfg.events["foot_friction"].params["ranges"] = (0.4, 1.2)
    cfg.events["base_com"].params["asset_cfg"].body_names = (r".*",)
    cfg.events["base_com"].params["ranges"] = (-0.01, 0.01)  # ±10 mm en x, y y z.
    cfg.events["base_com"].params["axes"] = [0, 1, 2]
    cfg.events["base_com"].params["shared_random"] = True
    cfg.events["encoder_bias"].params["bias_range"] = (-math.radians(0.5), math.radians(0.5))
    cfg.events["randomize_body_mass"] = EventTermCfg(
        func=dr.body_mass,
        mode="startup",
        params={
            "asset_cfg": SceneEntityCfg("robot", body_names=(r".*",)),
            "ranges": (0.9, 1.1),
            "operation": "scale",
            "shared_random": True,
        },
    )
    # Empujones de la guía: solo en XY, ±0,12 m/s, cada 3 a 6 s.
    cfg.events["push_robot"].interval_range_s = (PUSH_INTERVAL_S, 2 * PUSH_INTERVAL_S)
    stage = DR_STAGES[DR_STAGE]
    push = PUSH_OVERRIDE_M_S if PUSH_OVERRIDE_M_S is not None else stage["push"]
    lateral = PUSH_LATERAL_M_S if PUSH_LATERAL_M_S is not None else push
    cfg.events["push_robot"].params["velocity_range"] = {"x": (-push, push), "y": (-lateral, lateral)}
    cfg.events["randomize_servo_armature"] = EventTermCfg(
        func=dr.joint_armature,
        mode="startup",
        params={
            "asset_cfg": SceneEntityCfg("robot", joint_names=(r".*",)),
            "ranges": (1.0 - stage["armature"], 1.0 + stage["armature"]),
            "operation": "scale",
        },
    )
    cfg.scene.entities["robot"].articulation.actuators[0].backlash_max_rad = math.radians(stage["backlash_deg"])
    cfg.scene.entities["robot"].articulation.actuators[0].strength_range = (stage["strength_min"], 1.0)
    cfg.events["randomize_servo_friction"] = EventTermCfg(
        func=danny_mdp.randomize_bam_friction,
        mode="reset",
        params={"scale_range": (0.7, 1.3)},
    )

    # Recompensas de la tarea de velocidad de mjlab, con los nombres de Danny. Primer intento, a revisar.
    cfg.rewards["pose"].params["std_standing"] = {".*": 0.05}
    cfg.rewards["pose"].params["std_walking"] = {
        r".*hip_pitch.*": 0.3,
        r".*hip_roll.*": 0.15,
        r".*hip_yaw.*": 0.15,
        r".*knee.*": 0.35,
        r".*ankle_pitch.*": 0.25,
        r".*ankle_roll.*": 0.1,
        r".*shoulder_pitch.*": 0.15,
        r".*shoulder_roll.*": 0.15,
        r".*neck.*": 0.1,
    }
    cfg.rewards["pose"].params["std_running"] = dict(cfg.rewards["pose"].params["std_walking"])
    cfg.rewards["upright"].params["asset_cfg"].body_names = (TRUNK_BODY,)
    cfg.rewards["body_ang_vel"].params["asset_cfg"].body_names = (TRUNK_BODY,)
    for reward_name in ("foot_clearance", "foot_slip"):
        cfg.rewards[reward_name].params["asset_cfg"].site_names = FOOT_SITES
    # Con la velocidad instantánea y una tolerancia de 0,05 m/s, balancearse en el sitio daba casi tanto premio como andar de lado.
    cfg.rewards["track_linear_velocity"].func = danny_mdp.track_mean_linear_velocity
    cfg.rewards["track_linear_velocity"].weight = 3.0
    cfg.rewards["track_linear_velocity"].params.update(
        std=TRACK_LINEAR_STD, window_s=GAIT_PERIOD_S, sway_factor=TRACK_SWAY_FACTOR, wide_std=TRACK_WIDE_STD
    )
    cfg.rewards["track_angular_velocity"].func = danny_mdp.track_mean_yaw_rate
    cfg.rewards["track_angular_velocity"].weight = 3.0
    cfg.rewards["track_angular_velocity"].params.update(std=0.25, window_s=GAIT_PERIOD_S, sway_factor=TRACK_YAW_WOBBLE_FACTOR)
    cfg.rewards["pose"].weight = 1.0
    cfg.rewards["body_ang_vel"].weight = -0.05
    cfg.rewards["angular_momentum"].weight = -0.02
    del cfg.rewards["air_time"]
    for reward_name in ("foot_clearance", "foot_swing_height"):
        cfg.rewards[reward_name].params["target_height"] = FOOT_TARGET_HEIGHT_M
    cfg.rewards["foot_swing_height"].weight = -5.0
    # Par de las piernas: con kp=32 el servo es un muelle rígido y la política lo mantiene en el bloqueo todo el tiempo aunque no haga falta
    # (results/training_torque_marcha_nueva_a_7.4V.json: rodillas al 100 % del bloqueo en los cuatro movimientos). Castiga solo el par sobre
    # el límite. El peso es una estimación (E).
    cfg.rewards["leg_torque_excess"] = RewardTermCfg(
        func=danny_mdp.leg_torque_excess,
        weight=-LEG_TORQUE_WEIGHT,
        params={"limit_nm": LEG_TORQUE_LIMIT_NM, "asset_cfg": SceneEntityCfg("robot", joint_names=(r".*hip.*", r".*knee.*", r".*ankle.*"))},
    )
    cfg.rewards["knee_straight"] = RewardTermCfg(
        func=danny_mdp.knee_straight_penalty,
        weight=-KNEE_STRAIGHT_WEIGHT,
        params={"min_bend_rad": KNEE_MIN_BEND_RAD, "asset_cfg": SceneEntityCfg("robot", joint_names=(r".*knee.*",))},
    )
    if STILL_ARMS_WEIGHT > 0:
        cfg.rewards["raised_arms_when_still"] = RewardTermCfg(
            func=danny_mdp.raised_arms_when_still,
            weight=-STILL_ARMS_WEIGHT,
            params={"command_name": "twist", "asset_cfg": SceneEntityCfg("robot", joint_names=(r".*shoulder.*", "neck_yaw"))},
        )
    cfg.rewards["dof_pos_limits"].weight = -JOINT_LIMITS_WEIGHT
    # Caja de choque de la planta en model/danny.xml: 0,068 m de largo y 0,036 m de ancho.
    cfg.rewards["feet_lateral_clearance"] = RewardTermCfg(
        func=danny_mdp.feet_lateral_clearance,
        weight=-FEET_CLEARANCE_WEIGHT,
        params={
            "min_clearance": FEET_MIN_CLEARANCE_M,
            "sole_width": 0.036,
            "sole_length": 0.068,
            "asset_cfg": SceneEntityCfg("robot", site_names=FOOT_SITES),
        },
    )
    if SELF_COLLISION:
        cfg.rewards["leg_leg_penetration"] = RewardTermCfg(func=danny_mdp.leg_leg_penetration, weight=-LEG_CONTACT_WEIGHT)
    # Contacto en contrafase según el reloj de marcha, solo con orden de movimiento (ver gait_clock y mdp).
    cfg.rewards["gait_contact_phase"] = RewardTermCfg(
        func=danny_mdp.gait_contact_phase, weight=1.5, params={"sensor_name": "feet_ground_contact", "swing_fraction": SWING_FRACTION}
    )

    # Parte de los reinicios empieza en un estado con que acaba la política de levantarse, para que el relevo a la marcha no la pille en una postura nueva.
    if GETUP_END_STATES:
        cfg.events["reset_from_getup_end"] = EventTermCfg(
            func=danny_mdp.reset_from_getup_end, mode="reset", params={"states_path": GETUP_END_STATES, "fraction": GETUP_END_FRACTION}
        )
    if play:
        cfg.episode_length_s = int(1e9)
        cfg.observations["actor"].enable_corruption = False
        cfg.events.pop("push_robot", None)
        cfg.curriculum = {}

    return cfg
