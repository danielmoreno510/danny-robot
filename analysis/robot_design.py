"""
Arquitectura del robot: dónde va cada servo, sus soportes, las demás piezas con su masa y un modelo MuJoCo de cajas. Módulo compartido.

Ejes REP-103 (x adelante, y izquierda, z arriba), metros, suelo en z = 0 con las piernas rectas. Cada servo se coloca por el punto de su eje,
el eje de giro y hacia dónde va el extremo largo de la caja. El soporte que mueve la bocina es una U: dos brazos sobre las dos bocinas y un
travesaño del lado corto de la caja, todo de 16 mm de ancho como la bocina, a la distancia justa para que la caja no lo toque en todo el rango; en la cadera yaw, el hombro pitch y
el cuello es una placa sobre una sola bocina. Las cajas son envolventes, no el CAD: sirven para buscar choques (`check_servo_layout.py`) y
para las masas. Las masas llevan su fuente: «V» medida o de fabricante, «CAD» del volumen de la pieza dibujada, «E» estimada. El CAD debe respetar estas medidas o cambiarlas aquí.
"""

from dataclasses import dataclass

import mujoco
import numpy as np

import hd1910

GRAMS = 1e-3
SERVO_G = 24.0  # V: 23 g el servo y 1 g el cable, medidos el 10 de noviembre de 2026
BATTERY_G = 60.0  # E: LiPo 2S de 1000 mAh con cables; la comprueba estimate_mass_budget.py con el consumo al caminar
BATTERY_WH = 7.4  # V del fabricante para 2S de 1000 mAh: 7,4 V nominales

# Servo HD-1910, del plano oficial y medido (servo-hd1910.md)
SERVO_LONG_END = 0.0245  # del eje al extremo largo (plano)
SERVO_SHORT_END = 0.0095  # del eje al extremo corto (plano)
SERVO_HALF_WIDTH = 0.010  # 20 mm (medido 19,9)
SERVO_HALF_THICKNESS = 0.0115  # 23 mm a lo largo del eje, sin bocinas (medido 22,8)
HORN = 0.003  # de la cara de la caja a la cara interior del brazo: placa de sujeción de 2,5 y 0,5 de holgura
CASE_FACE = 0.0114  # cara real de la caja desde el plano medio (22,8 medido); el modelo usa 23 por margen
HORN_TOP = CASE_FACE + 0.00255  # cara exterior de la bocina: 27,9 mm de bocina a bocina (medido el 6 de diciembre)
HORN_RADIUS = 0.008
WALL = 0.0025  # pared de los soportes impresos (E)
# Tomas del bus: una en cada cara ancha, en una muesca junto a la cara de la bocina libre; la clavija entra paralela al eje y queda a ras
# (fotos del 6 de diciembre). La muesca empieza donde acaba la bocina (foto del 7 de diciembre), acaba a 11,7 mm del extremo largo y
# baja 7,5 mm desde la cara de la bocina (22,8 − 15,3, medido el 7 de diciembre). La salida del cable es la toma más el cable doblado
# hacia el borde, hasta 2,5 mm fuera de la cara, y bajando por la cara ancha.
SOCKET_U = (HORN_RADIUS, SERVO_LONG_END - 0.0117)  # a lo largo, desde el eje hacia el extremo largo
SOCKET_DEPTH = 0.0045  # desde la cara ancha hacia dentro (E)
CABLE_EXIT_HEIGHT = 0.0025  # fuera de la cara de la bocina, bajo el brazo que está a 3 mm (E)
CABLE_EXIT_OUT = 0.0015  # fuera de la cara ancha, al bajar por ella (E)
CABLE_EXIT_DROP = 0.006  # lo que baja por la cara ancha antes de irse (E)
CABLE_CROSS_U = (HORN_RADIUS + 0.001, SOCKET_U[1])  # por donde cruza la cara el cable que no puede bajar por su lado: fuera del barrido de la bocina
ARM_OUTER = SERVO_HALF_THICKNESS + HORN + WALL  # cara exterior de los brazos de la U, desde el plano medio del servo
# Entre la pared del tronco y el eslabón de hombro, el cable del brazo da vueltas alrededor del resalte de la bocina al girar el hombro
# pitch (4,1 rad): el eslabón se separa de la bocina esto más que en las demás articulaciones (7 de diciembre, opción A del dueño).
CLEARANCE = 0.0005  # holgura entre piezas que se mueven una respecto a otra (E, tolerancia de impresión)
SHOULDER_CABLE_GAP = 0.003

# Medidas, en m
LEG_Y = 0.028  # toda la pierna en el mismo plano; los pies quedan a 20 mm uno de otro
FOOT_LENGTH, FOOT_WIDTH, FOOT_PLATE = 0.068, 0.036, 0.004  # talón 2 mm más corto: en la sentadilla con el tobillo a +1 rad tocaba la caja de cadera roll
FOOT_HALF = (FOOT_LENGTH / 2, FOOT_WIDTH / 2)
FOOT_CENTER_X = 0.017  # el servo de tobillo roll va delante del de pitch, y la planta cubre los dos
ANKLE_ROLL_X, ANKLE_ROLL_Z = 0.034, 0.019  # tan lejos que su caja no toca el travesaño de la espinilla
ANKLE_PITCH_Z = 0.035
KNEE_Z = 0.090
HIP_PITCH_Z = 0.133
HIP_ROLL_X, HIP_ROLL_Z = -0.039, 0.149  # detrás, para que el muslo no lo toque al ir hacia atrás
HIP_YAW_Z = 0.184  # plano medio del servo de cadera yaw
TORSO_HALF = (0.035, 0.040, 0.045)  # 70 × 80 × 90 mm
TORSO_CENTER_Z = 0.215
TORSO_BOTTOM_Z = TORSO_CENTER_Z - TORSO_HALF[2]
TORSO_TOP_Z = TORSO_CENTER_Z + TORSO_HALF[2]
SHELL_WALL = 0.002
SHOULDER_PITCH = (0.0, TORSO_HALF[1] - SHELL_WALL - SERVO_HALF_THICKNESS, 0.248)  # la cara del servo toca la pared del tronco por dentro
SHOULDER_ROLL = (0.0, SHOULDER_PITCH[1] + ARM_OUTER + SHOULDER_CABLE_GAP + 0.001 + SERVO_HALF_WIDTH, SHOULDER_PITCH[2] - 0.0075)
NECK_Z = TORSO_TOP_Z - SHELL_WALL - SERVO_HALF_THICKNESS
HAND_Z = 0.118
ARM_LENGTH = SHOULDER_PITCH[2] - HAND_Z  # 130 mm: la mano queda entre cadera y rodilla (decisión del dueño, 6 de diciembre)
ARM_BAR_HALF = (0.006, 0.006)  # barra hueca del brazo, 12 × 12 mm
ARM_BAR_Y = SHOULDER_ROLL[1] + HORN_RADIUS - ARM_BAR_HALF[1]  # a ras de la cara de fuera de la U: se imprime tumbado sobre ella
HEAD_HALF = (0.020, 0.022, 0.018)  # 40 × 44 × 36 mm
HEAD_CENTER_Z = NECK_Z + SERVO_HALF_THICKNESS + HORN + WALL + HEAD_HALF[2]
LEG_LENGTH = HIP_PITCH_Z - ANKLE_PITCH_Z
# La espinilla son dos placas laterales unidas por detrás (lomo), sin travesaño delante: un travesaño entre rodilla y tobillo lo barre la
# caja de tobillo roll al doblar el tobillo por debajo de −0,9 rad. El lomo va entre la caja de tobillo pitch (15,3 mm de su eje) y lo
# que baja la caja de rodilla por detrás con la rodilla a 2,4 rad (26,5 mm de su eje).
SHIN_SPINE_CLEARANCE = 0.0153
SHIN_SPINE = (ANKLE_PITCH_Z + SHIN_SPINE_CLEARANCE, KNEE_Z - 0.0265)

JOINT_RANGES = {  # rad
    "hip_yaw": (-0.5, 0.5), "hip_roll": (-0.6, 0.6), "hip_pitch": (-1.8, 0.8), "knee": (0.0, 2.4), "ankle_pitch": (-1.05, 1.0),
    "ankle_roll": (-0.5, 0.5), "shoulder_pitch": (-3.1, 1.0), "shoulder_roll": (-0.1, 1.6), "neck_yaw": (-1.4, 1.4),
}
JOINT_AXES = {"hip_yaw": (0, 0, 1), "hip_roll": (1, 0, 0), "hip_pitch": (0, 1, 0), "knee": (0, 1, 0), "ankle_pitch": (0, 1, 0),
              "ankle_roll": (1, 0, 0), "shoulder_pitch": (0, 1, 0), "shoulder_roll": (1, 0, 0), "neck_yaw": (0, 0, 1)}
LEG_JOINTS = ("hip_yaw", "hip_roll", "hip_pitch", "knee", "ankle_pitch", "ankle_roll")
ARM_JOINTS = ("shoulder_pitch", "shoulder_roll")
SIDES = (("left", 1), ("right", -1))
CENTERED = ("neck_yaw",)  # sin lado
# ID de cada servo en el bus: las piernas usan los 12 que ya tienen ID (1 a 12, servo-hd1910.md), y brazos y cuello los nuevos
SERVO_IDS = {"left_hip_yaw": 1, "left_hip_roll": 2, "left_hip_pitch": 3, "left_knee": 4, "left_ankle_pitch": 5, "left_ankle_roll": 6,
             "right_hip_yaw": 7, "right_hip_roll": 8, "right_hip_pitch": 9, "right_knee": 10, "right_ankle_pitch": 11,
             "right_ankle_roll": 12, "left_shoulder_pitch": 13, "left_shoulder_roll": 14, "right_shoulder_pitch": 15,
             "right_shoulder_roll": 16, "neck_yaw": 17}


@dataclass(frozen=True)
class Servo:
    """Un servo, del lado izquierdo; el derecho es su simétrico. `gap` va del eje a la cara interior del travesaño de la U, del lado
    corto de la caja. Sin `gap`, el soporte es una placa sobre la bocina del lado `plate_side`."""
    joint: str
    case_body: str
    bracket_body: str
    shaft: tuple
    long_end: tuple
    gap: float = 0.0
    plate_side: tuple = ()
    spine: bool = False  # sin travesaño: los brazos se unen por el lomo
    free_side: tuple = ()  # hacia dónde da la cara de la bocina libre, la de las tomas del bus
    cable_edge: int = 0  # 0: cada cable baja por su cara ancha; ±1: los dos salen por ese borde (el otro da contra una pared)
    lift: float = 0.0  # hueco de más entre la bocina y la placa de `plate_side`


SERVOS = (
    # Bocina libre: dentro del tronco en sus servos; en la pierna y el brazo, hacia fuera o hacia atrás (provisional, E)
    Servo("hip_yaw", "torso", "hip_yaw", (0.0, LEG_Y, HIP_YAW_Z), (-1, 0, 0), plate_side=(0, 0, -1), free_side=(0, 0, 1),
          cable_edge=1),
    Servo("hip_roll", "hip_roll", "hip_yaw", (HIP_ROLL_X, LEG_Y, HIP_ROLL_Z), (0, 0, -1), gap=0.0153, free_side=(-1, 0, 0)),
    Servo("hip_pitch", "hip_roll", "thigh", (0.0, LEG_Y, HIP_PITCH_Z), (0, 0, 1), gap=0.0153, free_side=(0, 1, 0)),
    Servo("knee", "thigh", "shin", (0.0, LEG_Y, KNEE_Z), (0, 0, 1), gap=KNEE_Z - SHIN_SPINE[1] - WALL, spine=True, free_side=(0, 1, 0)),
    Servo("ankle_pitch", "ankle", "shin", (0.0, LEG_Y, ANKLE_PITCH_Z), (0, 0, -1), gap=SHIN_SPINE_CLEARANCE, spine=True,
          free_side=(0, 1, 0)),
    Servo("ankle_roll", "ankle", "foot", (ANKLE_ROLL_X, LEG_Y, ANKLE_ROLL_Z), (0, 0, 1), gap=ANKLE_ROLL_Z - FOOT_PLATE, free_side=(1, 0, 0)),
    Servo("shoulder_pitch", "torso", "shoulder", SHOULDER_PITCH, (-1, 0, 0), plate_side=(0, 1, 0), free_side=(0, -1, 0),
          cable_edge=-1, lift=SHOULDER_CABLE_GAP),
    Servo("shoulder_roll", "shoulder", "arm", SHOULDER_ROLL, (0, 0, 1), gap=0.0153, free_side=(-1, 0, 0)),
    Servo("neck_yaw", "torso", "head", (0.0, 0.0, NECK_Z), (-1, 0, 0), plate_side=(0, 0, 1), free_side=(0, 0, -1)),
)

JOINT_BODIES = {  # cuerpo que gira en cada articulación, su padre y el punto del eje
    "hip_yaw": ("hip_yaw", "torso", (0.0, LEG_Y, HIP_YAW_Z)), "hip_roll": ("hip_roll", "hip_yaw", (HIP_ROLL_X, LEG_Y, HIP_ROLL_Z)),
    "hip_pitch": ("thigh", "hip_roll", (0.0, LEG_Y, HIP_PITCH_Z)), "knee": ("shin", "thigh", (0.0, LEG_Y, KNEE_Z)),
    "ankle_pitch": ("ankle", "shin", (0.0, LEG_Y, ANKLE_PITCH_Z)), "ankle_roll": ("foot", "ankle", (ANKLE_ROLL_X, LEG_Y, ANKLE_ROLL_Z)),
    "shoulder_pitch": ("shoulder", "torso", SHOULDER_PITCH), "shoulder_roll": ("arm", "shoulder", SHOULDER_ROLL),
    "neck_yaw": ("head", "torso", (0.0, 0.0, NECK_Z)),
}


@dataclass(frozen=True)
class Part:
    name: str
    grams: float
    body: str  # cuerpo del modelo; los de lado llevan `{side}`
    source: str
    group: str
    per_side: bool = False


# Lo que no es servo. Piezas impresas: las de la pierna, el tronco, el hombro y el brazo, del CAD (printed_parts.py, PETG macizo; las comprueba check_printed_parts.py); el resto, estimadas (E)
PARTS = (
    Part("eslabón de cadera yaw", 6.4, "{side}_hip_yaw", "CAD", "estructura impresa", per_side=True),
    Part("bloque de cadera (roll y pitch)", 8.8, "{side}_hip_roll", "CAD", "estructura impresa", per_side=True),
    Part("muslo", 6.0, "{side}_thigh", "CAD", "estructura impresa", per_side=True),
    Part("espinilla", 8.1, "{side}_shin", "CAD", "estructura impresa", per_side=True),
    Part("bloque de tobillo (pitch y roll)", 8.5, "{side}_ankle", "CAD", "estructura impresa", per_side=True),
    Part("pie con suela de TPU", 14.4, "{side}_foot", "CAD", "estructura impresa", per_side=True),
    Part("eslabón de hombro", 5.8, "{side}_shoulder", "CAD", "estructura impresa", per_side=True),
    Part("brazo de 13 cm", 14.6, "{side}_arm", "CAD", "estructura impresa", per_side=True),
    Part("carcasa del tronco (tubo, dos tapas y placa de caderas)", 76.5, "torso", "CAD", "estructura impresa"),
    Part("carcasa de la cabeza", 15, "head", "E", "estructura impresa"),
    Part("Orange Pi Zero 3W de 4 GB", 14, "torso", "V, reseñas", "electrónica, cables y tornillos"),
    Part("disipador del ordenador", 6, "torso", "E", "electrónica, cables y tornillos"),
    Part("cámara IMX219 con cable", 5, "head", "E", "electrónica, cables y tornillos"),
    Part("IMU BNO085 en placa", 3, "torso", "E", "electrónica, cables y tornillos"),
    Part("micrófono, amplificador y altavoz de 20 mm", 8, "head", "E", "electrónica, cables y tornillos"),
    Part("regulador de 5 V y 3 A", 5, "torso", "E", "electrónica, cables y tornillos"),
    Part("adaptador del bus de servos (semidúplex)", 3, "torso", "E", "electrónica, cables y tornillos"),
    Part("interruptor y conector de batería", 5, "torso", "E", "electrónica, cables y tornillos"),
    Part("cables", 30, "torso", "E", "electrónica, cables y tornillos"),
    Part("tornillos", 30, "torso", "E", "electrónica, cables y tornillos"),
)

@dataclass(frozen=True)
class TorsoItem:
    """Lo que no es servo dentro del tronco: caja en la postura cero (m), las piezas de `PARTS` que pesa y la pieza impresa a la que va
    sujeto (la toca sin meterse en ella; con las demás, holgura). Medidas típicas de tienda, sin la pieza en mano (E)."""
    name: str
    center: tuple
    half: tuple
    parts: tuple = ()
    mount: str = ""


FLOOR_TOP = TORSO_BOTTOM_Z + SHELL_WALL
SWITCH_CENTER = (0.024, 0.022, 0.2485)  # interruptor de balancín KCD1 de 10 A: caja de 21 × 15 mm (E)
SWITCH_OPENING = ((SWITCH_CENTER[1] - 0.0095, SWITCH_CENTER[1] + 0.0095), (SWITCH_CENTER[2] - 0.0065, SWITCH_CENTER[2] + 0.0065))  # (y, z), m: hueco de 19 × 13 mm en la tapa delantera
FRONT_WINDOW_TOP = 0.238  # la ventana de la tapa delantera acaba por debajo del interruptor
BATTERY_OUT = 0.05  # m que se desliza la batería hacia atrás para sacarla

TORSO_CONTENTS = (
    # sobre las cajas de cadera yaw, por encima de la salida del cable de su bocina libre, con 0,5 mm de holgura; apoyada en la placa
    # de caderas, bajo la guía del tubo, y sujeta por detrás con los topes de la tapa trasera, que se quita para sacarla
    TorsoItem("batería 2S 1000 mAh", (-0.004, 0.0, HIP_YAW_Z + CASE_FACE + CABLE_EXIT_HEIGHT + 0.0005 + 0.0075), (0.0175, 0.035, 0.0075),
              mount="placa de caderas"),
    TorsoItem("Orange Pi con disipador", (0.026, 0.0, TORSO_CENTER_Z + 0.009), (0.006, 0.0325, 0.016),
              ("Orange Pi Zero 3W de 4 GB", "disipador del ordenador")),
    # en el centro de la pelvis, pegada con 3 mm de cinta de espuma (la caja es la placa de 25,4 × 17,8 mm con sus chips, Adafruit 4754)
    TorsoItem("IMU", (0.0, 0.0, FLOOR_TOP + 0.0045), (0.0089, 0.0127, 0.0015), ("IMU BNO085 en placa",)),
    # placa de 20 × 30 mm pegada con cinta de espuma, con las cinco tomas del bus encima y las clavijas puestas: reparte la batería
    TorsoItem("placa del bus", (0.021, 0.0, FLOOR_TOP + 0.006), (0.010, 0.015, 0.006), ("adaptador del bus de servos (semidúplex)",),
              "tubo del tronco"),
    TorsoItem("regulador de 5 V", (0.0215, -0.024, FLOOR_TOP + 0.003), (0.011, 0.0085, 0.003), ("regulador de 5 V y 3 A",),
              "tubo del tronco"),
    # de balancín de 10 A, encajado en la tapa delantera por encima de la Orange Pi: delante del tronco no se mueve nada (en el techo
    # chocaría con la cabeza al girar); el cuerpo entra 18 mm con los terminales
    TorsoItem("interruptor", SWITCH_CENTER, (0.009, 0.0105, 0.0075), ("interruptor y conector de batería",),
              "tapa delantera del tronco"),
    # XT30 de la batería con su pareja, detrás de ella y por encima de su camino de salida: el cable de la batería sube hasta él, y el
    # del robot sigue por arriba; se desenchufa antes de sacarla
    TorsoItem("conector de la batería", (-0.0254, 0.0, 0.2197), (0.0026, 0.016, 0.0051)),
)


LIMBS = {"hip_yaw": "pierna", "hip_roll": "pierna", "thigh": "pierna", "shin": "pierna", "ankle": "pierna", "foot": "pierna",
         "shoulder": "brazo", "arm": "brazo"}


def limb(body):
    """Miembro al que pertenece un cuerpo con lado («left pierna»), o «tronco» para el tronco y la cabeza."""
    side, _, name = body.partition("_")
    return f"{side} {LIMBS[name]}" if name in LIMBS else "tronco"


def side_name(body, side):
    return f"{side}_{body}" if side and body not in ("torso", "head") else body


def servo_sides(servo):
    return (("", 1),) if servo.joint in CENTERED else SIDES


def servo_count():
    return sum(len(servo_sides(servo)) for servo in SERVOS)


def part_masses(battery_g=BATTERY_G):
    """Masa por cuerpo del modelo, en g: servos, piezas y la batería en el tronco."""
    masses = {"torso": battery_g}
    for servo in SERVOS:
        for side, _ in servo_sides(servo):
            body = side_name(servo.case_body, side)
            masses[body] = masses.get(body, 0.0) + SERVO_G
    for part in PARTS:
        for side, _ in (SIDES if part.per_side else (("", 0),)):
            body = part.body.format(side=side)
            masses[body] = masses.get(body, 0.0) + part.grams
    return masses


def total_grams(battery_g=BATTERY_G):
    return sum(part_masses(battery_g).values())


def mirror(vector, sign):
    return np.array([vector[0], sign * vector[1], vector[2]], dtype=float)


def servo_boxes(servo, sign):
    """Cajas del servo en la postura cero, alineadas con los ejes: (nombre, cuerpo sin lado, centro, medias medidas)."""
    axis = np.array(JOINT_AXES[servo.joint], dtype=float)
    long_end = mirror(servo.long_end, sign)
    across = np.cross(axis, long_end)
    shaft = mirror(servo.shaft, sign)

    def box(a_range, u_range, w_range):
        center = shaft + axis * np.mean(a_range) + long_end * np.mean(u_range) + across * np.mean(w_range)
        half = (np.abs(axis) * np.ptp(a_range) + np.abs(long_end) * np.ptp(u_range) + np.abs(across) * np.ptp(w_range)) / 2
        return center, half

    width = (-SERVO_HALF_WIDTH, SERVO_HALF_WIDTH)
    boxes = [("caja", servo.case_body,
              *box((-SERVO_HALF_THICKNESS, SERVO_HALF_THICKNESS), (-SERVO_SHORT_END, SERVO_LONG_END), width))]
    if servo.plate_side:
        side = 1 if np.dot(mirror(servo.plate_side, sign), axis) > 0 else -1
        a_range = sorted((side * (SERVO_HALF_THICKNESS + HORN + servo.lift), side * (ARM_OUTER + servo.lift)))
        boxes.append(("placa", servo.bracket_body, *box(a_range, width, width)))
    else:
        for side, label in ((1, "brazo+"), (-1, "brazo-")):
            a_range = sorted((side * (SERVO_HALF_THICKNESS + HORN), side * ARM_OUTER))
            boxes.append((label, servo.bracket_body, *box(a_range, (-servo.gap - WALL, HORN_RADIUS), (-HORN_RADIUS, HORN_RADIUS))))
        if not servo.spine:
            boxes.append(("travesaño", servo.bracket_body,
                          *box((-ARM_OUTER, ARM_OUTER), (-servo.gap - WALL, -servo.gap), (-HORN_RADIUS, HORN_RADIUS))))
    return boxes


def structure_boxes():
    """Cajas que no son de servo, en la postura cero: (nombre, cuerpo sin lado, signo del lado o 0, centro, medias medidas)."""
    boxes = [("carcasa", "torso", 0, (0.0, 0.0, TORSO_CENTER_Z), TORSO_HALF),
             ("cabeza", "head", 0, (0.0, 0.0, HEAD_CENTER_Z), HEAD_HALF)]
    top = SHOULDER_ROLL[2] - 0.0153 - WALL
    for _, sign in SIDES:
        boxes.append(("lomo de la espinilla", "shin", sign, (-HORN_RADIUS - WALL / 2, sign * LEG_Y, np.mean(SHIN_SPINE)),
                      (WALL / 2, ARM_OUTER, np.ptp(SHIN_SPINE) / 2)))
        boxes.append(("planta", "foot", sign, (FOOT_CENTER_X, sign * LEG_Y, FOOT_PLATE / 2),
                      (FOOT_HALF[0], FOOT_HALF[1], FOOT_PLATE / 2)))
        boxes.append(("barra del brazo", "arm", sign, (0.0, sign * ARM_BAR_Y, (top + HAND_Z) / 2),
                      (*ARM_BAR_HALF, (top - HAND_Z) / 2)))
    return boxes


def all_boxes():
    """Todas las cajas con colisión, en la postura cero: (nombre, cuerpo con lado, centro, medias medidas)."""
    boxes = []
    for servo in SERVOS:
        for side, sign in servo_sides(servo):
            prefix = f"{side}_" if side else ""
            for label, body, center, half in servo_boxes(servo, sign):
                boxes.append((f"{prefix}{servo.joint} {label}", side_name(body, side), center, half))
    for label, body, sign, center, half in structure_boxes():
        side = {1: "left", -1: "right"}.get(sign, "")
        boxes.append((f"{side}_{label}" if side else label, side_name(body, side), np.array(center), np.array(half)))
    return boxes


def add_body_tree(spec, limits=True):
    """Cuerpos y articulaciones del robot en `spec`: el tronco con base libre y el resto colgando de él, cada cuerpo con su origen en el
    eje de la articulación que lo mueve. En el lado derecho, roll y yaw llevan el eje al revés: el mismo ángulo es el mismo movimiento
    en espejo, y los rangos valen para los dos lados. Devuelve {cuerpo: (cuerpo de MjSpec, origen en el sistema del robot en la postura cero)}."""
    torso = spec.worldbody.add_body()
    torso.name = "torso"
    torso.add_freejoint(name="base")
    bodies = {"torso": (torso, np.zeros(3))}
    order = list(CENTERED) + [f"{side}_{joint}" for side, _ in SIDES for joint in LEG_JOINTS + ARM_JOINTS]
    for name in order:
        side, joint = ("", name) if name in CENTERED else name.split("_", 1)
        sign = dict(SIDES).get(side, 1)
        child, parent, point = JOINT_BODIES[joint]
        child, parent = side_name(child, side), side_name(parent, side)
        origin = mirror(point, sign)
        body = bodies[parent][0].add_body()
        body.name = child
        body.pos = origin - bodies[parent][1]
        bodies[child] = (body, origin)
        hinge = body.add_joint()
        hinge.name = name
        hinge.type = mujoco.mjtJoint.mjJNT_HINGE
        hinge.axis = sign * mirror(JOINT_AXES[joint], sign)  # el eje es un vector axial: en espejo, el mismo ángulo da el movimiento simétrico
        hinge.range = JOINT_RANGES[joint]
        hinge.limited = int(limits)
        hinge.armature = hd1910.SERVO["armature"]
    return bodies


def build_model(battery_g=BATTERY_G, mass_scale=1.0, floor=True, collisions=True, limits=True):
    """Modelo de cajas: servos y piezas con su masa repartida por volumen entre las cajas de su cuerpo. Con `collisions`, choca todo
    con todo, también padre con hijo. Sin suelo, colisiones ni topes sirve para dinámica inversa: mj_inverse cuenta la fuerza de un
    tope como si fuera par del servo."""
    masses = {body: grams * mass_scale for body, grams in part_masses(battery_g).items()}
    boxes = all_boxes()
    spec = mujoco.MjSpec()
    spec.compiler.degree = False
    spec.option.timestep = 0.002
    spec.option.disableflags |= int(mujoco.mjtDisableBit.mjDSBL_FILTERPARENT)
    if floor:
        plane = spec.worldbody.add_geom()
        plane.type = mujoco.mjtGeom.mjGEOM_PLANE
        plane.size = [2, 2, 0.1]
    bodies = add_body_tree(spec, limits)
    volumes = {}
    for _, body, _, half in boxes:
        volumes[body] = volumes.get(body, 0.0) + np.prod(half)
    for name, body, center, half in boxes:
        geom = bodies[body][0].add_geom()
        geom.name = name
        geom.type = mujoco.mjtGeom.mjGEOM_BOX
        geom.pos = np.asarray(center) - bodies[body][1]
        geom.size = half
        geom.mass = masses[body] * GRAMS * np.prod(half) / volumes[body]
        geom.contype = geom.conaffinity = 1 if collisions else 0
        geom.friction = [0.8, 0.01, 0.001]
    bodies["torso"][0].add_site(name="pelvis", pos=[0, 0, TORSO_BOTTOM_Z])
    for side, sign in SIDES:
        body, origin = bodies[f"{side}_foot"]
        body.add_site(name=f"{side}_sole", pos=np.array([FOOT_CENTER_X, sign * LEG_Y, 0.0]) - origin)
        body, origin = bodies[f"{side}_arm"]
        body.add_site(name=f"{side}_hand", pos=np.array([0.0, sign * ARM_BAR_Y, HAND_Z]) - origin)
    return spec.compile()


def hinge_names(model):
    return [model.joint(index).name for index in range(model.njnt) if model.jnt_type[index] == mujoco.mjtJoint.mjJNT_HINGE]
