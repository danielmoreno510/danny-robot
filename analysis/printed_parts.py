"""
Piezas impresas del robot, con su forma real, sacadas de las medidas de `robot_design.py`. Módulo compartido.

Cada pieza es una lista de primitivas (cajas y cilindros o conos con eje en x, y o z) que se suman y después se restan, en el sistema del
robot en la postura cero, en metros. La misma lista la convierte en sólido `solid()` para las comprobaciones y las STL, y la dibuja el
script de Fusion BuildPrintedParts, así que las dos formas son la misma. Están las piezas de las piernas, el tronco y los brazos; falta la cabeza.

Dos formas de unirse a un servo:
- **Brazo sobre una bocina** (`horn_arm`): placa de 2,5 mm a 3 mm de la caja, con un resalte (`horn_seat`) que baja 0,55 mm hasta
  apoyar en la bocina, que sobresale 2,55. Lo que gira con la bocina.
- **Placa de sujeción** (`holder_plate`): placa de 2,5 mm pegada a la cara de la caja, del mismo contorno que la caja y con un hueco de
  R8,6 para la bocina, atornillada a los cuatro agujeros de las esquinas menos los que caen en la ranura por la que pasa la bocina
  (`SLOTS`). Queda entre la caja y el brazo, a 0,5 mm de él. Como no sale
  del contorno de la caja, no choca con nada que no chocara ya con la caja.

Datos del servo y su fuente: bocina de Ø16 con ocho agujeros de Ø1,6 cada 45° en un círculo de Ø12, y cuatro agujeros de fijación de
Ø1,6 en las esquinas de cada cara de bocina, a 30 × 16 y centrados en la caja (plano oficial; el dueño confirmó los cuatro de cada cara
el 6 de diciembre). Cada bocina sobresale 2,55 mm de la caja (27,9 de bocina a bocina, medido el 6 de diciembre), y la cabeza de su tornillo central mide Ø5
y sobresale 0,6 y 1,1 mm (28,5 y 29,6 sobre los tornillos). Tornillos de cabeza plana: hay de muchos largos (dato del dueño). Sin medir, y por eso marcado (E): el
fondo de los agujeros y la cabeza de los tornillos. La orientación de los agujeros de bocina en la pieza da igual: la bocina se monta
alineada con ellos y el cero se corrige después con `set_servo_offset.py`.
"""

from dataclasses import dataclass, replace

import manifold3d
import numpy as np

import cable_routes
import robot_design as design

PETG_DENSITY = 1270.0  # kg/m³ (V, fabricante); las piezas de 2,5 mm salen macizas con 0,4 mm de boquilla
TPU_DENSITY = 1210.0  # kg/m³ (V, fabricante)
SOLE = 0.001  # suela de TPU bajo la planta, impresa en la misma pieza (impresora multimaterial)
HORN_GAP = 0.0004  # hueco entre la caja y el disco de la bocina (robot anterior); el disco llega hasta design.HORN_TOP
HORN_HOLE_RADIUS = 0.006  # círculo de Ø12 de los agujeros de bocina
CASE_HOLES = (0.015, 0.008)  # agujeros de fijación: ±15 mm a lo largo y ±8 a lo ancho, desde el centro de la caja
CLEARANCE = design.CLEARANCE
HORN_CUTOUT = design.HORN_RADIUS + CLEARANCE + 0.0001  # +0,1 mm: los cilindros son polígonos de 48 lados
SCREW_HOLE = 0.0011  # radio del paso para M2 (E)
SCREW_HEAD = 0.0019  # radio de la cabeza plana M2 (E); avellanado a 90°
# Tornillos: M2 autorroscantes avellanados del kit del dueño (cabeza de Ø3,56; largos con la cabeza, en mm). Rosca que funcionó en el
# robot anterior (diciembre de 2026): unos 2,3 mm en la bocina; M2 × 5 a la caja. El fondo de los agujeros no se ha medido: se elige el
# más largo del kit que deja entre BITE_MIN y el tope de cada unión. En la bocina, el tope es lo que sobresale de la caja menos 0,3 mm
# (E), para que la punta no llegue a la cara de la caja; en la caja, BITE_MAX (E, sin medir el fondo).
SCREW_KIT = (4, 5, 6, 8, 10, 12, 16, 20)
KIT_HEAD_RADIUS = 0.00178
BITE_MIN, BITE_MAX = 0.002, 0.0033
HORN_BITE_MAX = design.HORN_TOP - design.CASE_FACE - 0.0003
CENTER_RELIEF = 0.003  # radio del hueco para la cabeza del tornillo central de la bocina (Ø5, medida)
SEGMENTS = 48
THROUGH = 0.0005  # lo que sobresalen los taladros para cortar limpio


@dataclass(frozen=True)
class Primitive:
    """Caja (`start` y `end` son esquinas opuestas) o cilindro y cono (de `start` a `end`, eje en x, y o z, radios `radius` y
    `end_radius`). `cut` la resta de la suma de todas las demás."""
    shape: str
    start: tuple
    end: tuple
    radius: float = 0.0
    end_radius: float = 0.0
    cut: bool = False


@dataclass(frozen=True)
class PrintedPart:
    name: str
    body: str  # cuerpo del modelo, sin lado
    material: str
    primitives: tuple
    screws: tuple = ()  # (cantidad, descripción)
    per_side: bool = True  # False: una sola pieza centrada, que ya lleva los dos lados


def box(start, end, cut=False):
    start, end = np.asarray(start, dtype=float), np.asarray(end, dtype=float)
    return Primitive("caja", tuple(np.minimum(start, end)), tuple(np.maximum(start, end)), cut=cut)


def cylinder(start, end, radius, end_radius=None, cut=False):
    return Primitive("cilindro", tuple(map(float, start)), tuple(map(float, end)), radius,
                     radius if end_radius is None else end_radius, cut)


def servo(joint):
    return next(item for item in design.SERVOS if item.joint == joint)


def frame(joint):
    """Eje del servo (lado izquierdo), su eje de giro, hacia dónde va el extremo largo y la dirección de lo ancho."""
    item = servo(joint)
    axis = np.array(design.JOINT_AXES[joint], dtype=float)
    long_end = np.array(item.long_end, dtype=float)
    return np.array(item.shaft, dtype=float), axis, long_end, np.cross(axis, long_end)


def local_box(joint, a_range, u_range, w_range, cut=False):
    """Caja en el sistema del servo: `a` a lo largo del eje desde el plano medio, `u` hacia el extremo largo, `w` a lo ancho."""
    shaft, axis, long_end, across = frame(joint)
    corners = [shaft + axis * a + long_end * u + across * w for a in a_range for u in u_range for w in w_range]
    return box(np.min(corners, axis=0), np.max(corners, axis=0), cut)


def countersunk_hole(center, axis, side, inner, outer):
    """Taladro de M2 entre las distancias `inner` y `outer` del plano medio, avellanado en `outer`."""
    depth = SCREW_HEAD - SCREW_HOLE
    return [cylinder(center + axis * side * (inner - THROUGH), center + axis * side * (outer + THROUGH), SCREW_HOLE, cut=True),
            cylinder(center + axis * side * (outer - depth), center + axis * side * (outer + THROUGH), SCREW_HOLE,
                     SCREW_HEAD + THROUGH, cut=True)]


def horn_arm(joint, side, toward, reach):
    """Brazo de soporte sobre la bocina del lado `side` (1 o −1, a lo largo del eje): placa de 16 mm de ancho redonda alrededor del eje y
    alargada `reach` en la dirección `toward`, con cuatro agujeros avellanados por fuera y el hueco de la cabeza del tornillo central."""
    shaft, axis, _, _ = frame(joint)
    toward = np.asarray(toward, dtype=float)
    across = np.cross(axis, toward)
    inner, outer = design.SERVO_HALF_THICKNESS + design.HORN, design.ARM_OUTER
    face_in, face_out = shaft + axis * side * inner, shaft + axis * side * outer
    corner = design.HORN_RADIUS * across
    parts = [cylinder(face_in, face_out, design.HORN_RADIUS),
             box(face_in - corner, face_out + corner + toward * reach)]
    return parts + horn_seat(shaft, axis, side, toward, across)


def horn_seat(shaft, axis, side, toward, across, lift=0.0):
    """Resalte de Ø16 que baja del brazo hasta apoyar en la bocina, entrando en el hueco de la placa de sujeción, con los cuatro
    agujeros avellanados por fuera del brazo y el hueco de la cabeza del tornillo central. `lift`: el brazo está más lejos de la bocina."""
    inner, outer = design.HORN_TOP, design.ARM_OUTER + lift
    parts = [cylinder(shaft + axis * side * inner, shaft + axis * side * (design.SERVO_HALF_THICKNESS + design.HORN + lift + THROUGH),
                      design.HORN_RADIUS)]  # entra THROUGH en el brazo: un solo sólido
    for angle in np.radians([45, 135, 225, 315]):
        parts += countersunk_hole(shaft + HORN_HOLE_RADIUS * (np.cos(angle) * toward + np.sin(angle) * across), axis, side, inner, outer)
    parts.append(cylinder(shaft + axis * side * (inner - THROUGH), shaft + axis * side * (outer + THROUGH), CENTER_RELIEF, cut=True))
    return parts


def u_arms(joint, toward, reach):
    return horn_arm(joint, 1, toward, reach) + horn_arm(joint, -1, toward, reach)


def free_sign(joint):
    """1 o −1: hacia dónde da, a lo largo del eje, la cara de la bocina libre, la de las tomas del bus."""
    item = servo(joint)
    return int(np.sign(np.dot(item.free_side, design.JOINT_AXES[joint])))


def cable_exits(joint, grow=0.0):
    """Salida del cable de cada toma (una por cara ancha), en la cara de la bocina libre: la toma a ras y el cable doblado hacia el
    borde y bajando por la cara ancha (E). Si el servo tiene `cable_edge`, los dos salen por ese borde: el otro cable cruza la cara.
    `grow` la agranda por todos lados, para el hueco de las piezas."""
    side = free_sign(joint)
    a_range = sorted((side * (design.CASE_FACE - design.CABLE_EXIT_DROP - grow), side * (design.CASE_FACE + design.CABLE_EXIT_HEIGHT + grow)))
    u_range = (design.SOCKET_U[0] - grow, design.SOCKET_U[1] + grow)
    edge = servo(joint).cable_edge
    exits = []
    for w in (edge,) if edge else (1, -1):
        w_range = sorted((w * (design.SERVO_HALF_WIDTH - design.SOCKET_DEPTH - grow), w * (design.SERVO_HALF_WIDTH + design.CABLE_EXIT_OUT + grow)))
        exits.append(local_box(joint, a_range, u_range, w_range, cut=grow > 0))
    if edge:  # el otro cable cruza la cara, más allá de la bocina, hasta el borde por el que salen los dos; empieza sobre su toma,
              # a 0,5 mm de la pared contra la que está la cara ancha
        face = sorted((side * (design.CASE_FACE - grow), side * (design.CASE_FACE + design.CABLE_EXIT_HEIGHT + grow)))
        exits.append(local_box(joint, face, (design.CABLE_CROSS_U[0] - grow, design.CABLE_CROSS_U[1] + grow),
                               sorted((-edge * (design.SERVO_HALF_WIDTH - CLEARANCE + grow), edge * design.SERVO_HALF_WIDTH)), cut=grow > 0))
    return exits


def holder_plate(joint, side, screws=True):
    """Placa de sujeción sobre la cara de la caja del lado `side`: contorno de la caja, hueco para la bocina y cuatro tornillos (sin
    ellos con `screws` falso: la placa solo encaja la caja). En la cara de la bocina libre, también hueco para la salida del cable de
    las dos tomas. Si el servo está en `SLOTS`, una ranura del ancho del hueco de la bocina hasta el borde de la placa, por la que pasa la
    bocina al meter el servo deslizando entre dos placas (las bocinas no se quitan); los tornillos que caen en ella no se ponen."""
    shaft, axis, long_end, across = frame(joint)
    inner, outer = design.SERVO_HALF_THICKNESS, design.SERVO_HALF_THICKNESS + design.WALL
    length = (-design.SERVO_SHORT_END, design.SERVO_LONG_END)
    width = (-design.SERVO_HALF_WIDTH, design.SERVO_HALF_WIDTH)
    parts = [local_box(joint, sorted((side * inner, side * outer)), length, width),
             cylinder(shaft + axis * side * (inner - THROUGH), shaft + axis * side * (outer + THROUGH), HORN_CUTOUT, cut=True)]
    for u, w in case_screw_spots(joint) if screws else ():
        parts += countersunk_hole(shaft + long_end * u + across * w, axis, side, inner, outer)
    if side == free_sign(joint):
        parts += cable_exits(joint, CLEARANCE)
    slot = slot_range(joint)
    if slot is not None:
        parts.append(local_box(joint, sorted((side * (inner - THROUGH), side * (outer + THROUGH))), *slot, cut=True))
    return parts


def case_screw_spots(joint):
    """Tornillos de una placa de sujeción, en coordenadas de la caja (a lo largo, a lo ancho): los cuatro agujeros de la caja menos
    los que caen en la ranura de la bocina."""
    middle = (design.SERVO_LONG_END - design.SERVO_SHORT_END) / 2
    slot = slot_range(joint)
    return [(u, w) for u in (middle - CASE_HOLES[0], middle + CASE_HOLES[0]) for w in (-CASE_HOLES[1], CASE_HOLES[1])
            if slot is None or not (slot[0][0] - SCREW_HEAD < u < slot[0][1] + SCREW_HEAD
                                    and slot[1][0] - SCREW_HEAD < w < slot[1][1] + SCREW_HEAD)]


def case_screws(*joints):
    """Tornillos de caja de los servos `joints`, sujetos entre dos placas."""
    return 2 * sum(len(case_screw_spots(joint)) for joint in joints)


def slot_range(joint):
    """La ranura de la placa de sujeción en coordenadas de la caja (a lo largo, a lo ancho), o None. Si entre la ranura y el borde de
    la placa quedaría una tira más estrecha que una pared, la ranura llega al borde: la tira no sujeta nada y se imprimiría en el aire."""
    if joint not in SLOTS:
        return None
    half = HORN_CUTOUT
    slot = {"corto": ((-design.SERVO_SHORT_END - THROUGH, 0.0), (-half, half)),
            "+w": ((-half, half), (0.0, design.SERVO_HALF_WIDTH + THROUGH)),
            "−w": ((-half, half), (-design.SERVO_HALF_WIDTH - THROUGH, 0.0)),
            "largo": ((0.0, design.SERVO_LONG_END + THROUGH), (-half, half))}[SLOTS[joint]]
    edges = ((-design.SERVO_SHORT_END, design.SERVO_LONG_END), (-design.SERVO_HALF_WIDTH, design.SERVO_HALF_WIDTH))
    return tuple((edge_low - THROUGH if low - edge_low < design.WALL else low, edge_high + THROUGH if edge_high - high < design.WALL else high)
                 for (low, high), (edge_low, edge_high) in zip(slot, edges))


# Servos entre dos placas, que entran deslizando con sus bocinas: lado de la placa por el que sale la ranura de la bocina ("corto" o
# "largo": un extremo de la caja; "+w" o "−w": a lo ancho). Elegido con `plan_assembly.py`, el primero por el que entra. Cadera yaw no:
# entra con la pierna y la placa de caderas ya atornillada, por la boca de atrás del tronco (`hip_plate`, `hip_yaw_entry`).
SLOTS = {"ankle_roll": "corto", "ankle_pitch": "corto", "knee": "corto", "hip_roll": "+w", "hip_pitch": "corto", "shoulder_roll": "corto"}
SCREWDRIVER = 0.002  # radio del paso del destornillador: 1,75 mm de caña (E) y holgura


def holder_plates(joint):
    return holder_plate(joint, 1) + holder_plate(joint, -1)


def screw_bite(length, plate):
    """Rosca dentro de la bocina o de la caja (m) de un tornillo del kit de `length` mm por una placa de `plate` m: la cabeza se hunde
    en el avellanado hasta donde su diámetro lo llena."""
    sink = SCREW_HEAD - KIT_HEAD_RADIUS  # avellanado a 90°: tanto radio de más, tanta profundidad
    return length * 1e-3 + sink - plate


def screw_length(plate, deepest=BITE_MAX):
    """El tornillo más largo del kit que atraviesa `plate` y deja en la bocina o la caja entre BITE_MIN y `deepest` de rosca (mm)."""
    fits = [length for length in SCREW_KIT if BITE_MIN <= screw_bite(length, plate) <= deepest]
    if not fits:
        raise ValueError(f"ningún tornillo del kit sirve para {plate * 1e3:.2f} mm de placa")
    return max(fits)


HORN_SCREWS = f"M2 × {screw_length(design.ARM_OUTER - design.HORN_TOP, HORN_BITE_MAX)} de cabeza plana"  # brazo y resalte
CASE_SCREWS = f"M2 × {screw_length(design.WALL)} de cabeza plana"  # placa de sujeción
Y = design.LEG_Y
INSIDE = (Y - design.SERVO_HALF_THICKNESS - design.WALL, Y + design.SERVO_HALF_THICKNESS + design.WALL)  # entre las placas de sujeción
ANKLE_WALL_BOTTOM = 0.014  # la pared no baja más: debajo barre la planta del pie al inclinarse en roll
ANKLE_TOP = design.ANKLE_PITCH_Z + design.SERVO_SHORT_END
DECK = 0.003  # cubierta del bloque de tobillo
HIP_WALL_TOP = design.HIP_PITCH_Z + 0.0095  # más alto, tapa los tornillos de la U de cadera roll y los de arriba de la placa delantera de su caja
ANKLE_WALL_TOP = ANKLE_TOP - 0.006  # más alto, tapa los tornillos de arriba de la placa trasera de tobillo roll
HIP_BRIDGE = 0.005


def foot():
    """Planta de PETG con los brazos de la U de tobillo roll; la suela de TPU es otra pieza del mismo cuerpo."""
    x0, x1 = design.FOOT_CENTER_X - design.FOOT_HALF[0], design.FOOT_CENTER_X + design.FOOT_HALF[0]
    plate = [box((x0, Y - design.FOOT_HALF[1], SOLE), (x1, Y + design.FOOT_HALF[1], design.FOOT_PLATE))]
    plate += u_arms("ankle_roll", (0, 0, -1), design.ANKLE_ROLL_Z - SOLE - THROUGH)  # el brazo baja hasta meterse en la planta
    return PrintedPart("pie", "foot", "PETG", tuple(plate), ((8, f"{HORN_SCREWS}, bocinas de tobillo roll"),))


def sole():
    x0, x1 = design.FOOT_CENTER_X - design.FOOT_HALF[0], design.FOOT_CENTER_X + design.FOOT_HALF[0]
    return PrintedPart("suela", "foot", "TPU", (box((x0, Y - design.FOOT_HALF[1], 0.0), (x1, Y + design.FOOT_HALF[1], SOLE)),))


def ankle_block():
    """Une las cajas de tobillo pitch y roll: placas de sujeción en las cuatro caras, una pared contra la cara delantera de la caja de
    pitch, que no llega arriba y tiene una ventana abajo para dejar pasar el destornillador, una cubierta hasta la placa trasera de roll, por encima de lo que barre el brazo del pie, y un puente sobre la caja de roll
    hasta su placa delantera."""
    pitch_front = design.SERVO_HALF_WIDTH  # cara delantera de la caja de tobillo pitch
    roll_back = design.ANKLE_ROLL_X - design.SERVO_HALF_THICKNESS - design.WALL
    roll_front = design.ANKLE_ROLL_X + design.SERVO_HALF_THICKNESS + design.WALL
    foot_arm_top = design.ANKLE_ROLL_Z + design.HORN_RADIUS + CLEARANCE * 2
    roll_top = design.ANKLE_ROLL_Z + design.SERVO_LONG_END
    parts = holder_plates("ankle_pitch") + holder_plates("ankle_roll")
    parts.append(box((pitch_front, INSIDE[0], ANKLE_WALL_BOTTOM), (pitch_front + design.WALL, INSIDE[1], ANKLE_WALL_TOP)))
    reach = HORN_HOLE_RADIUS * np.sqrt(0.5) + SCREWDRIVER + CLEARANCE  # ventana para atornillar el brazo de atrás del pie a su bocina
    parts.append(box((pitch_front - THROUGH, Y - reach, ANKLE_WALL_BOTTOM - THROUGH),
                     (pitch_front + design.WALL + THROUGH, Y + reach, design.ANKLE_ROLL_Z + reach), cut=True))
    parts.append(box((pitch_front, INSIDE[0], foot_arm_top), (roll_back + design.WALL, INSIDE[1], foot_arm_top + DECK)))
    parts.append(box((roll_back, Y - design.SERVO_HALF_WIDTH, roll_top), (roll_front, Y + design.SERVO_HALF_WIDTH, roll_top + design.WALL)))
    return PrintedPart("bloque de tobillo", "ankle", "PETG", tuple(_cuts_last(parts)), ((case_screws("ankle_pitch", "ankle_roll"), f"{CASE_SCREWS} a las cajas"),))


def shin():
    """Dos placas laterales de la bocina de rodilla a la de tobillo pitch, unidas por el lomo de atrás."""
    length = design.KNEE_Z - design.ANKLE_PITCH_Z
    parts = u_arms("ankle_pitch", (0, 0, 1), length) + u_arms("knee", (0, 0, -1), length)
    back = -design.HORN_RADIUS
    parts.append(box((back - design.WALL, Y - design.ARM_OUTER, design.SHIN_SPINE[0]), (back, Y + design.ARM_OUTER, design.SHIN_SPINE[1])))
    return PrintedPart("espinilla", "shin", "PETG", tuple(_cuts_last(parts)), ((16, f"{HORN_SCREWS}, bocinas de rodilla y tobillo pitch"),))


def thigh():
    """La U de cadera pitch, con su travesaño debajo de la caja de cadera pitch, y las placas de sujeción de la caja de rodilla, que suben
    hasta el travesaño."""
    hip = servo("hip_pitch")
    reach = hip.gap + design.WALL
    bar_bottom = design.HIP_PITCH_Z - reach
    knee_top = design.KNEE_Z + design.SERVO_LONG_END
    parts = u_arms("hip_pitch", (0, 0, -1), reach) + holder_plates("knee")
    parts.append(box((-design.HORN_RADIUS, Y - design.ARM_OUTER, bar_bottom), (design.HORN_RADIUS, Y + design.ARM_OUTER, bar_bottom + design.WALL)))
    for low, high in ((INSIDE[0], Y - design.SERVO_HALF_THICKNESS), (Y + design.SERVO_HALF_THICKNESS, INSIDE[1])):
        parts.append(box((-design.HORN_RADIUS, low, knee_top - design.WALL), (design.HORN_RADIUS, high, bar_bottom + design.WALL)))
    return PrintedPart("muslo", "thigh", "PETG", tuple(_cuts_last(parts)),
                       ((8, f"{HORN_SCREWS}, bocinas de cadera pitch"), (case_screws("knee"), f"{CASE_SCREWS} a la caja de rodilla")))


def hip_block():
    """Une las cajas de cadera roll y pitch: placas de sujeción en las cuatro caras, una pared detrás de la caja de pitch, un puente de
    5 mm desde ella hasta la placa delantera de roll, por debajo de lo que barre la U de cadera roll y por encima de lo que barre el muslo,
    y otro sobre la caja de roll que une sus dos placas."""
    pitch_back = -design.SERVO_HALF_WIDTH
    roll_front = design.HIP_ROLL_X + design.SERVO_HALF_THICKNESS
    parts = holder_plates("hip_roll") + holder_plates("hip_pitch")
    parts.append(box((pitch_back - design.WALL, INSIDE[0], design.HIP_PITCH_Z), (pitch_back, INSIDE[1], HIP_WALL_TOP)))
    parts.append(box((roll_front, INSIDE[0], design.HIP_PITCH_Z), (pitch_back, INSIDE[1], design.HIP_PITCH_Z + HIP_BRIDGE)))
    roll_top = design.HIP_ROLL_Z + design.SERVO_SHORT_END  # puente sobre la caja de roll hasta su placa trasera, bajo el travesaño
    parts.append(box((design.HIP_ROLL_X - design.SERVO_HALF_THICKNESS - design.WALL, Y - design.HORN_RADIUS, roll_top),
                     (roll_front + design.WALL, Y + design.HORN_RADIUS, roll_top + design.WALL)))
    return PrintedPart("bloque de cadera", "hip_roll", "PETG", tuple(_cuts_last(parts)),
                       ((case_screws("hip_roll", "hip_pitch"), f"{CASE_SCREWS} a las cajas"),))


def hip_yaw_link():
    """Placa bajo la bocina de cadera yaw, la U de cadera roll con su travesaño arriba y una unión entre las dos."""
    roll = servo("hip_roll")
    reach = roll.gap + design.WALL
    plate_low = design.HIP_YAW_Z - design.ARM_OUTER
    plate_high = design.HIP_YAW_Z - design.SERVO_HALF_THICKNESS - design.HORN
    bar_low = design.HIP_ROLL_Z + roll.gap
    arm_front = design.HIP_ROLL_X + design.ARM_OUTER
    half = design.SERVO_HALF_WIDTH
    parts = [box((-half, Y - half, plate_low), (half, Y + half, plate_high))]
    shaft = np.array((0.0, Y, design.HIP_YAW_Z))
    down = np.array((0.0, 0.0, 1.0))
    parts += horn_seat(shaft, down, -1, np.array((1.0, 0.0, 0.0)), np.array((0.0, 1.0, 0.0)))
    parts += u_arms("hip_roll", (0, 0, 1), reach)
    parts.append(box((design.HIP_ROLL_X - design.ARM_OUTER, Y - design.HORN_RADIUS, bar_low),
                     (arm_front, Y + design.HORN_RADIUS, bar_low + design.WALL)))
    # La unión no llega a la placa por debajo de ella: al girar la cadera roll, la esquina de arriba de las placas de sujeción de la
    # caja de cadera pitch sube hasta 0,4 mm de x = −10. Solo se une a la placa a la altura de la placa.
    notch = -half - 0.001
    parts.append(box((arm_front - design.WALL, Y - design.HORN_RADIUS, bar_low), (notch, Y + design.HORN_RADIUS, plate_high)))
    parts.append(box((notch - 0.0005, Y - design.HORN_RADIUS, plate_low), (-half + 0.0005, Y + design.HORN_RADIUS, plate_high)))
    return PrintedPart("eslabón de cadera", "hip_yaw", "PETG", tuple(_cuts_last(parts)),
                       ((4, f"{HORN_SCREWS}, bocina de cadera yaw"), (8, f"{HORN_SCREWS}, bocinas de cadera roll")))


TORSO_X = design.TORSO_HALF[0] - design.SHELL_WALL  # el tubo del tronco llega hasta aquí; las tapas cierran de ahí a la cara
TAB = 0.005  # tacos de las esquinas del tubo, donde se atornillan las tapas
PILOT = 0.0008  # radio del agujero para que un M2 rosque en PETG (E)
LID_FRAME = 0.010  # marco de las tapas alrededor de la ventana
TORSO_WALLS = (design.TORSO_BOTTOM_Z, design.TORSO_TOP_Z)
RAIL = 0.002  # grueso de la guía de arriba de la batería y de los rebordes de la placa de caderas
RAIL_LAP = 0.001  # lo que la guía de arriba entra sobre la batería
HIP_PLATE_STOP = (0.0005, design.WALL, 0.006)  # tacos de la placa de caderas delante de la batería: hueco, grueso y alto sobre la placa
HIP_PLATE_SCREW_Y = (0.031, 0.036)  # y de los tacos, m: entre los cables que suben delante de la batería y el reborde de la pared
HIP_PLATE_BOSS = 0.005  # largo, a lo largo de x, de los tacos del tubo en los que roscan
HIP_PLATE_WINDOW = ((-0.0195, 0.005), 0.013)  # ventana entre las dos cajas, para aligerar: x, m, y medio ancho; deja 5 mm hasta cada caja


def battery():
    return next(item for item in design.TORSO_CONTENTS if item.name.startswith("batería"))


def hip_plate_box():
    """(x, y, z) bajo y alto de la placa de caderas, sin sus tacos: de la cara de arriba de las cajas de cadera yaw a la batería, que
    apoya en ella; de pared a pared, y del extremo largo de la caja al hueco de delante de la batería. Más adelante suben cables."""
    center, half = np.array(battery().center), np.array(battery().half)
    low = (-design.SERVO_LONG_END, -(design.TORSO_HALF[1] - design.SHELL_WALL), design.HIP_YAW_Z + design.SERVO_HALF_THICKNESS)
    high = (center[0] + half[0] + HIP_PLATE_STOP[0], design.TORSO_HALF[1] - design.SHELL_WALL, center[2] - half[2])
    return np.array(low), np.array(high)


def hip_plate_screws():
    """Centro de la cara de la cabeza de los dos tornillos de la placa de caderas al tubo, en la cara de atrás de sus tacos."""
    low, high = hip_plate_box()
    return [np.array((high[0], sign * np.mean(HIP_PLATE_SCREW_Y), high[2] + HIP_PLATE_STOP[2] / 2)) for sign in (1, -1)]


def hip_plate():
    """Placa de caderas: sujeta por arriba las dos cajas de cadera yaw, con cuatro tornillos cada una, y es el suelo de la batería. Se
    atornilla a los servos en la mesa, y entra en el tronco con las dos piernas por la boca de atrás: sus bordes, bajo los rebordes de
    las paredes del tubo, y las cajas, sobre el suelo, la sujetan arriba y abajo; dos tornillos, de sus tacos a los del tubo, hacia
    delante. Los tacos son también el tope de delante de la batería. Entre las cajas tiene una ventana para aligerar. Se imprime
    tumbada."""
    low, high = hip_plate_box()
    inner, outer = design.SERVO_HALF_THICKNESS, high[2] - design.HIP_YAW_Z
    _, thick, rise = HIP_PLATE_STOP
    shaft, axis, long_end, across = frame("hip_yaw")
    parts = [box(low, high)]
    for screw in hip_plate_screws():
        side = np.sign(screw[1])
        parts.append(box((high[0], side * HIP_PLATE_SCREW_Y[0], low[2]), (high[0] + thick, side * HIP_PLATE_SCREW_Y[1], high[2] + rise)))
        parts += countersunk_hole(screw * (0, 1, 1), np.array((-1.0, 0.0, 0.0)), 1, -(high[0] + thick), -high[0])
    cuts = [cylinder(shaft + axis * (inner - THROUGH), shaft + axis * (outer + THROUGH), HORN_CUTOUT, cut=True)]
    for u, w in case_screw_spots("hip_yaw"):
        cuts += countersunk_hole(shaft + long_end * u + across * w, axis, 1, inner, outer)
    cuts += cable_exits("hip_yaw", CLEARANCE)
    parts += both_sides(cuts)
    (back, front), half_width = HIP_PLATE_WINDOW
    parts.append(box((back, -half_width, low[2] - THROUGH), (front, half_width, high[2] + THROUGH), cut=True))
    plate = outer - inner
    return PrintedPart("placa de caderas", "torso", "PETG", tuple(_cuts_last(parts)),
                       ((8, f"M2 × {screw_length(plate)} de cabeza plana a las cajas de cadera yaw"),
                        (2, f"{CASE_SCREWS} a los tacos del tubo")), per_side=False)


def battery_rails():
    """En la pared izquierda (en el tubo, con su simétrica): el reborde bajo el que entra el borde de la placa de caderas (1,5 mm, al
    lado de la batería y fuera de la bocina de arriba de cadera yaw), la guía de arriba, que sujeta la batería a la holgura, y el taco
    en el que rosca el tornillo de la placa. La batería entra y sale por detrás deslizándose sobre la placa."""
    center, half = np.array(battery().center), np.array(battery().half)
    wall = design.TORSO_HALF[1] - design.SHELL_WALL
    back, front = center[0] - half[0], center[0] + half[0]
    top = center[2] + half[2] + CLEARANCE
    low, high = hip_plate_box()
    screw = hip_plate_screws()[0]
    face = high[0] + HIP_PLATE_STOP[1]
    lip = design.LEG_Y + design.HORN_RADIUS + CLEARANCE  # fuera de la bocina de arriba de cadera yaw, que pasa debajo al entrar
    return [box((-TORSO_X, lip, high[2]), (face, wall, high[2] + RAIL)),
            box((back, center[1] + half[1] - RAIL_LAP, top), (front, wall, top + RAIL)),
            box((face, HIP_PLATE_SCREW_Y[0], low[2]), (face + HIP_PLATE_BOSS, wall, high[2] + HIP_PLATE_STOP[2])),
            cylinder((face - THROUGH, screw[1], screw[2]), (face + HIP_PLATE_BOSS - 0.001, screw[1], screw[2]), PILOT, cut=True)]


def battery_stops():
    """Topes de la tapa trasera detrás de la batería, a los lados, lejos de su cable y su conector: no se mueve hacia atrás."""
    center, half = np.array(battery().center), np.array(battery().half)
    back = center[0] - half[0] - CLEARANCE
    return [box((-TORSO_X, sign * 0.031, center[2] - 0.006), (back, sign * 0.033, center[2] + 0.006)) for sign in (1, -1)]


def hip_yaw_entry():
    """Ranura del suelo por la que pasa la bocina de abajo de la caja de cadera yaw al entrar con la pierna desde la boca de atrás."""
    inner, outer = design.SERVO_HALF_THICKNESS, design.SERVO_HALF_THICKNESS + design.WALL
    return [local_box("hip_yaw", (-outer - THROUGH, -inner + THROUGH), (0.0, TORSO_X + THROUGH), (-HORN_CUTOUT, HORN_CUTOUT), cut=True)]


def both_sides(parts):
    """Las primitivas del lado izquierdo y sus simétricas: para piezas centradas que sujetan servos de los dos lados."""
    return list(parts) + [mirrored(p, -1) for p in parts]


def tab_centers(end):
    """Centro (y, z) de los tornillos de la tapa de delante (`end` 1) o de detrás (−1), en los tacos de las esquinas. Detrás, los de
    abajo van hacia dentro, junto a las cajas de cadera yaw, que entran por esa boca."""
    y = design.TORSO_HALF[1] - design.SHELL_WALL - TAB / 2
    low, high = TORSO_WALLS[0] + design.SHELL_WALL + TAB / 2, TORSO_WALLS[1] - design.SHELL_WALL - TAB / 2
    low_y = y if end > 0 else design.LEG_Y - design.SERVO_HALF_WIDTH - CLEARANCE - TAB / 2
    return [(sign * y_value, z) for sign in (1, -1) for y_value, z in ((low_y, low), (y, high))]


def torso_tube():
    """Suelo, techo y paredes laterales del tronco, abierto por delante y por detrás. Las cajas de cadera yaw apoyan en el suelo y las
    sujeta por arriba la placa de caderas (`hip_plate`), que entra con ellas por la boca de atrás bajo los rebordes de las paredes;
    las de hombro pitch van por fuera y la del cuello por arriba, con una placa de sujeción en cada cara (2,5 mm: la pared de 2 y 0,5
    más sobre el contorno de la caja). Tacos en las ocho esquinas para las tapas, y la guía de arriba de la batería. Se imprime de pie
    sobre la boca de delante (`choose_print_orientation.py`)."""
    half_y, wall = design.TORSO_HALF[1], design.SHELL_WALL
    bottom, top = TORSO_WALLS
    parts = [box((-TORSO_X, -half_y, bottom), (TORSO_X, half_y, bottom + wall)),
             box((-TORSO_X, -half_y, top - wall), (TORSO_X, half_y, top)),
             box((-TORSO_X, half_y - wall, bottom), (TORSO_X, half_y, top)),
             box((-TORSO_X, -half_y, bottom), (TORSO_X, -half_y + wall, top))]
    parts += both_sides(holder_plate("hip_yaw", -1, screws=False) + hip_yaw_entry()
                        + holder_plate("shoulder_pitch", 1) + battery_rails()) + holder_plate("neck_yaw", 1)
    for end in (-1, 1):
        for y, z in tab_centers(end):
            center = np.array((end * (TORSO_X - TAB / 2), y, z))
            parts.append(box(center - TAB / 2, center + TAB / 2))
            parts.append(cylinder((end * (TORSO_X + THROUGH), y, z), (end * (TORSO_X - TAB), y, z), PILOT, cut=True))
    return PrintedPart("tubo del tronco", "torso", "PETG", tuple(_cuts_last(parts)),
                       ((8, f"{CASE_SCREWS} a las cajas de hombro pitch"),
                        (4, f"{CASE_SCREWS} a la caja del cuello")), per_side=False)


def torso_lid(end):
    """Tapa delantera (`end` 1) o trasera (−1): placa de 2 mm con una ventana y un tornillo en cada esquina. La trasera se quita para
    sacar la batería, y lleva dos topes que la sujetan por detrás; la ventana de la delantera ventila la Orange Pi, y por encima de ella
    asoma el balancín del interruptor."""
    half_y, wall = design.TORSO_HALF[1], design.SHELL_WALL
    bottom, top = TORSO_WALLS
    outer = TORSO_X + wall
    window_top = design.FRONT_WINDOW_TOP if end > 0 else top - LID_FRAME
    parts = [box((end * TORSO_X, -half_y, bottom), (end * outer, half_y, top)),
             box((end * (TORSO_X - THROUGH), -half_y + LID_FRAME, bottom + LID_FRAME),
                 (end * (outer + THROUGH), half_y - LID_FRAME, window_top), cut=True)]
    if end > 0:
        (y_low, y_high), (z_low, z_high) = design.SWITCH_OPENING
        parts.append(box((TORSO_X - THROUGH, y_low, z_low), (outer + THROUGH, y_high, z_high), cut=True))
    else:
        parts += battery_stops()
    for y, z in tab_centers(end):
        parts += countersunk_hole(np.array((0.0, y, z)), np.array((1.0, 0.0, 0.0)), end, TORSO_X, outer)
    name = "tapa delantera del tronco" if end > 0 else "tapa trasera del tronco"
    return PrintedPart(name, "torso", "PETG", tuple(_cuts_last(parts)),
                       ((4, f"M2 × {round((wall + TAB - 0.001) * 1e3)} de cabeza plana a los tacos del tubo"),), per_side=False)  # sin asomar del taco


def shoulder_link():
    """Placa sobre la bocina de fuera del hombro pitch y placas de sujeción en las dos caras de la caja de hombro roll, unidas a ella.
    Todo queda fuera de la pared del tronco, así que el hombro pitch gira sin tocarlo. La placa queda a `SHOULDER_CABLE_GAP` más de la
    bocina que en las demás articulaciones, y el resalte llena ese hueco: alrededor de él se enrolla el cable del brazo."""
    pitch = np.array(design.SHOULDER_PITCH)
    roll_low = design.SHOULDER_ROLL[2] - design.SERVO_SHORT_END
    roll_high = design.SHOULDER_ROLL[2] + design.SERVO_LONG_END
    roll_face = design.SHOULDER_ROLL[1] - design.SERVO_HALF_WIDTH
    lift = design.SHOULDER_CABLE_GAP
    inner, outer = pitch[1] + design.SERVO_HALF_THICKNESS + design.HORN + lift, pitch[1] + design.ARM_OUTER + lift
    side_plate = design.SERVO_HALF_THICKNESS + design.WALL
    parts = [box((-side_plate, inner, roll_low), (side_plate, outer, roll_high))]
    parts += horn_seat(pitch, np.array((0.0, 1.0, 0.0)), 1, np.array((0.0, 0.0, 1.0)), np.array((1.0, 0.0, 0.0)), lift)
    parts += holder_plates("shoulder_roll")
    for sign in (1, -1):  # une cada placa de sujeción con la placa de la bocina
        parts.append(box((sign * design.SERVO_HALF_THICKNESS, outer - THROUGH, roll_low), (sign * side_plate, roll_face, roll_high)))
    return PrintedPart("eslabón de hombro", "shoulder", "PETG", tuple(_cuts_last(parts)),
                       ((4, f"M2 × {screw_length(design.ARM_OUTER + lift - design.HORN_TOP, HORN_BITE_MAX)} de cabeza plana, bocina de hombro pitch"), (case_screws("shoulder_roll"), f"{CASE_SCREWS} a la caja de hombro roll")))


def arm():
    """La U sobre las dos bocinas de hombro roll, con su travesaño debajo de la caja, y una barra hueca de 2 mm de pared, cerrada abajo,
    hasta la mano. La barra va a ras de la cara de fuera de la U: la pieza se imprime tumbada sobre esa cara, sin soportes."""
    roll = servo("shoulder_roll")
    y = design.SHOULDER_ROLL[1]
    bar_low = design.SHOULDER_ROLL[2] - roll.gap - design.WALL
    half_x, half_y = design.ARM_BAR_HALF
    wall = design.SHELL_WALL
    parts = u_arms("shoulder_roll", (0, 0, -1), roll.gap + design.WALL)
    parts.append(box((-design.ARM_OUTER, y - design.HORN_RADIUS, bar_low), (design.ARM_OUTER, y + design.HORN_RADIUS, bar_low + design.WALL)))
    bar_y = design.ARM_BAR_Y
    parts.append(box((-half_x, bar_y - half_y, design.HAND_Z), (half_x, bar_y + half_y, bar_low + THROUGH)))
    parts.append(box((-half_x + wall, bar_y - half_y + wall, design.HAND_Z + wall), (half_x - wall, bar_y + half_y - wall, bar_low), cut=True))
    return PrintedPart("brazo", "arm", "PETG", tuple(_cuts_last(parts)), ((8, f"{HORN_SCREWS}, bocinas de hombro roll"),))


def _cuts_last(parts):
    """Las primitivas de suma primero: las restas se aplican a la suma de todas."""
    return [p for p in parts if not p.cut] + [p for p in parts if p.cut]


DENSITY = {"PETG": PETG_DENSITY, "TPU": TPU_DENSITY}


def mirrored(primitive, sign):
    """La primitiva del lado `sign` (1 izquierda, −1 derecha)."""
    return Primitive(primitive.shape, tuple(design.mirror(primitive.start, sign)), tuple(design.mirror(primitive.end, sign)),
                     primitive.radius, primitive.end_radius, primitive.cut)


def primitive_solid(primitive):
    """Sólido de una primitiva, en mm: manifold3d trabaja mejor con números cercanos a uno."""
    start, end = np.array(primitive.start) * 1e3, np.array(primitive.end) * 1e3
    if primitive.shape == "caja":
        low = np.minimum(start, end)
        return manifold3d.Manifold.cube(np.abs(end - start)).translate(low)
    axis = int(np.argmax(np.abs(end - start)))
    length = abs(end[axis] - start[axis])
    radii = (primitive.radius * 1e3, primitive.end_radius * 1e3)
    if end[axis] < start[axis]:
        radii = radii[::-1]
    solid = manifold3d.Manifold.cylinder(length, radii[0], radii[1], SEGMENTS)  # de z = 0 a z = length
    rotate = {0: (0, 90, 0), 1: (-90, 0, 0), 2: (0, 0, 0)}[axis]
    return solid.rotate(rotate).translate(np.minimum(start, end) * (np.arange(3) == axis) + start * (np.arange(3) != axis))


def solid(primitives):
    """Sólido en mm: la suma de las primitivas sin `cut`, menos las de `cut`."""
    added = manifold3d.Manifold.batch_boolean([primitive_solid(p) for p in primitives if not p.cut], manifold3d.OpType.Add)
    cuts = [primitive_solid(p) for p in primitives if p.cut]
    return added - manifold3d.Manifold.batch_boolean(cuts, manifold3d.OpType.Add) if cuts else added


def part_solid(part, sign=1):
    return solid([mirrored(primitive, sign) for primitive in part.primitives])


def part_grams(part):
    return part_solid(part).volume() * 1e-9 * DENSITY[part.material] * 1e3


def write_stl(path, mesh):
    """STL binaria en mm, el formato que esperan los laminadores."""
    vertices = np.asarray(mesh.vert_properties)[:, :3]
    triangles = vertices[np.asarray(mesh.tri_verts)]
    normals = np.cross(triangles[:, 1] - triangles[:, 0], triangles[:, 2] - triangles[:, 0])
    normals /= np.maximum(np.linalg.norm(normals, axis=1, keepdims=True), 1e-12)
    records = np.zeros(len(triangles), dtype=[("normal", "<f4", 3), ("vertices", "<f4", (3, 3)), ("attribute", "<u2")])
    records["normal"], records["vertices"] = normals, triangles
    with open(path, "wb") as handle:
        handle.write(b"Robot Danny".ljust(80, b" ") + np.uint32(len(records)).tobytes())
        handle.write(records.tobytes())


def with_passages(part):
    """La pieza con paso para los cables que la atraviesan (`cable_routes.passages`); en las centradas, también los del lado derecho."""
    cuts = [box(start, end, cut=True) for start, end in cable_routes.passages(part.body)]
    if not part.per_side:
        cuts = both_sides(cuts)
    return replace(part, primitives=part.primitives + tuple(cuts))


PARTS = tuple(with_passages(part) for part in (foot(), sole(), ankle_block(), shin(), thigh(), hip_block(), hip_yaw_link(), torso_tube(),
                                               hip_plate(), torso_lid(1), torso_lid(-1), shoulder_link(), arm()))
