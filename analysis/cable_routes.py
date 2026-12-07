"""
Recorrido de los cables del bus entre servos, en la postura cero y en mm, lado izquierdo: una lista de puntos, cada uno fijo a uno o más
cuerpos. Un punto sobre el eje de una articulación es de los dos cuerpos que une: al girar, el cable solo se tuerce ahí. Lo usan la
comprobación (`check_cable_routes.py`) y las piezas (`printed_parts.py`, que abre paso al cable por las de su mismo cuerpo).

Cómo cruza cada articulación (7 de diciembre): sale de la toma hacia el borde de la caja, sube por fuera de la U de la bocina libre hasta
el eje y sigue por la cara de fuera de la U. En la rodilla y la cadera pitch, la U barre una de las dos tomas por fuera: el cable que no
cruza esa articulación entra por esa toma por debajo de la U. La cadera yaw (±0,5 rad) la cruza un tramo libre a 20 mm del eje, por un
agujero en el suelo del tronco. El hombro pitch (4,1 rad) no se puede cruzar sobre el eje: el cable se enrolla alrededor del resalte de su
bocina, entre la pared del tronco y el eslabón de hombro (`SHOULDER_CABLE_GAP`), y ese tramo se cuenta aparte (`Coil`).
"""

from dataclasses import dataclass

import numpy as np

import robot_design as design

CABLE_RADIUS = 0.0008  # E: cable de tres hilos de unos 1,2 × 3 mm, como un cilindro de Ø1,6
CLEARANCE = design.CLEARANCE
LENGTHS = (0.08, 0.15)  # cables con conector en los dos extremos (dueño, 6 de diciembre)
SLACK = 0.010  # lo que sobra como mínimo en la peor postura
OFF_FACE = design.SERVO_HALF_WIDTH + CABLE_RADIUS + 0.0001  # el cable pegado a la cara ancha, sin tocarla
ABOVE_ARM = design.ARM_OUTER + CLEARANCE + CABLE_RADIUS  # sobre la cara de fuera de una U, desde el plano medio del servo
LAYER = 2 * CABLE_RADIUS + 0.0001  # un cable encima de otro sobre el mismo eje
FLEX_ROOM = 0.005  # lo que se mueve un tramo libre donde atraviesa una pieza: su paso es más ancho
POWER_RADIUS = 0.002  # E: par de cables de 18 AWG de silicona, de la batería a los servos
BUS_BOARD = "placa del bus"
GAP_X = 16.8  # x, mm: entre la batería y la Orange Pi suben los cables a los hombros y al cuello


@dataclass(frozen=True)
class Point:
    bodies: tuple  # cuerpos a los que va fijo (lado izquierdo, sin prefijo); dos si está sobre un eje
    at: tuple  # mm, postura cero
    plug: str = ""  # la articulación del servo cuya toma es este punto: el tramo entra en su caja
    inside: str = ""  # el componente del tronco (`TorsoItem`) en el que se enchufa: el tramo entra en él


@dataclass(frozen=True)
class Coil:
    """Tramo enrollado alrededor del eje de `joint`, entre los puntos `after` (fijo) y `after + 1` (gira con la articulación)."""
    joint: str
    after: int  # el tramo va entre los puntos `after` y `after + 1` de la ruta


@dataclass(frozen=True)
class Route:
    name: str
    limb: str  # "pierna" o "brazo": qué recorrido de posturas lo mueve; "tronco": no se mueve
    points: tuple
    coil: Coil = None
    centered: bool = False  # uno solo, no uno por lado
    radius: float = CABLE_RADIUS
    lengths: tuple = LENGTHS  # () si se hace a medida
    passes: bool = True  # abre paso en las piezas que atraviesa; los de dentro del tronco no deben atravesar ninguna


def _frame(joint):
    item = next(servo for servo in design.SERVOS if servo.joint == joint)
    axis = np.array(design.JOINT_AXES[joint], dtype=float)
    long_end = np.array(item.long_end, dtype=float)
    side = int(np.sign(np.dot(item.free_side, axis)))
    return item, np.array(item.shaft, dtype=float), axis * side, long_end, np.cross(axis, long_end)


def _socket(joint, w, a, across):
    """Punto a la altura de la toma a lo largo, a `a` del plano medio hacia la cara libre y a `across` hacia el lado `w`."""
    item, shaft, out, long_end, width = _frame(joint)
    return Point((item.case_body,), tuple((shaft + out * a + long_end * np.mean(design.SOCKET_U) + width * w * across) * 1e3))


def plug(joint, w):
    """La clavija: en la toma, a ras de la cara de la bocina libre."""
    point = _socket(joint, w, design.CASE_FACE, design.SERVO_HALF_WIDTH - design.SOCKET_DEPTH / 2)
    return Point(point.bodies, point.at, joint)


def bend(joint, w):
    """Donde el cable, al salir de la clavija, se dobla hacia el borde: dentro de la salida de `printed_parts.cable_exits`."""
    return _socket(joint, w, design.CASE_FACE + design.CABLE_EXIT_HEIGHT - CABLE_RADIUS, OFF_FACE)


def low(joint, w):
    """Bajando por la cara ancha, al final de la salida."""
    return _socket(joint, w, design.CASE_FACE - design.CABLE_EXIT_DROP + CABLE_RADIUS, OFF_FACE)


def rise(joint, w, layer=0):
    """Subiendo por el borde de la caja, a la altura de la cara de fuera de la U (`layer` 1: encima de otro cable)."""
    return _socket(joint, w, ABOVE_ARM + layer * LAYER, OFF_FACE)


def over(joint, layer=0):
    """Sobre el eje, por fuera de la U de la bocina libre: es de los dos cuerpos."""
    item, shaft, out, _, _ = _frame(joint)
    return Point((item.case_body, item.bracket_body), tuple((shaft + out * (ABOVE_ARM + layer * LAYER)) * 1e3))


def at(body, x, y, z, inside=""):
    return Point((body,), (x, y, z), inside=inside)


def _routes():
    """La cadena de cada pierna va cadera yaw, roll, pitch, tobillo pitch, tobillo roll y rodilla: la rodilla, al final, solo usa su toma de
    delante. La de atrás no sirve para cruzar la rodilla (la barre la espinilla doblada) ni para llegar desde la cadera (la parte de atrás
    del muslo pasa pegada al bloque de cadera con la pierna atrás)."""
    under_link = (design.HIP_YAW_Z - design.ARM_OUTER) * 1e3 - 2.0  # bajo la placa del eslabón de cadera
    beside_yaw = 11.0  # y, mm: el cable baja del tronco lejos de lo que barre el eslabón de cadera con ±0,5 rad
    over_hip_pitch = (design.HIP_PITCH_Z + design.SERVO_LONG_END) * 1e3 + 1.5
    pitch_low = low("hip_pitch", 1).at
    yaw_low = low("hip_yaw", 1).at
    roll_low = low("ankle_roll", 1).at
    under_deck = 26.0  # z, mm: bajo la cubierta del bloque de tobillo
    short_end = (design.SERVO_SHORT_END + CABLE_RADIUS) * 1e3 + 0.1  # x, mm: por delante de la caja de hombro pitch
    shoulder = np.array(design.SHOULDER_PITCH) * 1e3
    shoulder_low = low("shoulder_pitch", -1).at
    link_inner = design.SHOULDER_PITCH[1] + design.SERVO_HALF_THICKNESS + design.HORN + design.SHOULDER_CABLE_GAP
    gap_y = (design.TORSO_HALF[1] + link_inner) / 2 * 1e3  # en medio del hueco entre la pared y el eslabón
    roll_in = bend("shoulder_roll", 1).at
    return (
        Route("cadera yaw → cadera roll", "pierna", (
            plug("hip_yaw", 1), bend("hip_yaw", 1), low("hip_yaw", 1), at("torso", yaw_low[0], beside_yaw, yaw_low[2]),
            at("torso", yaw_low[0], beside_yaw, 173.0), at("hip_yaw", yaw_low[0], beside_yaw, under_link),
            at("hip_yaw", -57.3, beside_yaw, design.HIP_ROLL_Z * 1e3), over("hip_roll"), rise("hip_roll", -1), bend("hip_roll", -1), plug("hip_roll", -1))),
        Route("cadera roll → cadera pitch", "pierna", (
            plug("hip_roll", 1), bend("hip_roll", 1), low("hip_roll", 1),
            at("hip_roll", -23.3, 40.5, 146.0), at("hip_roll", -11.5, pitch_low[1], over_hip_pitch),
            at("hip_roll", pitch_low[0], pitch_low[1], over_hip_pitch),
            low("hip_pitch", 1), bend("hip_pitch", 1), plug("hip_pitch", 1))),
        Route("cadera pitch → tobillo pitch", "pierna", (
            plug("hip_pitch", -1), bend("hip_pitch", -1), rise("hip_pitch", -1), over("hip_pitch"), over("knee"),
            over("ankle_pitch"), rise("ankle_pitch", 1), bend("ankle_pitch", 1), plug("ankle_pitch", 1))),
        Route("tobillo pitch → tobillo roll", "pierna", (
            plug("ankle_pitch", -1), bend("ankle_pitch", -1), low("ankle_pitch", -1),
            at("ankle", 14.0, low("ankle_pitch", -1).at[1], low("ankle_pitch", -1).at[2]),
            at("ankle", 14.0, roll_low[1], low("ankle_pitch", -1).at[2]), at("ankle", 14.0, roll_low[1], under_deck),
            at("ankle", roll_low[0], roll_low[1], under_deck), low("ankle_roll", 1), bend("ankle_roll", 1), plug("ankle_roll", 1))),
        Route("tobillo roll → rodilla", "pierna", (
            plug("ankle_roll", -1), bend("ankle_roll", -1), low("ankle_roll", -1),
            at("ankle", 20.0, over("ankle_pitch", 1).at[1], 31.0), over("ankle_pitch", 1), over("knee", 1), rise("knee", 1, 1), bend("knee", 1), plug("knee", 1))),
        Route("hombro pitch → hombro roll", "brazo", (
            plug("shoulder_pitch", -1), bend("shoulder_pitch", -1), low("shoulder_pitch", -1),
            at("torso", short_end, shoulder_low[1], shoulder_low[2]), at("torso", short_end, shoulder_low[1], shoulder[2]),
            at("torso", short_end, gap_y, shoulder[2]), at("shoulder", roll_in[0], gap_y, roll_in[2]),
            bend("shoulder_roll", 1), plug("shoulder_roll", 1)),
            Coil("shoulder_pitch", 5)),
        # dentro del tronco: de la placa del bus a la primera toma de cada rama. Bajan por el hueco entre la batería y la Orange Pi
        Route("placa del bus → cadera yaw", "tronco", (
            at("torso", 13.5, 11.0, 183.0, BUS_BOARD), at("torso", 13.5, 11.0, 186.0), at("torso", 12.0, 17.1, 186.0),
            at("torso", -12.1, 17.1, 186.0), at("torso", -12.1, 17.1, 196.6), at("torso", -12.1, 35.8, 196.6), plug("hip_yaw", -1)),
            passes=False),
        Route("placa del bus → hombro pitch", "tronco", (
            at("torso", 21.0, 11.0, 183.0, BUS_BOARD), at("torso", 21.0, 11.0, 188.0), at("torso", GAP_X, 28.0, 188.0),
            at("torso", GAP_X, 28.0, 234.0), at("torso", -12.1, 28.0, 234.0), at("torso", -12.1, 13.4, 234.0),
            at("torso", -12.1, 13.4, 254.0), plug("shoulder_pitch", 1)),
            passes=False),
        Route("placa del bus → cuello", "tronco", (
            at("torso", 21.0, 0.0, 183.0, BUS_BOARD), at("torso", 21.0, 0.0, 188.0), at("torso", GAP_X, 10.9, 188.0),
            at("torso", GAP_X, 10.9, 231.0), at("torso", -10.4, 10.9, 231.0), bend("neck_yaw", -1), plug("neck_yaw", -1)),
            centered=True, passes=False),
        # alimentación: pares de 18 AWG hechos a medida (E: Ø4 el par)
        Route("batería → interruptor", "tronco", (
            at("torso", -25.4, 15.0, 219.7, "conector de la batería"), at("torso", -25.4, 19.5, 219.7), at("torso", -25.4, 19.5, 230.0),
            at("torso", 17.5, 24.5, 230.0), at("torso", 17.5, 24.5, 244.0, "interruptor")),
            centered=True, radius=POWER_RADIUS, lengths=(), passes=False),
        Route("interruptor → placa del bus", "tronco", (
            at("torso", 17.5, 20.0, 244.0, "interruptor"), at("torso", 16.5, 20.0, 236.0), at("torso", 16.5, 20.0, 192.0),
            at("torso", 28.0, 20.0, 192.0), at("torso", 28.0, 8.0, 192.0), at("torso", 28.0, 8.0, 183.0, BUS_BOARD)),
            centered=True, radius=POWER_RADIUS, lengths=(), passes=False),
        Route("placa del bus → regulador", "tronco", (
            at("torso", 28.0, -8.0, 183.0, BUS_BOARD), at("torso", 28.0, -8.0, 188.0), at("torso", 28.0, -21.0, 188.0),
            at("torso", 28.0, -21.0, 177.0, "regulador de 5 V")),
            centered=True, radius=POWER_RADIUS, lengths=(), passes=False),
    )


ROUTES = _routes()


def segments(route):
    """Tramos rectos de la ruta, sin el enrollado: (punto, punto)."""
    pairs = list(zip(route.points, route.points[1:]))
    if route.coil:
        del pairs[route.coil.after]
    return pairs


def passages(body):
    """Huecos en las piezas de `body` por donde las atraviesa un cable: una caja alrededor de cada tramo recto fijo a ese cuerpo (los que
    atraviesan piezas van paralelos a un eje), y un hueco más ancho, de `FLEX_ROOM`, alrededor de los tramos libres. (desde, hasta) en m."""
    found = []
    for route in ROUTES:
        if not route.passes:
            continue
        for first, second in segments(route):
            rigid = set(first.bodies) & set(second.bodies)
            if body in rigid:
                room = route.radius + CLEARANCE
            elif not rigid and body in first.bodies + second.bodies:
                room = route.radius + CLEARANCE + FLEX_ROOM
            else:
                continue
            start, end = np.array(first.at) * 1e-3, np.array(second.at) * 1e-3
            if np.count_nonzero(np.abs(end - start) > 1e-9) > 1:
                continue  # los tramos en diagonal no atraviesan piezas: lo comprueba check_cable_routes.py
            found.append((tuple(np.minimum(start, end) - room), tuple(np.maximum(start, end) + room)))
    return found
