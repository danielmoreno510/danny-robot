"""
Sólidos del robot (lado izquierdo y tronco) y posturas del recorrido de cada articulación: lo que comparten las comprobaciones de holgura
de las piezas impresas y de los cables. Los sólidos van en mm, en la postura cero; `Poser` los lleva a cada postura.
"""

import itertools

import manifold3d
import mujoco
import numpy as np

import printed_parts as parts
import robot_design as design

CLEARANCE = design.CLEARANCE * 1e3  # mm
ROUNDING = 1e-6  # mm: un hueco cortado a la holgura justa mide 0,4999999…
OVERLAP = 0.01  # mm³: tocar una caja de servo no es meterse en ella
STEP = 0.05  # rad
GRID_STEP = 0.1  # rad, en las rejillas de dos articulaciones
BENT_KNEE_BACK = 1.0  # rad de rodilla que hacen falta con la pierna atrás (caminar hacia atrás, preparar la patada)
SQUAT = {"hip_pitch": -1.5, "knee": 2.4}
LEG_BODIES = {"hip_yaw", "hip_roll", "thigh", "shin", "ankle", "foot"}
ARM_BODIES = {"shoulder", "arm"}
SIDE_BODIES = LEG_BODIES | ARM_BODIES
BODIES = SIDE_BODIES | {"torso"}
LIMB_BODIES = {"pierna": LEG_BODIES, "brazo": ARM_BODIES}


def model_body(body):
    return f"left_{body}" if body in SIDE_BODIES else body


def sweeps():
    """Posturas del recorrido: (nombre, miembro que se mueve, ángulos del lado izquierdo sin prefijo)."""
    def span(joint, limit=None, step=STEP):
        low, high = design.JOINT_RANGES[joint]
        high = high if limit is None else limit
        return np.round(np.arange(low, high + step / 2, step), 3)
    for angle in span("hip_yaw"):
        yield "cadera yaw", "pierna", {"hip_yaw": angle}
    for roll, pitch in itertools.product(span("hip_roll", step=GRID_STEP), span("hip_pitch", step=GRID_STEP)):
        yield "cadera roll y pitch", "pierna", {"hip_roll": roll, "hip_pitch": pitch}
    for pitch, knee in itertools.product(span("hip_pitch", step=GRID_STEP), span("knee", 1.6, GRID_STEP)):
        if pitch <= 0 or knee <= BENT_KNEE_BACK:
            yield "cadera pitch y rodilla", "pierna", {"hip_pitch": pitch, "knee": knee}
    for angle in span("knee", 1.6):
        yield "rodilla con la cadera a cero", "pierna", {"knee": angle}
    for angle in span("knee"):
        yield "rodilla con la cadera a −1,5", "pierna", {"hip_pitch": -1.5, "knee": angle}
    for pitch, roll in itertools.product(span("ankle_pitch"), span("ankle_roll")):
        yield "tobillo pitch y roll", "pierna", {"ankle_pitch": pitch, "ankle_roll": roll}
    for pitch in span("ankle_pitch"):
        yield "tobillo pitch en la sentadilla", "pierna", {**SQUAT, "ankle_pitch": pitch}
    for pitch, roll in itertools.product(span("shoulder_pitch", step=GRID_STEP), span("shoulder_roll", step=GRID_STEP)):
        yield "hombro pitch y roll", "brazo", {"shoulder_pitch": pitch, "shoulder_roll": roll}


def box_solid(center, half):
    return manifold3d.Manifold.cube(np.asarray(half) * 2e3).translate((np.asarray(center) - half) * 1e3)


def obstacles():
    """Sólidos del lado izquierdo y del tronco que no son piezas dibujadas: cajas de servo, bocinas, salidas de cable, lo de dentro del
    tronco y las cajas envolventes de los cuerpos sin dibujar. (nombre, cuerpo, servo de la bocina o None, sólido en mm)."""
    drawn = {part.body for part in parts.PARTS}
    found = []
    for name, body, center, half in design.all_boxes():
        bare = body.removeprefix("left_")
        if bare not in BODIES or body.startswith("right_") or (bare in drawn and not name.endswith(" caja")):
            continue
        found.append((name, bare, None, box_solid(center, half)))
    for servo in design.SERVOS:
        if servo.case_body not in BODIES:
            continue
        axis = np.array(design.JOINT_AXES[servo.joint], dtype=float)
        for side in (1, -1):  # el HD-1910 lleva bocina en las dos caras, y entra con las dos puestas
            shaft = np.array(servo.shaft)
            disc = parts.cylinder(shaft + axis * side * (design.CASE_FACE + parts.HORN_GAP),
                                  shaft + axis * side * design.HORN_TOP, design.HORN_RADIUS)
            label = {(0, 0, 1): "arriba", (0, 0, -1): "abajo", (0, 1, 0): "izquierda", (0, -1, 0): "derecha", (1, 0, 0): "delante",
                     (-1, 0, 0): "detrás"}[tuple(int(v) for v in axis * side)]
            body = servo.bracket_body if servo.bracket_body in BODIES else servo.case_body  # el cuello, mientras no haya cabeza
            found.append((f"bocina de {servo.joint} {label}", body, servo.joint, parts.primitive_solid(disc)))
    for servo in design.SERVOS:
        if servo.case_body in BODIES:
            for exit_box, label in zip(parts.cable_exits(servo.joint), ("+", "−") if not servo.cable_edge else ("salida", "cruce")):
                found.append((f"salida de cable de {servo.joint} {label}", servo.case_body, None, parts.primitive_solid(exit_box)))
    found += [(item.name, "torso", None, box_solid(item.center, item.half)) for item in design.TORSO_CONTENTS]
    return found


def drawn_parts():
    """Las piezas dibujadas: (nombre, cuerpo, None, sólido en mm)."""
    return [(part.name, part.body, None, parts.part_solid(part)) for part in parts.PARTS]


def own_case(name, horn_joint):
    return horn_joint is not None and name == f"left_{horn_joint} caja"


class Poser:
    """Lleva sólidos y puntos de la postura cero a una postura del lado izquierdo, con la cinemática del modelo sin suelo."""

    def __init__(self):
        self.model = design.build_model(floor=False, collisions=False, limits=False)
        self.data = mujoco.MjData(self.model)
        self.pose({})
        self.origin = {body: self.data.xpos[self.model.body(model_body(body)).id].copy() * 1e3 for body in BODIES}

    def pose(self, angles):
        """Pone los ángulos ({articulación sin prefijo: rad}) y el resto a cero."""
        self.data.qpos[:] = 0
        self.data.qpos[3] = 1
        for joint, angle in angles.items():
            self.data.qpos[self.model.jnt_qposadr[self.model.joint(f"left_{joint}").id]] = angle
        mujoco.mj_kinematics(self.model, self.data)
        self.placed = {}

    def transform(self, body):
        """Matriz 3 × 4, en mm, del cuerpo desde la postura cero a la actual."""
        identifier = self.model.body(model_body(body)).id
        rotation = self.data.xmat[identifier].reshape(3, 3)
        shift = self.data.xpos[identifier] * 1e3 - rotation @ self.origin[body]
        return np.hstack([rotation, shift[:, None]])

    def place(self, item):
        """Un sólido (nombre, cuerpo, _, sólido) en la postura actual; se guarda hasta la siguiente postura."""
        name, body, _, shape = item
        if name not in self.placed:
            self.placed[name] = shape.transform(self.transform(body))
        return self.placed[name]

    def point(self, body, point):
        """Un punto en mm de la postura cero en la actual."""
        matrix = self.transform(body)
        return matrix[:, :3] @ np.asarray(point) + matrix[:, 3]
