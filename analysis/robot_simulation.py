"""
El modelo de MuJoCo sacado del CAD (`model/danny.xml`) con los servos BAM del HD-1910: lo que comparten las comprobaciones de
movimiento.
"""

import mujoco
import numpy as np

import hd1910

MODEL = hd1910.ROOT / "model" / "danny.xml"
SIDES = ("left", "right")
VOLTS = 7.4
FLOOR_FRICTION = 0.8
PLANTS = ("choque left_planta", "choque right_planta")
BRANCHES = ("pierna izquierda", "pierna derecha", "brazo izquierdo", "brazo derecho", "cuello")  # las cinco tomas de la placa del bus
CURRENT_WINDOW_S = 1.0  # lo que tarda en calentarse un contacto: se compara la media cuadrática en esta ventana


def branch_of(joint):
    if joint == "neck_yaw":
        return "cuello"
    side = "izquierd" if joint.startswith("left_") else "derech"
    return f"brazo {side}o" if "shoulder" in joint else f"pierna {side}a"


class Robot:
    """Modelo, datos y servos. El control de cada paso son ángulos objetivo, uno por servo, en el orden de las articulaciones."""

    def __init__(self, volts=VOLTS, mass_scale=1.0, friction=FLOOR_FRICTION):
        self.volts = volts
        self.model = mujoco.MjModel.from_xml_path(str(MODEL))
        self.model.body_mass[1:] *= mass_scale
        self.model.body_inertia[1:] *= mass_scale
        self.model.geom_friction[:, 0] = friction
        self.servos = hd1910.Servos(self.model, volts)
        self.model.actuator_ctrllimited[:] = 0  # el control es par, no ángulo
        self.data = mujoco.MjData(self.model)
        self.joints = [self.model.joint(index).name for index in range(1, self.model.njnt)]
        self.torso = self.model.body("torso").id
        self.floor = self.model.geom("suelo").id
        self.plants = {self.model.geom(name).id for name in PLANTS}
        self.branch_matrix = np.array([[branch_of(joint) == branch for joint in self.joints] for branch in BRANCHES], dtype=float)
        self.currents = None

    def log_currents(self):
        """Empieza a guardar la corriente de cada rama del bus en cada paso."""
        self.currents = []

    def current_summary(self):
        """Por rama y en total (los servos, sin el regulador): pico y la mayor media cuadrática en `CURRENT_WINDOW_S`, en A."""
        branches = np.abs(np.array(self.currents))
        total = np.abs(np.array(self.currents).sum(axis=1, keepdims=True))
        window = round(CURRENT_WINDOW_S / self.model.opt.timestep)
        summary = {}
        for name, values in zip(BRANCHES + ("total",), np.hstack([branches, total]).T):
            squares = np.concatenate([[0.0], np.cumsum(values ** 2)])
            span = min(window, len(values))
            rms = np.sqrt((squares[span:] - squares[:-span]).max() / span)
            summary[name] = {"pico_A": round(float(values.max()), 2), "rms_1s_A": round(float(rms), 2)}
        return summary

    def column(self, joint):
        return self.joints.index(joint)

    def targets(self, angles):
        """Vector de objetivos con los ángulos de `angles` ({articulación: rad}) y el resto a cero."""
        target = np.zeros(self.model.nu)
        for joint, angle in angles.items():
            target[self.column(joint)] = angle
        return target

    def step(self, target):
        """Avanza un paso de física hacia los objetivos."""
        torque = self.servos.step(self.data, target)
        if self.currents is not None:
            self.currents.append(self.branch_matrix @ self.servos.supply_current(torque))
        return torque

    def floor_contacts(self):
        """Geometrías que tocan el suelo."""
        found = set()
        for contact in self.data.contact[:self.data.ncon]:
            if self.floor in (contact.geom1, contact.geom2):
                found.add(contact.geom2 if contact.geom1 == self.floor else contact.geom1)
        return found

    def self_contacts(self):
        """Pares de geometrías del robot que se tocan."""
        return [(self.model.geom(contact.geom1).name, self.model.geom(contact.geom2).name)
                for contact in self.data.contact[:self.data.ncon] if self.floor not in (contact.geom1, contact.geom2)]

    def usage(self):
        """Uso de cada servo, como en M1: par de carga más rozamiento, entre el par disponible a esa velocidad. Tras un paso."""
        speed = self.data.qvel[self.servos.dof_start:]
        load = np.abs(self.servos.external) + self.model.dof_frictionloss[self.servos.dof_start:]
        return load / np.maximum(hd1910.available_torque(self.volts, speed), 1e-9)

    def tilt(self):
        """Ángulo del tronco con la vertical."""
        return float(np.arccos(np.clip(self.data.xmat[self.torso][8], -1, 1)))
