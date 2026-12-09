"""
Servo HD-1910: parámetros medidos y modelo BAM en MuJoCo por CPU. Módulo compartido.

Los parámetros (`hd1910_bam_parameters.json`) son los de `xgoduck_rl` reajustados con el banco el 3 de diciembre de 2026
(`fit_servo_model.py`): bloqueo de 0,749 N·m a 7,4 V y 0,607 a 6 V. `Servos` sigue a bam.mjlab.BamActuator de xgoduck_rl (Apache-2.0):
el firmware convierte el error de posición en ciclo de trabajo, y el rozamiento crece con la carga. Sin engranajes: cada actuador mueve
su articulación directamente.
"""

import json
import pathlib

import mujoco
import numpy as np

ROOT = pathlib.Path(__file__).resolve().parent.parent
PARAMETERS = ROOT / "analysis" / "hd1910_bam_parameters.json"
SERVO = json.loads(PARAMETERS.read_text(encoding="utf-8"))
FRICTION_CONSTRAINT = int(mujoco.mjtConstraint.mjCNSTR_FRICTION_DOF)
STIFF_SOLREF = [-5e4, -2e2]
STIFF_SOLIMP = [0.99, 0.9999, 0.001, 0.5, 2]


def stall_torque(volts):
    return SERVO["max_pwm"] * SERVO["kt"] * volts / SERVO["R"]


def no_load_speed(volts):
    return SERVO["max_pwm"] * volts / SERVO["kt"]


def available_torque(volts, speed):
    """Par máximo del modelo eléctrico a esa velocidad, sin rozamiento."""
    return np.maximum(0.0, SERVO["kt"] * (SERVO["max_pwm"] * volts - SERVO["kt"] * np.abs(speed)) / SERVO["R"])


def friction_budget(external, motor, speed):
    """Rozamiento seco en la salida, en N·m, según los pares externo y de motor y la velocidad."""
    stribeck = np.exp(-(np.abs(speed / SERVO["dtheta_stribeck"]) ** SERVO["alpha"]))
    friction = SERVO["friction_base"] + stribeck * SERVO["friction_stribeck"]
    friction = friction + np.abs(external * SERVO["load_friction_external"] - motor * SERVO["load_friction_motor"])
    friction = friction + stribeck * np.abs(
        external * SERVO["load_friction_external_stribeck"] - motor * SERVO["load_friction_motor_stribeck"])
    external, motor = np.abs(external), np.abs(motor)
    quadratic = np.where(motor > external, SERVO["load_friction_external_quad"] * external ** 2,
                         SERVO["load_friction_motor_quad"] * motor ** 2)
    return friction + stribeck * quadratic


class Servos:
    """Convierte los actuadores de motor del modelo, uno por articulación de bisagra y en su orden, en servos BAM. Modifica el modelo
    que recibe. Si el modelo empieza con una base libre, la salta."""

    def __init__(self, model, volts, firmware_gain=SERVO["firmware_kp"]):
        self.model = model
        self.volts = volts
        self.gain = firmware_gain * SERVO["error_gain"] * SERVO["error_gain_ratio"]
        free = model.njnt and model.jnt_type[0] == mujoco.mjtJoint.mjJNT_FREE
        self.qpos_start, self.dof_start = (7, 6) if free else (0, 0)
        limit = volts * SERVO["kt"] / SERVO["R"]
        model.actuator_gainprm[:, 0] = 1
        model.actuator_biasprm[:, :3] = 0
        model.actuator_forcerange[:] = [-limit, limit]
        dofs = slice(self.dof_start, None)
        model.dof_damping[dofs] = SERVO["friction_viscous"]
        model.dof_frictionloss[dofs] = SERVO["friction_base"]
        model.dof_solref[dofs] = STIFF_SOLREF
        model.dof_solimp[dofs] = STIFF_SOLIMP

    def reset(self, data):
        """Vuelve al inicio: mj_resetData no deshace el rozamiento que `control` escribe en el modelo."""
        mujoco.mj_resetData(self.model, data)
        self.model.dof_frictionloss[self.dof_start:] = SERVO["friction_base"]

    def stiffness(self):
        """Par por radián de error, sin contar el rozamiento."""
        return self.gain * self.volts * SERVO["kt"] / SERVO["R"]

    def control(self, data, target):
        """Pone en data.ctrl el par hacia las posiciones objetivo, y lo devuelve."""
        position, speed = data.qpos[self.qpos_start:], data.qvel[self.dof_start:]
        duty = np.clip((target - position) * self.gain, -SERVO["max_pwm"], SERVO["max_pwm"])
        torque = SERVO["kt"] * (self.volts * duty - SERVO["kt"] * speed) / SERVO["R"]
        self.duty = duty
        friction_force = np.zeros(self.model.nv)
        rows = data.efc_type[:data.nefc] == FRICTION_CONSTRAINT
        np.add.at(friction_force, data.efc_id[:data.nefc][rows], data.efc_force[:data.nefc][rows])
        external = (data.qfrc_constraint - friction_force - data.qfrc_bias)[self.dof_start:]
        self.external = external  # par de carga en cada articulación, para medir el uso
        motor = data.qfrc_actuator[self.dof_start:]
        self.model.dof_frictionloss[self.dof_start:] = friction_budget(external, motor, speed)
        data.ctrl[:] = torque
        return torque

    def supply_current(self, torque):
        """Corriente que cada servo toma de la batería, en A, con el par de motor de `control`: la del motor por el ciclo de trabajo
        (el puente H la conmuta). Negativa al frenar, cuando el motor devuelve. Sin la electrónica del servo (E, unos mA)."""
        return self.duty * torque / SERVO["kt"]

    def step(self, data, target):
        """Avanza un paso de física, y devuelve el par de motor."""
        torque = self.control(data, target)
        mujoco.mj_step(self.model, data)
        return torque
