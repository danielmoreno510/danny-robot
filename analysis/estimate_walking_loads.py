"""
Cargas de cada articulación al caminar con el modelo de cajas de la arquitectura (`robot_design.py`), y la potencia eléctrica.

Marcha generada, no aprendida: pelvis 18 mm más baja que con las piernas rectas, paso de 0,35 s, pie levantado 12 mm, balanceo lateral
del péndulo invertido lineal con el punto de apoyo en el centro del pie, y apoyo simple todo el tiempo (sin doble apoyo). El tronco se
corrige en unas pasadas para que sea el centro de masas, y no la pelvis, quien siga ese balanceo. Cinemática inversa por pierna, dinámica
inversa con mj_inverse, y la llave de contacto del pie de apoyo resuelta para que cuadre la base libre; el margen del centro de presión
dice si esa llave cabe en el pie. Se excluye la muestra del cambio de apoyo: ahí el punto de apoyo salta de un pie al otro, y la
aceleración por diferencias centrales mezcla los dos pasos.

Uso de una articulación = (|par| + rozamiento del servo) / par disponible a esa velocidad (`hd1910`). Criterio M1: piernas hasta el 66 %
a 7,4 V y el 90 % a 6 V con la masa nominal. También se informa con un 25 % más de masa. Potencia: i = par / kt, P = i²R + par·ω cuando
el motor entrega trabajo, más el reposo de los servos; es una estimación (E).

    .venv/bin/python analysis/estimate_walking_loads.py
"""

import json

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

import hd1910
import robot_design as design

STEP_TIME = 0.35
STEP_HEIGHT = 0.012
PELVIS_DROP = 0.018
TIMESTEP = 0.002
STEPS = 8
CORRECTIONS = 4  # pasadas para que el centro de masas siga el balanceo previsto
REPORTED = (2, 7)  # pasos que cuentan: se saltan el arranque y el final
COMMANDS = {  # velocidad en el tronco: x, y (m/s) y giro (rad/s)
    "adelante": (0.117, 0.0, 0.0), "atras": (-0.078, 0.0, 0.0), "lado": (0.0, 0.03, 0.0), "giro": (0.0, 0.0, 0.5),
}
LIMITS = {7.4: 0.66, 6.0: 0.90}
MASS_SCALES = (1.0, 1.25)
IDLE_CURRENT = 0.018  # A por servo en reposo (E, del banco)
OUTPUT = hd1910.ROOT / "results" / "walking_loads.json"


def yaw_matrix(yaw):
    return Rotation.from_euler("z", yaw).as_matrix()


class Gait:
    def __init__(self, command, com_height):
        self.velocity = np.array(command[:2])
        self.turn = command[2]
        self.time_constant = np.sqrt(com_height / 9.81)

    def pelvis_nominal(self, time):
        return np.append(self.velocity * time, 0.0), self.turn * time

    def stance_side(self, step):
        return 1 if step % 2 == 0 else -1

    def landing(self, step):
        """Posición y giro del centro de la suela durante el apoyo del paso `step`."""
        position, yaw = self.pelvis_nominal((step + 0.5) * STEP_TIME)
        offset = (design.FOOT_CENTER_X, self.stance_side(step) * design.LEG_Y, 0.0)
        return position + yaw_matrix(yaw) @ offset, yaw

    def sway(self, time):
        step = int(np.floor(time / STEP_TIME))
        middle = time - (step + 0.5) * STEP_TIME
        side = self.stance_side(step) * design.LEG_Y
        return side * (1 - np.cosh(middle / self.time_constant) / np.cosh(STEP_TIME / (2 * self.time_constant)))

    def com(self, time):
        """Centro de masas previsto, en el plano del suelo, y el giro del tronco."""
        position, yaw = self.pelvis_nominal(time)
        return position + yaw_matrix(yaw) @ (design.FOOT_CENTER_X, self.sway(time), 0.0), yaw

    def at(self, time, correction):
        """Pose del tronco y de las dos suelas en el instante `time`, y qué lado apoya. `correction` es lo que el centro de masas se
        separaba del previsto, en ejes del tronco."""
        step = int(np.floor(time / STEP_TIME))
        phase = time / STEP_TIME - step
        position, yaw = self.pelvis_nominal(time)
        torso = position + yaw_matrix(yaw) @ (-correction[0], self.sway(time) - correction[1], -PELVIS_DROP)
        stance = self.stance_side(step)
        start, start_yaw = self.landing(step - 1)
        end, end_yaw = self.landing(step + 1)
        smooth = (1 - np.cos(np.pi * phase)) / 2
        swing = start + smooth * (end - start) + (0.0, 0.0, STEP_HEIGHT * (1 - np.cos(2 * np.pi * phase)) / 2)
        feet = {stance: self.landing(step), -stance: (swing, start_yaw + smooth * (end_yaw - start_yaw))}
        return torso, yaw, feet, stance


class Legs:
    def __init__(self, model):
        self.model = model
        self.data = mujoco.MjData(model)
        self.sites, self.qpos, self.dofs = {}, {}, {}
        for side, sign in design.SIDES:
            joints = [model.joint(f"{side}_{name}") for name in design.LEG_JOINTS]
            self.sites[sign] = model.site(f"{side}_sole").id
            self.qpos[sign] = np.array([model.jnt_qposadr[joint.id] for joint in joints])
            self.dofs[sign] = np.array([model.jnt_dofadr[joint.id] for joint in joints])

    def solve(self, qpos, torso, yaw, feet):
        """Cinemática inversa de las dos piernas por mínimos cuadrados amortiguados, desde `qpos`."""
        qpos = qpos.copy()
        qpos[:3] = torso
        qpos[3:7] = Rotation.from_euler("z", yaw).as_quat(scalar_first=True)
        jacp, jacr = np.zeros((3, self.model.nv)), np.zeros((3, self.model.nv))
        for _ in range(100):
            self.data.qpos[:] = qpos
            mujoco.mj_kinematics(self.model, self.data)
            mujoco.mj_comPos(self.model, self.data)
            worst = 0.0
            for sign, (target, target_yaw) in feet.items():
                site = self.sites[sign]
                rotation = Rotation.from_matrix(yaw_matrix(target_yaw) @ self.data.site_xmat[site].reshape(3, 3).T).as_rotvec()
                error = np.concatenate([target - self.data.site_xpos[site], rotation])
                worst = max(worst, np.abs(error).max())
                mujoco.mj_jacSite(self.model, self.data, jacp, jacr, site)
                jacobian = np.vstack([jacp, jacr])[:, self.dofs[sign]]
                qpos[self.qpos[sign]] += jacobian.T @ np.linalg.solve(jacobian @ jacobian.T + 1e-6 * np.eye(6), error)
            if worst < 1e-7:
                return qpos
        raise RuntimeError(f"La cinemática inversa no converge: error {worst:.2e}")


def walk(model, command):
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    gait = Gait(command, data.subtree_com[1][2] - PELVIS_DROP)
    legs = Legs(model)
    times = np.arange(0.0, STEPS * STEP_TIME, TIMESTEP)
    corrections = np.zeros((len(times), 2))
    for _ in range(CORRECTIONS):
        qpos = np.zeros(model.nq)
        qpos[legs.qpos[1][3]] = qpos[legs.qpos[-1][3]] = 0.5
        trajectory, stances = [], []
        for index, time in enumerate(times):
            torso, yaw, feet, stance = gait.at(time, corrections[index])
            qpos = legs.solve(qpos, torso, yaw, feet)
            trajectory.append(qpos)
            stances.append(stance)
            planned, _ = gait.com(time)
            corrections[index] += (yaw_matrix(yaw).T @ np.append(legs.data.subtree_com[1][:2] - planned[:2], 0.0))[:2]
    qvel = np.zeros((len(times), model.nv))
    for index in range(1, len(times) - 1):
        mujoco.mj_differentiatePos(model, qvel[index], 2 * TIMESTEP, trajectory[index - 1], trajectory[index + 1])
    qacc = np.gradient(qvel, TIMESTEP, axis=0)
    torques, cop_margins = [], []
    jacp, jacr = np.zeros((3, model.nv)), np.zeros((3, model.nv))
    first, last = (int(step * STEP_TIME / TIMESTEP) for step in REPORTED)
    samples = [index for index in range(first, last) if stances[index] == stances[index - 1]]  # sin el instante del cambio de apoyo
    for index in samples:
        data.qpos[:], data.qvel[:], data.qacc[:] = trajectory[index], qvel[index], qacc[index]
        mujoco.mj_inverse(model, data)
        site = legs.sites[stances[index]]
        mujoco.mj_jacSite(model, data, jacp, jacr, site)
        contact = np.vstack([jacp, jacr])
        wrench = np.linalg.solve(contact[:, :6].T, data.qfrc_inverse[:6])
        torques.append(data.qfrc_inverse[6:] - contact[:, 6:].T @ wrench)
        frame = data.site_xmat[site].reshape(3, 3)
        force, moment = frame.T @ wrench[:3], frame.T @ wrench[3:]
        cop = np.array([-moment[1], moment[0]]) / force[2]
        cop_margins.append(min(design.FOOT_HALF[0] - abs(cop[0]), design.FOOT_HALF[1] - abs(cop[1])))
    return np.array(torques), qvel[samples, 6:], np.array(cop_margins), np.array(trajectory)[samples, 7:]


def usage(torques, speeds, volts):
    friction = hd1910.friction_budget(-torques, torques, speeds)
    return (np.abs(torques) + friction) / np.maximum(hd1910.available_torque(volts, speeds), 1e-9)


def electrical_power(torques, speeds, volts, servos):
    """Potencia media del bus de servos, en W (E)."""
    motor = np.abs(torques) + hd1910.friction_budget(-torques, torques, speeds)
    current = motor / hd1910.SERVO["kt"]
    power = current ** 2 * hd1910.SERVO["R"] + np.maximum(torques * speeds, 0.0)
    return float(power.sum(axis=1).mean() + servos * IDLE_CURRENT * volts)


def main():
    names = None
    report = {"criterio": {f"{volts} V": limit for volts, limit in LIMITS.items()}, "masa_g": design.total_grams(),
              "bateria_g": design.BATTERY_G, "ordenes": {}}
    passes = True
    for scale in MASS_SCALES:
        model = design.build_model(mass_scale=scale, floor=False, collisions=False, limits=False)
        names = design.hinge_names(model)
        leg = [index for index, name in enumerate(names) if name.split("_", 1)[1] in design.LEG_JOINTS]
        for command_name, command in COMMANDS.items():
            torques, speeds, margins, angles = walk(model, command)
            entry = report["ordenes"].setdefault(command_name, {"velocidad": command})
            result = {"margen_cop_minimo_mm": round(float(margins.min()) * 1e3, 1), "fuera_de_rango_rad": {}}
            for index in leg:
                low, high = design.JOINT_RANGES[names[index].split("_", 1)[1]]
                beyond = max(low - angles[:, index].min(), angles[:, index].max() - high, 0.0)
                if beyond > 0:
                    result["fuera_de_rango_rad"][names[index]] = round(float(beyond), 3)
                    passes = False
            for volts, limit in LIMITS.items():
                used = usage(torques, speeds, volts).max(axis=0)
                worst = max(leg, key=lambda index: used[index])
                result[f"{volts} V"] = {"peor": names[worst], "uso": round(float(used[worst]), 3),
                                        "por_articulacion": {names[index]: round(float(used[index]), 3) for index in leg}}
                if scale == 1.0 and used[worst] > limit:
                    passes = False
            result["par_maximo_Nm"] = {names[index]: round(float(np.abs(torques[:, index]).max()), 3) for index in leg}
            if scale == 1.0:
                result["potencia_servos_W_7.4V"] = round(electrical_power(torques, speeds, 7.4, len(names)), 2)
            entry[f"masa x{scale}"] = result
            print(f"masa x{scale} {command_name:9s} 7,4 V: {result['7.4 V']['peor']} {result['7.4 V']['uso']:.0%}  "
                  f"6 V: {result['6.0 V']['peor']} {result['6.0 V']['uso']:.0%}  margen CdP {result['margen_cop_minimo_mm']} mm"
                  f"{'  FUERA DE RANGO ' + str(result['fuera_de_rango_rad']) if result['fuera_de_rango_rad'] else ''}")
    report["cumple_M1"] = passes
    OUTPUT.write_text(json.dumps(report, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    print(f"M1 {'cumple' if passes else 'NO cumple'}. Guardado en {OUTPUT.relative_to(hd1910.ROOT)}")


if __name__ == "__main__":
    main()
