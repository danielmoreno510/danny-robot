"""
Comprueba en el modelo sacado del CAD, con los servos BAM del HD-1910, que el diseño permite M3 a M5: agacharse y sentarse en
cuclillas, dar una patada, aguantar un empujón, señalar y mirar. Son movimientos generados, sin realimentación: dicen si los rangos,
los pares y el equilibrio lo permiten; cómo se hacen en el robot lo dará la política.

Criterios (fijados antes de ejecutar), a 7,4 V y a 6 V:
- Agacharse y sentarse (M3): baja en 3 s a media sentadilla (rodilla 1,2 rad) y a la más honda que cumpla (rodilla hasta 2,4), con el
  centro de masa sobre el centro de los pies y el tronco lo más recto que dejan los rangos; espera 1 s y sube en 3 s. Cumple si el
  tronco no pasa de 0,2 rad, solo tocan el suelo las plantas, nada del robot se toca entre sí y, en la espera, ningún servo pasa del
  66 % a 7,4 V ni del 90 % a 6 V (uso como en M1: par de carga más rozamiento del servo, entre el par disponible a esa velocidad).
- Patada (M3): abre el brazo derecho (hombro roll 0,4 rad) para que la cadera no lo empuje, pasa el centro de masa sobre el pie
  izquierdo, levanta el derecho (rodilla 1,6 rad), lo lanza adelante (cadera −1,2 y rodilla 0,5) en 0,25 s, lo
  recoge, lo apoya mientras el peso vuelve hacia el centro, y vuelve. Cumple si acaba de pie (tronco a menos de 0,2 rad, solo las
  plantas), nada del robot se toca entre sí, y el pie derecho no toca el suelo
  entre que se levanta y se apoya. Es un golpe corto: el uso no tiene límite.
- Empujón (M3): solo se informa el mayor empujón en el tronco, de 0,1 s, que aguanta de pie y sin realimentación hacia delante, atrás y
  al lado. Recuperarse dando un paso lo hará la política.
- Señalar (M4): cada brazo hacia delante, delante y arriba, en diagonal y al lado; llega en 1 s, espera 2 s y vuelve. Cumple si el
  tronco no pasa de 0,05 rad, solo tocan el suelo las plantas, nada se toca entre sí, y en la espera el uso queda en los límites.
- Mirar (M5): el cuello salta a 1,4 rad, a −1,4 y a 0, con 1 s en cada una. Cumple si, en todo el movimiento, el tronco gira menos
  de 0,02 rad, los pies se mueven menos de 2 mm y el tronco no se inclina más de 0,05 rad.
En todas, el uso más alto en cualquier fase también se informa, y la corriente de cada rama del bus (criterio en `search_get_up.py`:
2 A o menos en 1 s por rama, E).

Escribe `results/motions.json`.

    .venv/bin/python analysis/check_motions.py
"""

import json

import mujoco
import numpy as np

import hd1910
from robot_simulation import BRANCHES, SIDES, Robot

OUTPUT = hd1910.ROOT / "results" / "motions.json"
LIMITS = {7.4: 0.66, 6.0: 0.90}
SETTLE_S = 1.0
HALF_SQUAT_KNEE = 1.2
DEEPEST_KNEES = np.arange(2.4, 1.19, -0.2)
MAX_TILT = 0.2
POINTING_TILT = 0.05
MAX_HEAD_TURN = 0.02  # rad del tronco
MAX_SLIP = 0.002  # m
PUSH_S = 0.1
PUSHES = {"adelante": (1, 0, 0), "atrás": (-1, 0, 0), "al lado": (0, 1, 0)}
KICK_ARM = {"right_shoulder_roll": 0.4}  # el brazo del lado que patea, abierto: si no, la cadera roll lo empuja
LIFTED = {"right_hip_pitch": -0.8, "right_knee": 1.6, "right_ankle_pitch": -0.8}
KICKED = {"right_hip_pitch": -1.2, "right_knee": 0.5, "right_ankle_pitch": -0.2}
POINTING = {"delante": {"shoulder_pitch": -1.6}, "delante y arriba": {"shoulder_pitch": -2.4},
            "en diagonal": {"shoulder_pitch": -1.6, "shoulder_roll": 0.8}, "al lado": {"shoulder_roll": 1.5}}


def both(angles):
    """Ángulos iguales en los dos lados: el modelo refleja los ejes del lado derecho."""
    return {f"{side}_{joint}": angle for side in SIDES for joint, angle in angles.items()}


class Kinematics:
    """Posturas de pie sin simular: dónde cae el centro de masa respecto a un pie, en el sistema del pie."""

    def __init__(self):
        self.robot = Robot()
        self.data = mujoco.MjData(self.robot.model)
        self.plants = {side: self.robot.model.geom(f"choque {side}_planta").id for side in SIDES}

    def com_in_foot(self, angles, side):
        self.data.qpos[:] = 0
        self.data.qpos[3] = 1
        self.data.qpos[7:] = self.robot.targets(angles)
        mujoco.mj_fwdPosition(self.robot.model, self.data)
        plant = self.plants[side]
        rotation = self.data.geom_xmat[plant].reshape(3, 3)
        return rotation.T @ (self.data.subtree_com[self.robot.torso] - self.data.geom_xpos[plant])

    def squat(self, knee):
        """Cadera y tobillo para la rodilla `knee` con el centro de masa sobre los pies y el tronco lo más recto posible."""
        model = self.robot.model
        hip_range = model.jnt_range[model.joint("left_hip_pitch").id]
        ankle_range = model.jnt_range[model.joint("left_ankle_pitch").id]
        best = None
        for ankle in np.linspace(*ankle_range, 43):
            hips = np.linspace(*hip_range, 105)
            offsets = [self.com_in_foot(both({"hip_pitch": hip, "knee": knee, "ankle_pitch": ankle}), "left")[0] for hip in hips]
            for index in np.flatnonzero(np.diff(np.sign(offsets))):
                low, high = hips[index], hips[index + 1]
                for _ in range(30):
                    middle = (low + high) / 2
                    offset = self.com_in_foot(both({"hip_pitch": middle, "knee": knee, "ankle_pitch": ankle}), "left")[0]
                    low, high = (middle, high) if np.sign(offset) == np.sign(offsets[index]) else (low, middle)
                lean = abs(low + knee + ankle)
                if best is None or lean < best[0]:
                    best = (lean, low, ankle)
        if best is None:
            return None
        return both({"hip_pitch": best[1], "knee": knee, "ankle_pitch": best[2]})

    def shift(self, side="left", extra=None):
        """Caderas y tobillos roll que llevan el centro de masa sobre el pie `side`, con los pies planos, y con los ángulos de
        `extra` puestos."""
        def angles(roll):
            return (extra or {}) | {"left_hip_roll": roll, "right_hip_roll": -roll, "left_ankle_roll": -roll, "right_ankle_roll": roll}
        def offset(roll):
            return self.com_in_foot(angles(roll), side)[1]
        low, high = -0.5, 0.5
        low_sign = np.sign(offset(low))
        assert low_sign != np.sign(offset(high)), "el rango de cadera roll no lleva el centro de masa sobre el pie"
        for _ in range(40):
            middle = (low + high) / 2
            low, high = (middle, high) if np.sign(offset(middle)) == low_sign else (low, middle)
        return angles((low + high) / 2)


    def foot_height(self, angles):
        """Altura de la planta derecha sobre la izquierda en esa postura, en m."""
        self.com_in_foot(angles, "left")
        return float(self.data.geom_xpos[self.plants["right"]][2] - self.data.geom_xpos[self.plants["left"]][2])


class Trial:
    """Una prueba de pie: posturas con su duración, interpolación lineal, y lo que se mide en cada fase."""

    def __init__(self, volts):
        self.robot = Robot(volts)
        mujoco.mj_resetData(self.robot.model, self.robot.data)
        self.robot.data.qpos[3] = 1
        for _ in range(round(SETTLE_S / self.robot.model.opt.timestep)):
            self.robot.step(np.zeros(self.robot.model.nu))
        self.target = np.zeros(self.robot.model.nu)
        self.robot.log_currents()
        self.worst_tilt, self.worst_usage, self.others, self.touched, self.self_contacts = 0.0, (0.0, None), set(), set(), set()
        self.worst_moving_usage, self.worst_turn, self.worst_slip = (0.0, None), 0.0, 0.0
        self.foot_start = self.robot.data.geom_xpos[sorted(self.robot.plants)].copy()
        self.yaw_start = self.yaw()

    def yaw(self):
        rotation = self.robot.data.xmat[self.robot.torso]
        return float(np.arctan2(rotation[3], rotation[0]))

    def move(self, angles, seconds, hold=False, watch=None, force=None):
        """Va a `angles` en `seconds`. En una espera (`hold`), mide el uso de los servos; `watch` es una geometría que no debe tocar
        el suelo; `force` se aplica al tronco durante esta fase."""
        robot = self.robot
        start, end = self.target.copy(), robot.targets(angles)
        steps = max(1, round(seconds / robot.model.opt.timestep))
        if force is not None:
            robot.data.xfrc_applied[robot.torso, :3] = force
        for step in range(1, steps + 1):
            self.target = start + (end - start) * step / steps
            robot.step(self.target)
            self.worst_tilt = max(self.worst_tilt, robot.tilt())
            touching = robot.floor_contacts()
            self.others |= {robot.model.geom(geom).name for geom in touching - robot.plants}
            self.touched |= {robot.model.geom(geom).name for geom in touching if geom == watch}
            self.self_contacts |= set(robot.self_contacts())
            usage = robot.usage()
            worst = int(np.argmax(usage))
            if hold and usage[worst] > self.worst_usage[0]:
                self.worst_usage = (float(usage[worst]), robot.joints[worst])
            if usage[worst] > self.worst_moving_usage[0]:
                self.worst_moving_usage = (float(usage[worst]), robot.joints[worst])
            self.worst_turn = max(self.worst_turn, abs(self.yaw() - self.yaw_start))
            feet = robot.data.geom_xpos[sorted(robot.plants)]
            self.worst_slip = max(self.worst_slip, float(np.max(np.linalg.norm((feet - self.foot_start)[:, :2], axis=1))))
        robot.data.xfrc_applied[robot.torso, :3] = 0

    def summary(self):
        return {
            "inclinacion_max_rad": round(self.worst_tilt, 3),
            "inclinacion_final_rad": round(self.robot.tilt(), 3),
            "otros_contactos_con_el_suelo": sorted(self.others),
            "contactos_entre_piezas": sorted({" / ".join(pair) for pair in self.self_contacts}),
            "uso_max_en_espera": round(self.worst_usage[0], 3), "servo": self.worst_usage[1],
            "uso_max_en_todo": round(self.worst_moving_usage[0], 3), "servo_en_todo": self.worst_moving_usage[1],
            "pies_se_mueven_mm_max": round(self.worst_slip * 1e3, 3),
            "tronco_gira_rad_max": round(self.worst_turn, 5),
            "corriente_por_rama": self.robot.current_summary(),
        }


def check_squats(kinematics, volts):
    results = {}
    knees = [("media sentadilla", HALF_SQUAT_KNEE)] + [("en cuclillas", knee) for knee in DEEPEST_KNEES]
    for label, knee in knees:
        if label == "en cuclillas" and "en cuclillas" in results and results["en cuclillas"]["cumple"]:
            break
        pose = kinematics.squat(knee)
        if pose is None:
            continue
        trial = Trial(volts)
        trial.move(pose, 3.0)
        trial.move(pose, 1.0, hold=True)
        trial.move({}, 3.0)
        trial.move({}, 0.5)
        result = trial.summary()
        result["rodilla_rad"] = round(float(knee), 2)
        result["postura_rad"] = {joint: round(float(angle), 3) for joint, angle in pose.items() if joint.startswith("left")}
        result["cumple"] = bool(result["inclinacion_max_rad"] < MAX_TILT and not result["otros_contactos_con_el_suelo"]
                                and not result["contactos_entre_piezas"] and result["uso_max_en_espera"] <= LIMITS[volts])
        results[label] = result
    return results


def check_kick(kinematics, volts):
    shift = kinematics.shift("left", KICK_ARM)
    lifted = shift | LIFTED
    kicked = shift | KICKED
    centered = KICK_ARM | {joint: angle / 2 for joint, angle in shift.items() if joint not in KICK_ARM}
    trial = Trial(volts)
    foot = trial.robot.model.geom("choque right_planta").id
    trial.move(shift, 1.5)
    trial.move(shift, 0.5, hold=True)
    trial.move(lifted, 0.5)
    trial.move(lifted, 0.3, watch=foot)
    trial.move(kicked, 0.25, watch=foot)
    trial.move(kicked, 0.2, watch=foot)
    trial.move(lifted, 0.4, watch=foot)
    trial.move(centered, 0.5)  # apoya mientras el peso vuelve al centro
    trial.move(centered, 0.3)
    trial.move({}, 1.0)
    trial.move({}, 1.0)
    result = trial.summary()
    result["pie_de_la_patada_toca_el_suelo"] = bool(trial.touched)
    result["cadera_roll_para_pasar_el_peso_rad"] = round(shift["left_hip_roll"], 3)
    result["pie_levantado_mm"] = round(kinematics.foot_height(lifted) * 1e3, 1)
    result["pie_al_patear_mm"] = round(kinematics.foot_height(kicked) * 1e3, 1)
    result["cumple"] = bool(result["inclinacion_final_rad"] < MAX_TILT and not trial.touched and not result["contactos_entre_piezas"]
                            and trial.robot.floor_contacts() <= trial.robot.plants)
    return result


def push_survives(volts, direction, impulse):
    trial = Trial(volts)
    trial.move({}, PUSH_S, force=np.array(direction, dtype=float) * impulse / PUSH_S)
    trial.move({}, 2.0)
    return trial.robot.tilt() < MAX_TILT and trial.robot.floor_contacts() <= trial.robot.plants


def check_pushes(volts):
    mass = float(Trial(volts).robot.model.body_subtreemass[1])
    results = {}
    for label, direction in PUSHES.items():
        low, high = 0.0, 2.0
        for _ in range(12):
            middle = (low + high) / 2
            low, high = (middle, high) if push_survives(volts, direction, middle) else (low, middle)
        results[label] = {"impulso_Ns": round(low, 3), "velocidad_m_s": round(low / mass, 3)}
    return results


def check_pointing(volts):
    results = {}
    for side in SIDES:
        for label, angles in POINTING.items():
            pose = {f"{side}_{joint}": angle for joint, angle in angles.items()}
            trial = Trial(volts)
            trial.move(pose, 1.0)
            trial.move(pose, 2.0, hold=True)
            trial.move({}, 1.0)
            trial.move({}, 0.5)
            result = trial.summary()
            result["cumple"] = bool(result["inclinacion_max_rad"] < POINTING_TILT and not result["otros_contactos_con_el_suelo"]
                                    and not result["contactos_entre_piezas"] and result["uso_max_en_espera"] <= LIMITS[volts])
            results[f"{side} {label}"] = result
    return results


def check_looking(volts):
    trial = Trial(volts)
    for angle in (1.4, -1.4, 0.0):
        trial.move({"neck_yaw": angle}, trial.robot.model.opt.timestep)
        trial.move({"neck_yaw": angle}, 1.0)
    result = trial.summary()
    result["cumple"] = bool(result["tronco_gira_rad_max"] < MAX_HEAD_TURN and result["pies_se_mueven_mm_max"] < MAX_SLIP * 1e3
                            and result["inclinacion_max_rad"] < POINTING_TILT)
    return result


def worst_currents(report):
    """De todas las pruebas de un informe, la mayor corriente de cada rama: pico y en 1 s."""
    found = {branch: {"pico_A": 0.0, "rms_1s_A": 0.0} for branch in BRANCHES + ("total",)}
    def walk(item):
        if isinstance(item, dict):
            for key, value in item.items():
                if key == "corriente_por_rama":
                    for branch, figures in value.items():
                        found[branch] = {name: max(found[branch][name], figures[name]) for name in figures}
                else:
                    walk(value)
    walk(report)
    return found


def main():
    kinematics = Kinematics()
    standing = kinematics.com_in_foot({}, "left")
    report = {"criterio": {"uso_en_espera": {f"{volts} V": limit for volts, limit in LIMITS.items()}},
              "de_pie": {"centro_de_masa_delante_del_centro_de_la_planta_mm": round(float(standing[0]) * 1e3, 1)}, "tensiones": {}}
    passed = True
    for volts in LIMITS:
        squats = check_squats(kinematics, volts)
        kick = check_kick(kinematics, volts)
        pushes = check_pushes(volts)
        pointing = check_pointing(volts)
        looking = check_looking(volts)
        report["tensiones"][f"{volts} V"] = {"agacharse_y_sentarse": squats, "patada": kick, "empujon_sin_realimentacion": pushes,
                                             "senalar": pointing, "mirar": looking}
        currents = worst_currents(report["tensiones"][f"{volts} V"])
        report["tensiones"][f"{volts} V"]["corriente_max_por_rama"] = currents
        print(f"{volts} V, corriente máxima por rama (pico y en 1 s): " + ", ".join(
            f"{branch} {figures['pico_A']} y {figures['rms_1s_A']} A" for branch, figures in currents.items()))
        for label, result in squats.items():
            print(f"{volts} V, {label} (rodilla {result['rodilla_rad']}): {'cumple' if result['cumple'] else 'NO cumple'}, "
                  f"inclinación {result['inclinacion_max_rad']} rad, uso {result['uso_max_en_espera']:.0%} ({result['servo']}), "
                  f"contactos {result['otros_contactos_con_el_suelo'] + result['contactos_entre_piezas']}")
        print(f"{volts} V, patada: {'cumple' if kick['cumple'] else 'NO cumple'}, inclinación final {kick['inclinacion_final_rad']} "
              f"rad, el pie toca el suelo: {kick['pie_de_la_patada_toca_el_suelo']}, choques {kick['contactos_entre_piezas']}, "
              f"uso {kick['uso_max_en_todo']:.0%} ({kick['servo_en_todo']})")
        for label, result in pushes.items():
            print(f"{volts} V, empujón {label}: aguanta {result['impulso_Ns']} N·s ({result['velocidad_m_s']} m/s)")
        for label, result in pointing.items():
            print(f"{volts} V, señalar {label}: {'cumple' if result['cumple'] else 'NO cumple'}, inclinación "
                  f"{result['inclinacion_max_rad']} rad, uso {result['uso_max_en_espera']:.0%} ({result['servo']})")
        print(f"{volts} V, mirar: {'cumple' if looking['cumple'] else 'NO cumple'}, el tronco gira {looking['tronco_gira_rad_max']} rad, "
              f"los pies se mueven {looking['pies_se_mueven_mm_max']} mm")
        squat_ok = any(label == "en cuclillas" and result["cumple"] for label, result in squats.items()) and \
            squats.get("media sentadilla", {}).get("cumple", False)
        passed &= squat_ok and kick["cumple"] and all(result["cumple"] for result in pointing.values()) and looking["cumple"]
    report["cumple"] = bool(passed)
    OUTPUT.write_text(json.dumps(report, ensure_ascii=False, indent=1) + "\n", encoding="utf-8")
    print(f"{'Cumple' if passed else 'NO cumple'}. Guardado en results/motions.json")
    if not passed:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
