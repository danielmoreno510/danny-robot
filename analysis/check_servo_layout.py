"""
Comprueba la colocación de los servos de la arquitectura (`robot_design.py`): que nada choque en el rango de cada articulación ni en las
posturas que hacen falta, y que lo de dentro del tronco quepa.

Choque = dos cajas de cuerpos distintos que se meten más de 0,2 mm una en otra (MuJoCo, con padre e hijo incluidos). Para cada
articulación del lado izquierdo y el cuello, barre desde cero hasta cada tope con las demás a cero, y da el rango libre dentro del mismo
miembro y contra el tronco. Los choques entre miembros (pierna con pierna, pierna con brazo) dependen de la postura de los dos: los evita
la política, que entrena con colisiones, y aquí se comprueban en las posturas compuestas que hacen falta. Criterio: el rango libre cubre
el de `JOINT_RANGES`, salvo la rodilla, que con la cadera a cero solo necesita 1,6 rad (de rodillas): sus 2,4 rad hacen falta con el
muslo adelantado, en la sentadilla. Y las posturas compuestas no chocan. Guarda el informe y las cajas en la postura cero, que dibuja el
script de Fusion BuildServoLayout, en `results/servo_layout.json`.

    .venv/bin/python analysis/check_servo_layout.py
"""

import json

import mujoco
import numpy as np

import hd1910
import robot_design as design

PENETRATION = 2e-4
STEP = 0.01
KNEELING = 1.6  # rad de rodilla que hacen falta con la cadera a cero
OUTPUT = hd1910.ROOT / "results" / "servo_layout.json"
POSES = {  # postura compuesta: ángulos por articulación; «both_» va a los dos lados, con el signo que lleva cada lado hacia dentro
    "sentadilla para levantarse": {"both_hip_pitch": -1.5, "both_knee": 2.4, "both_ankle_pitch": -0.9},
    "sentadilla con el tobillo arriba": {"both_hip_pitch": -1.5, "both_knee": 2.4, "both_ankle_pitch": 1.0},
    "de rodillas, muslo vertical": {"both_knee": 1.6, "both_ankle_pitch": 1.0},
    "pelvis sobre el pie izquierdo, las dos caderas roll 0,1 rad": {"left_hip_roll": -0.1, "right_hip_roll": -0.1},
    "caderas yaw hacia dentro, las dos, 0,15 rad (girar)": {"inward_hip_yaw": 0.15},
    "caderas yaw hacia fuera, las dos, 0,15 rad (girar)": {"inward_hip_yaw": -0.15},
    "cadera roll fuera 0,3 rad con el brazo abierto 0,3": {"left_hip_roll": 0.3, "left_shoulder_roll": 0.3},
    "pierna adelante 1,8 rad": {"left_hip_pitch": -1.8},
    "señalar adelante": {"left_shoulder_pitch": -1.6},
    "brazo arriba": {"left_shoulder_pitch": -3.1},
}


def contacts(model, data, between_limbs=True):
    mujoco.mj_kinematics(model, data)
    mujoco.mj_collision(model, data)
    found = []
    for index in range(data.ncon):
        contact = data.contact[index]
        limbs = {design.limb(model.body(model.geom_bodyid[geom]).name) for geom in (contact.geom1, contact.geom2)}
        if not between_limbs and len(limbs) == 2 and "tronco" not in limbs:
            continue
        if contact.dist < -PENETRATION:
            found.append((model.geom(contact.geom1).name, model.geom(contact.geom2).name, round(-contact.dist * 1e3, 1)))
    return found


def set_pose(model, data, angles):
    data.qpos[:] = 0
    data.qpos[3] = 1
    for name, angle in angles.items():
        if name.startswith(("both_", "inward_")):
            mode, joint = name.split("_", 1)
            for side, sign in design.SIDES:
                inward = -sign if mode == "inward" else 1  # hacia dentro es negativo en la izquierda para roll y yaw
                data.qpos[model.jnt_qposadr[model.joint(f"{side}_{joint}").id]] = inward * angle
        else:
            data.qpos[model.jnt_qposadr[model.joint(name).id]] = angle


def free_range(model, data, joint):
    """Hasta dónde gira la articulación sin chocar, desde cero hacia cada tope, y con qué choca primero."""
    low, high = model.jnt_range[model.joint(joint).id]
    result = {}
    for label, limit in (("min", low), ("max", high)):
        reached, blocker = limit, None
        for angle in np.arange(0.0, abs(limit) + STEP / 2, STEP) * np.sign(limit):
            set_pose(model, data, {joint: angle})
            found = contacts(model, data, between_limbs=False)
            if found:
                reached, blocker = angle - np.sign(limit) * STEP, found[0]
                break
        result[label] = {"rad": round(float(reached), 2), "choca": blocker}
    return result


def torso_fit():
    """Cajas de lo que va dentro del tronco: que no se pisen y que quepan dentro de la carcasa."""
    inside = [(f"{servo.joint} {side}".strip(), center, half) for servo in design.SERVOS if servo.case_body == "torso"
              for side, sign in design.servo_sides(servo)
              for label, _, center, half in design.servo_boxes(servo, sign) if label == "caja"]
    inside += [(name, np.array(center), np.array(half)) for name, center, half in design.TORSO_CONTENTS]
    limit = np.array(design.TORSO_HALF) - design.SHELL_WALL
    center_shell = np.array([0.0, 0.0, design.TORSO_CENTER_Z])
    problems = []
    for name, center, half in inside:
        outside = np.abs(center - center_shell) + half - limit
        if (outside > 1e-6).any():
            problems.append(f"{name} sale de la carcasa {outside.max() * 1e3:.1f} mm")
    for index, (name, center, half) in enumerate(inside):
        for other, other_center, other_half in inside[index + 1:]:
            overlap = half + other_half - np.abs(center - other_center)
            if (overlap > 1e-6).all():
                problems.append(f"{name} pisa {other} {overlap.min() * 1e3:.1f} mm")
    return problems


def main():
    model = design.build_model(floor=False)
    data = mujoco.MjData(model)
    set_pose(model, data, {})
    report = {"postura_cero": contacts(model, data), "rangos": {}, "posturas": {}, "tronco": torso_fit()}
    passes = not report["postura_cero"] and not report["tronco"]
    for joint in [f"left_{name}" for name in design.LEG_JOINTS + design.ARM_JOINTS] + list(design.CENTERED):
        wanted = design.JOINT_RANGES[joint.removeprefix("left_")]
        if joint == "left_knee":
            wanted = (wanted[0], KNEELING)
        found = free_range(model, data, joint)
        ok = found["min"]["rad"] <= wanted[0] + 1e-9 and found["max"]["rad"] >= wanted[1] - 1e-9
        passes &= ok
        report["rangos"][joint] = {"pedido": wanted, "libre": [found["min"]["rad"], found["max"]["rad"]], "cumple": ok,
                                   "choca_en_min": found["min"]["choca"], "choca_en_max": found["max"]["choca"]}
        print(f"{joint:22s} pedido {wanted[0]:+.2f} a {wanted[1]:+.2f}  libre {found['min']['rad']:+.2f} a {found['max']['rad']:+.2f}"
              f"  {'bien' if ok else 'CHOCA: ' + str([found[end]['choca'] for end in ('min', 'max') if found[end]['choca']])}")
    for name, angles in POSES.items():
        set_pose(model, data, angles)
        found = contacts(model, data)
        passes &= not found
        report["posturas"][name] = found
        print(f"{name:40s} {'bien' if not found else 'CHOCA: ' + str(found[:3])}")
    for problem in report["tronco"]:
        print("Tronco:", problem)
    set_pose(model, data, {})
    mujoco.mj_kinematics(model, data)
    report["altura_mm"] = round(float(max(data.geom_xpos[index][2] + model.geom_size[index][2]
                                              for index in range(model.ngeom))) * 1e3, 1)
    report["cumple"] = bool(passes)
    report["cajas"] = [{"nombre": name, "cuerpo": body, "centro_m": np.round(center, 5).tolist(), "medias_m": np.round(half, 5).tolist()}
                       for name, body, center, half in design.all_boxes()]
    OUTPUT.write_text(json.dumps(report, indent=1, ensure_ascii=False) + "\n", encoding="utf-8")
    print(f"Altura {report['altura_mm']} mm. {'Cumple' if passes else 'NO cumple'}. Guardado en {OUTPUT.relative_to(hd1910.ROOT)}")


if __name__ == "__main__":
    main()
