"""
Exporta el robot del CAD a MuJoCo (etapa 2.3): `model/danny.xml` con las mallas de las piezas impresas en `model/meshes/` (OBJ), y lo comprueba.

Se ven las piezas impresas (mallas en su sitio, con la masa y la inercia de su volumen), las cajas de los servos (24 g cada una), la
batería y la Orange Pi. Lo demás de cada cuerpo (electrónica pequeña, cables, tornillos y la cabeza, que aún no está dibujada) va en una
caja con la masa que le falta al cuerpo para ser la de `robot_design.py`. Choca con las cajas envolventes de `robot_design.all_boxes()`,
las que comprueba `check_servo_layout.py`, en el grupo 3 (ocultas en el visor); las mallas solo se ven. Los actuadores son servos de
posición equivalentes al HD-1910 a 7,4 V con la ganancia de firmware 32: rigidez, par de bloqueo, freno eléctrico y rozamiento base del
modelo medido. Sirven para verlo y probarlo; el entrenamiento usa el modelo BAM completo (`hd1910.Servos`).

Criterios, fijados antes de escribirlo:
- La masa de cada cuerpo es la de `robot_design.part_masses()`, a 0,5 g o menos, y el total es el del presupuesto.
- Cada malla está en su sitio: su caja envolvente coincide con la de la pieza en la postura cero a 0,01 mm o menos.
- Con los servos sujetando la postura cero, de pie en el suelo, el tronco no baja más de 5 mm ni se inclina más de 0,05 rad en 5 s, y al
  final solo tocan el suelo las dos plantas y nada más se toca.

    .venv/bin/python analysis/export_robot_model.py
"""

import json
import unicodedata

import mujoco
import numpy as np

import hd1910
import printed_parts as parts
import robot_design as design

MODEL_DIR = hd1910.ROOT / "model"
MESH_DIR = MODEL_DIR / "meshes"
MODEL_FILE = MODEL_DIR / "danny.xml"
OUTPUT = hd1910.ROOT / "results" / "robot_model.json"
VOLTS = 7.4
MASS_TOLERANCE = 0.5  # g
PLACE_TOLERANCE = 0.01  # mm
STAND_SECONDS = 5.0
MAX_DROP = 0.005  # m
MAX_TILT = 0.05  # rad
COLLISION_GROUP = 3
COLORS = {"PETG": [0.85, 0.85, 0.82, 1], "TPU": [0.15, 0.15, 0.15, 1], "servo": [0.1, 0.1, 0.12, 1], "batería": [0.2, 0.35, 0.7, 1],
          "Orange Pi": [0.1, 0.5, 0.25, 1], "resto": [0.6, 0.3, 0.2, 0.4]}


def file_name(text):
    """Nombre de archivo sin tildes ni espacios: el visor y otros sistemas lo leen sin problemas."""
    plain = unicodedata.normalize("NFKD", text).encode("ascii", "ignore").decode()
    return plain.replace(" ", "_")


def placed_parts():
    """(nombre en el modelo, pieza, signo del lado, cuerpo con lado) de cada pieza impresa."""
    for part in parts.PARTS:
        for side, sign in design.SIDES if part.per_side else (("", 1),):
            name = f"{part.name} {'izquierda' if sign > 0 else 'derecha'}" if part.per_side else part.name
            yield name, part, sign, design.side_name(part.body, side if part.per_side else "")


def write_obj(path, solid):
    """Malla OBJ en mm con sus caras indexadas. En STL, MuJoCo junta los vértices que coinciden en precisión simple y algunas piezas
    quedan con caras mal orientadas; con índices, la malla es la de manifold3d tal cual."""
    mesh = solid.to_mesh()
    vertices, faces = np.asarray(mesh.vert_properties)[:, :3], np.asarray(mesh.tri_verts) + 1
    lines = [f"v {x:.6f} {y:.6f} {z:.6f}" for x, y, z in vertices] + [f"f {a} {b} {c}" for a, b, c in faces]
    path.write_text("\n".join(lines) + "\n", encoding="ascii")


def add_box(body, origin, name, center, half, rgba, grams):
    geom = body.add_geom()
    geom.name = name
    geom.type = mujoco.mjtGeom.mjGEOM_BOX
    geom.pos = np.asarray(center) - origin
    geom.size = half
    geom.mass = grams * design.GRAMS
    geom.contype = geom.conaffinity = 0
    geom.group = 1
    geom.rgba = rgba
    return grams


def build_spec():
    """El modelo, con las mallas escritas en `model/meshes/`. Devuelve el MjSpec."""
    MESH_DIR.mkdir(parents=True, exist_ok=True)
    for stale in MESH_DIR.glob("*.obj"):
        stale.unlink()
    spec = mujoco.MjSpec()
    spec.modelname = "danny"
    spec.compiler.degree = False
    spec.meshdir = "meshes"
    spec.modelfiledir = str(MODEL_DIR)
    spec.option.timestep = 0.002
    spec.option.disableflags |= int(mujoco.mjtDisableBit.mjDSBL_FILTERPARENT)  # choca todo con todo, también padre con hijo
    light = spec.worldbody.add_light()
    light.pos = [0, -0.5, 1.0]
    light.dir = [0, 0.4, -1]
    floor = spec.worldbody.add_geom()
    floor.name = "suelo"
    floor.type = mujoco.mjtGeom.mjGEOM_PLANE
    floor.size = [2, 2, 0.1]
    floor.rgba = [0.55, 0.6, 0.65, 1]
    bodies = design.add_body_tree(spec)
    damping = hd1910.SERVO["friction_viscous"] + hd1910.SERVO["kt"] ** 2 / hd1910.SERVO["R"]  # freno eléctrico del motor
    for joint in spec.joints:
        if joint.type == mujoco.mjtJoint.mjJNT_HINGE:
            joint.damping = [damping, 0, 0]  # en MuJoCo 3.17 el amortiguamiento lleva tres coeficientes
            joint.frictionloss = hd1910.SERVO["friction_base"]
    added = {name: 0.0 for name in bodies}
    for name, part, sign, body_name in placed_parts():
        stem = file_name(name)
        write_obj(MESH_DIR / f"{stem}.obj", parts.part_solid(part, sign))
        mesh = spec.add_mesh()
        mesh.name = stem
        mesh.file = f"{stem}.obj"
        mesh.scale = [1e-3] * 3
        mesh.inertia = mujoco.mjtMeshInertia.mjMESH_INERTIA_EXACT
        body, origin = bodies[body_name]
        geom = body.add_geom()
        geom.name = name
        geom.type = mujoco.mjtGeom.mjGEOM_MESH
        geom.meshname = stem
        geom.pos = -origin
        grams = parts.part_grams(part)
        geom.mass = grams * design.GRAMS
        geom.contype = geom.conaffinity = 0
        geom.group = 1
        geom.rgba = COLORS[part.material]
        added[body_name] += grams
    for servo in design.SERVOS:
        for side, sign in design.servo_sides(servo):
            label, case_body, center, half = design.servo_boxes(servo, sign)[0]
            body_name = design.side_name(case_body, side)
            body, origin = bodies[body_name]
            added[body_name] += add_box(body, origin, f"servo {(side + ' ') if side else ''}{servo.joint}", center, half,
                                        COLORS["servo"], design.SERVO_G)
    torso, origin = bodies["torso"]
    for name, center, half in design.TORSO_CONTENTS:
        grams = design.BATTERY_G if name.startswith("batería") else sum(
            part.grams for part in design.PARTS if part.name in ("Orange Pi Zero 3W de 4 GB", "disipador del ordenador"))
        added["torso"] += add_box(torso, origin, name, center, half, COLORS["batería" if name.startswith("batería") else "Orange Pi"], grams)
    targets = design.part_masses()
    rest = {"torso": ("resto del tronco: electrónica, cables y tornillos", (0.0, 0.0, design.TORSO_CENTER_Z + 0.03), (0.008,) * 3),
            "head": ("cabeza sin dibujar: carcasa, cámara y audio", (0.0, 0.0, design.HEAD_CENTER_Z), design.HEAD_HALF)}
    for body_name, (name, center, half) in rest.items():
        body, origin = bodies[body_name]
        add_box(body, origin, name, center, half, COLORS["resto"], targets[body_name] - added[body_name])
    for name, body_name, center, half in design.all_boxes():
        body, origin = bodies[body_name]
        geom = body.add_geom()
        geom.name = f"choque {name}"
        geom.type = mujoco.mjtGeom.mjGEOM_BOX
        geom.pos = np.asarray(center) - origin
        geom.size = half
        geom.mass = 0
        geom.group = COLLISION_GROUP
        geom.rgba = [1, 0.2, 0.2, 0.3]
        geom.friction = [0.8, 0.01, 0.001]
    stiffness = hd1910.SERVO["firmware_kp"] * hd1910.SERVO["error_gain"] * hd1910.SERVO["error_gain_ratio"] * VOLTS * \
        hd1910.SERVO["kt"] / hd1910.SERVO["R"]
    stall = hd1910.stall_torque(VOLTS)
    for joint in spec.joints:
        if joint.type != mujoco.mjtJoint.mjJNT_HINGE:
            continue
        actuator = spec.add_actuator()
        actuator.name = joint.name
        actuator.target = joint.name
        actuator.trntype = mujoco.mjtTrn.mjTRN_JOINT
        actuator.set_to_position(kp=stiffness)
        actuator.ctrlrange = joint.range
        actuator.ctrllimited = 1
        actuator.forcerange = [-stall, stall]
        actuator.forcelimited = 1
    return spec


def check(model):
    """Comprueba los cuatro criterios sobre el modelo leído del XML."""
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    report = {}
    targets = design.part_masses()
    masses = {name: round(model.body(name).mass[0] / design.GRAMS, 2) for name in targets}
    mass_ok = all(abs(masses[name] - grams) <= MASS_TOLERANCE for name, grams in targets.items())
    total = float(sum(model.body_mass) / design.GRAMS)
    report["masa"] = {"por_cuerpo_g": masses, "total_g": round(total, 1), "presupuesto_g": round(design.total_grams(), 1),
                      "cumple": bool(mass_ok and abs(total - design.total_grams()) <= MASS_TOLERANCE)}
    worst = 0.0
    for name, part, sign, _ in placed_parts():
        geom = model.geom(name)
        mesh = model.mesh(geom.dataid[0])
        start, count = mesh.vertadr[0], mesh.vertnum[0]
        vertices = model.mesh_vert[start:start + count] @ data.geom_xmat[geom.id].reshape(3, 3).T + data.geom_xpos[geom.id]
        expected = np.array(parts.part_solid(part, sign).bounding_box()).reshape(2, 3) * 1e-3
        worst = max(worst, float(np.abs(np.array([vertices.min(axis=0), vertices.max(axis=0)]) - expected).max() * 1e3))
    report["mallas_en_su_sitio"] = {"peor_mm": round(worst, 4), "cumple": bool(worst <= PLACE_TOLERANCE)}
    start_height = float(data.qpos[2])
    data.ctrl[:] = 0
    while data.time < STAND_SECONDS:
        mujoco.mj_step(model, data)
    drop = start_height - float(data.qpos[2])
    up = data.xmat[model.body("torso").id].reshape(3, 3)[:, 2]
    tilt = float(np.arccos(np.clip(up[2], -1, 1)))
    report["de_pie"] = {"bajada_mm": round(drop * 1e3, 2), "inclinacion_rad": round(tilt, 4),
                        "cumple": bool(abs(drop) <= MAX_DROP and tilt <= MAX_TILT)}
    contacts = sorted({tuple(sorted((model.geom(c.geom1).name, model.geom(c.geom2).name))) for c in data.contact[:data.ncon]})
    stray = [pair for pair in contacts if "suelo" not in pair or not any("planta" in name for name in pair)]
    report["contactos_de_pie"] = {"pares": contacts, "cumple": bool(contacts) and not stray and
                                  {name for pair in contacts for name in pair} >= {"choque left_planta", "choque right_planta"}}
    report["cumple"] = all(item["cumple"] for item in report.values() if isinstance(item, dict))
    return report


def main():
    spec = build_spec()
    spec.compile()
    MODEL_FILE.write_text(spec.to_xml(), encoding="utf-8")
    model = mujoco.MjModel.from_xml_path(str(MODEL_FILE))
    report = check(model)
    print(f"Masa: {report['masa']['total_g']} g (presupuesto {report['masa']['presupuesto_g']})  {'bien' if report['masa']['cumple'] else 'NO'}")
    print(f"Mallas en su sitio: peor {report['mallas_en_su_sitio']['peor_mm']} mm  {'bien' if report['mallas_en_su_sitio']['cumple'] else 'NO'}")
    print(f"De pie {STAND_SECONDS:.0f} s: baja {report['de_pie']['bajada_mm']} mm, se inclina {report['de_pie']['inclinacion_rad']} rad  "
          f"{'bien' if report['de_pie']['cumple'] else 'NO'}")
    print(f"Contactos al final: {report['contactos_de_pie']['pares']}  {'bien' if report['contactos_de_pie']['cumple'] else 'NO'}")
    OUTPUT.write_text(json.dumps(report, indent=1, ensure_ascii=False) + "\n", encoding="utf-8")
    print(f"{'Cumple' if report['cumple'] else 'NO cumple'}. Modelo en {MODEL_FILE.relative_to(hd1910.ROOT)}, "
          f"informe en {OUTPUT.relative_to(hd1910.ROOT)}")


if __name__ == "__main__":
    main()
