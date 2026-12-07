"""
Comprueba las piezas impresas de `printed_parts.py` con su forma real: holgura con todo lo que se mueve respecto a ellas en el recorrido de
las articulaciones, y que la masa de `robot_design.py` sea la del CAD. Escribe las STL para imprimir en `cad/parts/` y el informe,
con las primitivas que dibuja el script de Fusion BuildPrintedParts, en `results/printed_parts.json`.

Criterios, fijados antes de dibujar:
- Holgura de 0,5 mm o más (tolerancia de impresión, E) entre cada pieza y cualquier sólido de otro cuerpo de la misma pierna, del mismo
  brazo o del tronco: piezas, cajas de servo, bocinas (disco hasta 2,55 mm de la caja) y las cajas envolventes de lo que aún no está
  dibujado. No cuenta la bocina contra su propia caja. Recorridos de la pierna: cadera yaw por todo su rango;
  cadera roll y pitch en rejilla; cadera pitch y rodilla en rejilla, con la rodilla hasta 1,6 rad (de rodillas) con la pierna adelante o
  recta y hasta 1,0 con la pierna atrás (caminar hacia atrás, preparar la patada); rodilla de 0 a 2,4 con
  la cadera a −1,5 (sentadilla); tobillo pitch y roll en rejilla; tobillo pitch por todo su rango en la sentadilla. Del brazo: hombro
  pitch y roll en rejilla, por todo su rango.
- Salida del cable de las dos tomas de cada servo (añadido el 6 de diciembre, con posición estimada, E): 0,5 mm o más de holgura con
  todas las piezas, también las de su mismo cuerpo, y con la batería y la Orange Pi; contra lo que gira, en los recorridos de arriba.
- Dentro del tronco (añadido el 6 de diciembre, al dibujarlo): ninguna pieza se mete en una caja de servo (tocarla donde se atornilla
  vale), y queda a 0,5 mm o más de la batería y de la Orange Pi. La batería sale hacia atrás quitando solo la tapa trasera.
- La masa de cada cuerpo en `robot_design.PARTS` es la del CAD, a 0,5 g o menos: así el presupuesto y los cálculos usan las piezas
  dibujadas. (Hasta el 6 de diciembre el criterio era quedar por debajo de la estimada; se cambió al dibujar todas las piezas de la pierna.)
- Paredes de 2,5 mm o más (las da la construcción, `design.WALL`); 2 mm en la carcasa del tronco, la de la arquitectura.
Lo que no comprueba: choques entre las dos piernas, ni del brazo con la pierna (los cubre check_servo_layout.py con cajas), la cabeza,
cables y la resistencia.

    .venv/bin/python analysis/check_printed_parts.py
"""

import itertools
import json

import manifold3d
import mujoco
import numpy as np

import hd1910
import printed_parts as parts
import robot_design as design

CLEARANCE = 0.5  # mm
ROUNDING = 1e-6  # mm: un hueco cortado a la holgura justa mide 0,4999999…
STEP = 0.05  # rad
GRID_STEP = 0.1  # rad, en las rejillas de dos articulaciones
BENT_KNEE_BACK = 1.0  # rad de rodilla que hacen falta con la pierna atrás (caminar hacia atrás, preparar la patada)
MASS_TOLERANCE = 0.5  # g
SQUAT = {"hip_pitch": -1.5, "knee": 2.4}
OUTPUT = hd1910.ROOT / "results" / "printed_parts.json"
STL_DIR = hd1910.ROOT / "cad" / "parts"
LEG_BODIES = {"hip_yaw", "hip_roll", "thigh", "shin", "ankle", "foot"}
ARM_BODIES = {"shoulder", "arm"}
SIDE_BODIES = LEG_BODIES | ARM_BODIES
BODIES = SIDE_BODIES | {"torso"}
OVERLAP = 0.01  # mm³: tocar una caja de servo no es meterse en ella
BATTERY_OUT = 0.05  # m que se desliza la batería hacia atrás para sacarla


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


def obstacles():
    """Sólidos del lado izquierdo y del tronco que no son piezas dibujadas: cajas de servo, bocinas y las cajas envolventes de los
    cuerpos sin dibujar. (nombre, cuerpo, servo de la bocina o None, sólido en mm)."""
    drawn = {part.body for part in parts.PARTS}
    found = []
    for name, body, center, half in design.all_boxes():
        bare = body.removeprefix("left_")
        if bare not in BODIES or body.startswith("right_") or (bare in drawn and not name.endswith(" caja")):
            continue
        found.append((name, bare, None, box_solid(center, half)))
    for servo in design.SERVOS:
        if servo.case_body not in BODIES or servo.joint not in design.LEG_JOINTS + design.ARM_JOINTS:
            continue
        axis = np.array(design.JOINT_AXES[servo.joint], dtype=float)
        for side in (1, -1):
            if servo.plate_side and side != np.sign(np.dot(servo.plate_side, axis)):
                continue
            shaft = np.array(servo.shaft)
            disc = parts.cylinder(shaft + axis * side * (design.CASE_FACE + parts.HORN_GAP),
                                  shaft + axis * side * design.HORN_TOP, design.HORN_RADIUS)
            label = {(0, 0, 1): "arriba", (0, 0, -1): "abajo", (0, 1, 0): "izquierda", (0, -1, 0): "derecha", (1, 0, 0): "delante",
                     (-1, 0, 0): "detrás"}[tuple(int(v) for v in axis * side)]
            found.append((f"bocina de {servo.joint} {label}", servo.bracket_body, servo.joint, parts.primitive_solid(disc)))
    for servo in design.SERVOS:
        if servo.case_body in BODIES:
            for exit_box, label in zip(parts.cable_exits(servo.joint), ("+", "−") if not servo.cable_edge else ("salida", "cruce")):
                found.append((f"salida de cable de {servo.joint} {label}", servo.case_body, None, parts.primitive_solid(exit_box)))
    return found


def cable_exits_clear(drawn, others):
    """Holgura de cada salida de cable con las piezas de su mismo cuerpo y, en el tronco, con la batería y la Orange Pi. Las de otros
    cuerpos se miran en los recorridos."""
    contents = [(name, box_solid(center, half)) for name, center, half in design.TORSO_CONTENTS]
    results = {}
    for name, body, _, shape in others:
        if not name.startswith("salida de cable"):
            continue
        neighbours = [(piece, solid) for piece, piece_body, _, solid in drawn if piece_body == body]
        neighbours += contents if body == "torso" else []
        for piece, solid in neighbours:
            gap = shape.min_gap(solid, CLEARANCE + 2)
            results[f"{name} / {piece}"] = {"mm": round(float(gap), 2), "cumple": bool(gap >= CLEARANCE - ROUNDING)}
    return results


def box_solid(center, half):
    return manifold3d.Manifold.cube(np.asarray(half) * 2e3).translate((np.asarray(center) - half) * 1e3)


def torso_inside(torso_parts):
    """Lo de dentro del tronco: ninguna pieza se mete en una caja de servo, holgura con la batería y la Orange Pi, y la batería sale
    hacia atrás sin la tapa trasera. Devuelve {prueba: {medida, "cumple"}}."""
    cases = [(name, box_solid(center, half)) for name, body, center, half in design.all_boxes()
             if body == "torso" and name.endswith(" caja")]
    results = {}
    for piece_name, piece in torso_parts:
        for name, case in cases:
            overlap = (piece ^ case).volume()
            results[f"{piece_name} / {name}"] = {"mm3_dentro": round(overlap, 3), "cumple": bool(overlap <= OVERLAP)}
        for name, center, half in design.TORSO_CONTENTS:
            gap = piece.min_gap(box_solid(center, half), CLEARANCE + 2)
            results[f"{piece_name} / {name}"] = {"mm": round(float(gap), 2), "cumple": bool(gap >= CLEARANCE - ROUNDING)}
    name, center, half = next(item for item in design.TORSO_CONTENTS if item[0].startswith("batería"))
    path = box_solid(np.asarray(center) - (BATTERY_OUT / 2, 0, 0), np.asarray(half) + (BATTERY_OUT / 2, 0, 0))
    blocking = [piece for piece_name, piece in torso_parts if "trasera" not in piece_name] + [case for _, case in cases]
    overlap = sum((path ^ piece).volume() for piece in blocking)
    results["la batería sale por detrás"] = {"mm3_en_el_camino": round(overlap, 3), "cumple": bool(overlap <= OVERLAP)}
    return results


def own_case(name, horn_joint):
    return horn_joint is not None and name == f"left_{horn_joint} caja"


def main():
    model = design.build_model(floor=False, collisions=False, limits=False)
    data = mujoco.MjData(model)
    data.qpos[3] = 1
    mujoco.mj_kinematics(model, data)
    origin = {body: data.xpos[model.body(model_body(body)).id].copy() * 1e3 for body in BODIES}
    drawn = [(part.name, part.body, None, parts.part_solid(part)) for part in parts.PARTS]
    others = obstacles()
    pairs = [(piece, other) for piece in drawn for other in others + drawn
             if other[1] != piece[1] and not own_case(other[0], piece[2]) and not own_case(piece[0], other[2])]
    pairs = list({(min(a[0], b[0]), max(a[0], b[0])): (a, b) for a, b in pairs}.values())
    moving = {"pierna": LEG_BODIES, "brazo": ARM_BODIES}  # cada recorrido mira las parejas con algo del miembro que se mueve
    limb_pairs = {limb: [(a, b) for a, b in pairs if (a[1] in bodies or b[1] in bodies) and not ({a[1], b[1]} & (SIDE_BODIES - bodies))]
                  for limb, bodies in moving.items()}
    worst = {}
    count = 0
    for label, limb, angles in sweeps():
        data.qpos[:] = 0
        data.qpos[3] = 1
        for joint, angle in angles.items():
            data.qpos[model.jnt_qposadr[model.joint(f"left_{joint}").id]] = angle
        mujoco.mj_kinematics(model, data)
        count += 1
        placed = {}

        def place(item):
            name, body, _, shape = item
            if name not in placed:
                identifier = model.body(model_body(body)).id
                rotation = data.xmat[identifier].reshape(3, 3)
                shift = data.xpos[identifier] * 1e3 - rotation @ origin[body]
                placed[name] = shape.transform(np.hstack([rotation, shift[:, None]]))
            return placed[name]

        for first, second in limb_pairs[limb]:
            gap = place(first).min_gap(place(second), CLEARANCE + 2)
            key = f"{first[0]} / {second[0]}"
            if key not in worst or gap < worst[key]["mm"]:
                worst[key] = {"mm": round(float(gap), 2), "postura": label, "rad": {k: float(v) for k, v in angles.items()}}
    failures = {key: value for key, value in worst.items() if value["mm"] < CLEARANCE}
    print(f"{count} posturas, {sum(map(len, limb_pairs.values()))} parejas. Holgura mínima por pareja (las de menos de {CLEARANCE + 2} mm):")
    for key, value in sorted(worst.items(), key=lambda item: item[1]["mm"]):
        if value["mm"] < CLEARANCE + 2:
            print(f"  {value['mm']:5.2f} mm  {key:55s} {value['postura']} {value['rad']}  {'NO' if value['mm'] < CLEARANCE else 'bien'}")
    exits = cable_exits_clear(drawn, others)
    for key, value in exits.items():
        if not value["cumple"]:
            print(f"  NO {key}: {value['mm']} mm")
    inside = torso_inside([(name, shape) for name, body, _, shape in drawn if body == "torso"])
    for key, value in inside.items():
        if not value["cumple"] or "sale" in key:
            print(f"  {key}: {value}")
    estimated = {}
    for part in design.PARTS:
        if part.group == "estructura impresa":
            body = part.body.format(side="left").removeprefix("left_")
            estimated[body] = estimated.get(body, 0.0) + part.grams
    masses = {}
    for body in sorted({part.body for part in parts.PARTS}):
        grams = sum(parts.part_grams(part) for part in parts.PARTS if part.body == body)
        ok = abs(grams - estimated[body]) <= MASS_TOLERANCE
        masses[body] = {"cad_g": round(grams, 1), "en_robot_design_g": estimated[body], "cumple": bool(ok)}
        print(f"Masa de {body}: CAD {grams:.1f} g, robot_design {estimated[body]} g  {'bien' if ok else 'NO: cambiarla en robot_design.PARTS'}")
    STL_DIR.mkdir(parents=True, exist_ok=True)
    for stale in STL_DIR.glob("*.stl"):
        stale.unlink()
    for part in parts.PARTS:
        for sign in (1, -1) if part.per_side else (1,):
            suffix = f"_{'izquierda' if sign > 0 else 'derecha'}" if part.per_side else ""
            parts.write_stl(STL_DIR / f"{part.name}{suffix}.stl", parts.part_solid(part, sign).to_mesh())
    passes = not failures and all(item["cumple"] for item in masses.values()) and all(item["cumple"] for item in inside.values())
    passes = passes and all(item["cumple"] for item in exits.values())
    report = {"cumple": passes, "criterio_holgura_mm": CLEARANCE, "posturas": count, "holguras": worst, "falla": failures,
              "dentro_del_tronco": inside, "salidas_de_cable": exits, "masas": masses,
              "piezas": [{"nombre": part.name, "cuerpo": part.body, "material": part.material, "por_lado": part.per_side,
                          "volumen_mm3": round(parts.part_solid(part).volume(), 1), "tornillos": part.screws,
                          "primitivas": [{"forma": p.shape, "desde_m": p.start, "hasta_m": p.end, "radio_m": p.radius,
                                          "radio_final_m": p.end_radius, "resta": p.cut} for p in part.primitives]}
                         for part in parts.PARTS]}
    OUTPUT.write_text(json.dumps(report, indent=1, ensure_ascii=False) + "\n", encoding="utf-8")
    print(f"{'Cumple' if passes else 'NO cumple'}. STL en {STL_DIR.relative_to(hd1910.ROOT)}, informe en {OUTPUT.relative_to(hd1910.ROOT)}")


if __name__ == "__main__":
    main()
