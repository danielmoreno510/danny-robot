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
  vale). Cada componente (batería, Orange Pi, IMU, placa del bus, regulador, interruptor y conector de la batería; desde el 7 de
  diciembre) queda a 0,5 mm o más de las piezas, de las cajas de servo y de los demás, salvo de la pieza a la que va sujeto, que toca
  sin meterse en ella, y a 0,5 mm o más de todo lo que se mueve. La batería sale hacia atrás quitando solo la tapa trasera (y su
  conector, antes).
- La masa de cada cuerpo en `robot_design.PARTS` es la del CAD, a 0,5 g o menos: así el presupuesto y los cálculos usan las piezas
  dibujadas. (Hasta el 6 de diciembre el criterio era quedar por debajo de la estimada; se cambió al dibujar todas las piezas de la pierna.)
- Paredes de 2,5 mm o más (las da la construcción, `design.WALL`); 2 mm en la carcasa del tronco, la de la arquitectura.
Lo que no comprueba: choques entre las dos piernas, ni del brazo con la pierna (los cubre check_servo_layout.py con cajas), la cabeza,
cables y la resistencia.

    .venv/bin/python analysis/check_printed_parts.py
"""

import json

import numpy as np

import hd1910
import printed_parts as parts
import robot_design as design
from sweep_geometry import (CLEARANCE, LIMB_BODIES, OVERLAP, ROUNDING, SIDE_BODIES, Poser, box_solid,
                            drawn_parts, obstacles, own_case, sweeps)

MASS_TOLERANCE = 0.5  # g
OUTPUT = hd1910.ROOT / "results" / "printed_parts.json"
STL_DIR = hd1910.ROOT / "cad" / "parts"


def cable_exits_clear(drawn, others):
    """Holgura de cada salida de cable con las piezas de su mismo cuerpo y, en el tronco, con la batería y la Orange Pi. Las de otros
    cuerpos se miran en los recorridos."""
    contents = [(item.name, box_solid(item.center, item.half)) for item in design.TORSO_CONTENTS]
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


def torso_inside(torso_parts):
    """Lo de dentro del tronco: ninguna pieza se mete en una caja de servo; cada componente queda a la holgura de las piezas, de las cajas
    de servo y de los demás componentes, salvo de la pieza a la que va sujeto, que toca sin meterse en ella; y la batería sale hacia
    atrás sin la tapa trasera. Devuelve {prueba: {medida, "cumple"}}."""
    cases = [(name, box_solid(center, half)) for name, body, center, half in design.all_boxes()
             if body == "torso" and name.endswith(" caja")]
    results = {}
    for piece_name, piece in torso_parts:
        for name, case in cases:
            overlap = (piece ^ case).volume()
            results[f"{piece_name} / {name}"] = {"mm3_dentro": round(overlap, 3), "cumple": bool(overlap <= OVERLAP)}
        for item in design.TORSO_CONTENTS:
            solid = box_solid(item.center, item.half)
            if piece_name == item.mount:
                overlap = (piece ^ solid).volume()
                results[f"{piece_name} / {item.name}"] = {"mm3_dentro": round(overlap, 3), "cumple": bool(overlap <= OVERLAP)}
            else:
                gap = piece.min_gap(solid, CLEARANCE + 2)
                results[f"{piece_name} / {item.name}"] = {"mm": round(float(gap), 2), "cumple": bool(gap >= CLEARANCE - ROUNDING)}
    items = [(item.name, box_solid(item.center, item.half)) for item in design.TORSO_CONTENTS]
    for index, (name, solid) in enumerate(items):
        for other, other_solid in items[index + 1:] + cases:
            gap = solid.min_gap(other_solid, CLEARANCE + 2)
            results[f"{name} / {other}"] = {"mm": round(float(gap), 2), "cumple": bool(gap >= CLEARANCE - ROUNDING)}
    battery = next(item for item in design.TORSO_CONTENTS if item.name.startswith("batería"))
    path = box_solid(np.asarray(battery.center) - (design.BATTERY_OUT / 2, 0, 0), np.asarray(battery.half) + (design.BATTERY_OUT / 2, 0, 0))
    blocking = [piece for piece_name, piece in torso_parts if "trasera" not in piece_name] + [case for _, case in cases]
    overlap = sum((path ^ piece).volume() for piece in blocking)
    results["la batería sale por detrás"] = {"mm3_en_el_camino": round(overlap, 3), "cumple": bool(overlap <= OVERLAP)}
    return results


def main():
    poser = Poser()
    drawn = drawn_parts()
    others = obstacles()
    pairs = [(piece, other) for piece in drawn for other in others + drawn
             if other[1] != piece[1] and not own_case(other[0], piece[2]) and not own_case(piece[0], other[2])]
    pairs = list({(min(a[0], b[0]), max(a[0], b[0])): (a, b) for a, b in pairs}.values())
    # cada recorrido mira las parejas con algo del miembro que se mueve
    limb_pairs = {limb: [(a, b) for a, b in pairs if (a[1] in bodies or b[1] in bodies) and not ({a[1], b[1]} & (SIDE_BODIES - bodies))]
                  for limb, bodies in LIMB_BODIES.items()}
    worst = {}
    count = 0
    for label, limb, angles in sweeps():
        poser.pose(angles)
        count += 1
        for first, second in limb_pairs[limb]:
            gap = poser.place(first).min_gap(poser.place(second), CLEARANCE + 2)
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
