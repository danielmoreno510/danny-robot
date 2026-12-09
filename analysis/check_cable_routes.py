"""
Comprueba el recorrido de cada cable (`cable_routes.py`): los del bus entre servos de la pierna y del brazo, en el recorrido de posturas
de las piezas (`sweep_geometry.sweeps`), y los de dentro del tronco (ramas del bus y alimentación), en la postura cero. Escribe
`results/cable_routes.json`.

Criterios, fijados el 7 de diciembre antes de trazar:
- Largo: en la peor postura, a cada cable le sobran 10 mm o más del cable de 8 o 15 cm que se le asigna (el más corto que llega). Se mide
  de clavija a clavija, por la ruta; en el hombro, más lo que se enrolla. Los de alimentación se hacen a medida.
- Pellizcos: 0,5 mm o más de holgura entre el cable (cilindro de Ø1,6, E; Ø4 los pares de alimentación) y todo lo que se mueve
  respecto a él: piezas, cajas, bocinas y cajas envolventes. Un tramo libre, entre dos cuerpos, se mide con todo, también con las piezas
  que atraviesa por su paso. Con lo de su mismo cuerpo, componentes del tronco incluidos, no se mete en nada: por donde atraviesa una
  pieza, la pieza lleva un paso (los de dentro del tronco no atraviesan ninguna). Dentro del tronco, también el lado derecho.
- Cruces (añadido el 7 de diciembre, con los cables de dentro del tronco): dos cables distintos no se meten uno en otro donde van
  fijos al tronco; pueden tocarse. Y ningún cable fijo al tronco está en el camino de la batería al sacarla hacia atrás.
- Hombro: el tramo enrollado cabe en el hueco entre la pared del tronco y el eslabón, alrededor del resalte: el anillo libre tiene más
  área que el cable que se guarda (E: cable plano, 3 mm de ancho).
Lo que no comprueba: los cables de la Orange Pi (hace falta la placa en mano), cómo se dobla y se tuerce el cable de verdad (aquí va en
tramos rectos), ni el lado derecho fuera del tronco (es simétrico).

    .venv/bin/python analysis/check_cable_routes.py
"""

import json
from dataclasses import replace

import manifold3d
import numpy as np

import cable_routes as routes
import hd1910
import robot_design as design
from sweep_geometry import CLEARANCE, LIMB_BODIES, OVERLAP, ROUNDING, Poser, box_solid, drawn_parts, obstacles, sweeps

OUTPUT = hd1910.ROOT / "results" / "cable_routes.json"
CABLE_WIDTH = 3.0  # mm (E)
SEGMENTS = 12
MIN_WRAP = 0.2  # rad que separan como mínimo los dos extremos del enrollado, para que el cable no se doble sobre sí mismo


def capsule(start, end, radius):
    start, end = np.asarray(start, dtype=float), np.asarray(end, dtype=float)
    ball = manifold3d.Manifold.sphere(radius * 1e3, SEGMENTS)
    return (ball.translate(start) + ball.translate(end)).hull()


def near(first, second, margin):
    """Las cajas de los dos sólidos se acercan a menos de `margin`."""
    a, b = first.bounding_box(), second.bounding_box()
    return all(a[i] - margin <= b[i + 3] and b[i] - margin <= a[i + 3] for i in range(3))


def solids_for(limb):
    """Lo que puede pellizcar un cable de ese miembro: piezas y obstáculos del miembro y del tronco, con lo de dentro del tronco, sin las
    salidas de cable (son el sitio del propio cable)."""
    bodies = LIMB_BODIES.get(limb, set()) | {"torso"}
    return [item for item in drawn_parts() + obstacles() if item[1] in bodies and not item[0].startswith("salida de cable")]


def excluded(segment, name):
    """El tramo que sale de una clavija entra en la caja de su servo, o en el componente del tronco en el que se enchufa."""
    return any((point.plug and name in (f"left_{point.plug} caja", f"right_{point.plug} caja", f"{point.plug} caja")) or (point.inside and name == point.inside) for point in segment)


def mirrored(route):
    """La ruta del lado derecho, para los cables que solo van por el tronco: lo de dentro del tronco no es simétrico."""
    return replace(route, points=tuple(replace(point, at=(point.at[0], -point.at[1], point.at[2])) for point in route.points))


def own_body_overlaps(route, solids, only=None):
    """Volumen, en mm³, que cada tramo fijo se mete en lo de su mismo cuerpo (postura cero); con `only`, solo los fijos a ese cuerpo."""
    found = {}
    for first, second in routes.segments(route):
        rigid = set(first.bodies) & set(second.bodies)
        if not rigid or (only and rigid != {only}):
            continue
        shape = capsule(first.at, second.at, route.radius)
        for name, body, _, solid in solids:
            if body in rigid and not excluded((first, second), name) and near(shape, solid, 0):
                volume = (shape ^ solid).volume()
                if volume > OVERLAP:
                    key = f"{name} ({np.round(first.at, 1).tolist()} → {np.round(second.at, 1).tolist()})"
                    found[key] = round(volume, 2)
    return found


def segment_distance(first, second):
    """Distancia mínima entre dos segmentos (mm): el mínimo de la función convexa a lo largo de los dos, por búsqueda ternaria anidada."""
    (a, b), (c, d) = first, second

    def nearest(point):
        span = d - c
        along = np.clip((point - c) @ span / max(span @ span, 1e-12), 0, 1)
        return np.linalg.norm(point - (c + along * span))

    low, high = 0.0, 1.0
    for _ in range(60):
        one, two = low + (high - low) / 3, high - (high - low) / 3
        if nearest(a + (b - a) * one) <= nearest(a + (b - a) * two):
            high = two
        else:
            low = one
    return float(nearest(a + (b - a) * (low + high) / 2))


def battery_path_overlaps(route):
    """Volumen, en mm³, que los tramos fijos al tronco (de los dos lados) se meten en el camino de la batería al sacarla hacia atrás."""
    battery = next(item for item in design.TORSO_CONTENTS if item.name.startswith("batería"))
    path = box_solid(np.asarray(battery.center) - (design.BATTERY_OUT / 2, 0, 0), np.asarray(battery.half) + (design.BATTERY_OUT / 2, 0, 0))
    found = {}
    for version in (route,) if route.centered else (route, mirrored(route)):
        for first, second in routes.segments(version):
            if "torso" in first.bodies and "torso" in second.bodies:
                volume = (capsule(first.at, second.at, version.radius) ^ path).volume()
                if volume > OVERLAP:
                    found[f"{np.round(first.at, 1).tolist()} → {np.round(second.at, 1).tolist()}"] = round(volume, 2)
    return found


def crossings():
    """Los tramos fijos al tronco de dos cables distintos no se meten uno en otro (pueden tocarse): {pareja: mm de hueco, negativo si se
    meten}. Con los dos lados, porque lo de dentro del tronco no es simétrico."""
    pieces = []
    for route in routes.ROUTES:
        for name, version in ((route.name, route),) if route.centered else ((route.name, route), (f"{route.name} (derecho)", mirrored(route))):
            for first, second in routes.segments(version):
                if "torso" in first.bodies and "torso" in second.bodies:
                    pieces.append((name, (np.array(first.at), np.array(second.at)), version.radius * 1e3))
    worst = {}
    for index, (name, segment, radius) in enumerate(pieces):
        for other, other_segment, other_radius in pieces[index + 1:]:
            if other != name:
                gap = segment_distance(segment, other_segment) - radius - other_radius
                key = " / ".join(sorted((name, other)))
                worst[key] = round(min(worst.get(key, np.inf), gap), 2)
    return worst


def coil_length(route, poser, postures):
    """Lo que hace falta de cable para el enrollado en la peor postura, y lo que se guarda en el hueco en la mejor. mm."""
    coil = route.coil
    fixed, turning = route.points[coil.after], route.points[coil.after + 1]
    shaft = np.array(next(s for s in design.SERVOS if s.joint == coil.joint).shaft) * 1e3
    axis = np.array(design.JOINT_AXES[coil.joint], dtype=float)
    plane = [i for i in range(3) if not axis[i]]

    def angle(point):
        offset = point - shaft
        return np.arctan2(offset[plane[0]], offset[plane[1]])

    def radius(point):
        offset = point - shaft
        return float(np.hypot(offset[plane[0]], offset[plane[1]]))

    start = angle(np.array(fixed.at))
    turns = []
    for angles in postures:
        poser.pose(angles)
        moved = poser.point(turning.bodies[0], turning.at)
        turns.append(angle(moved) - start)
    turns = np.unwrap(np.array(turns))
    best = None
    for sign in (1, -1):  # el cable da la vuelta por un lado o por el otro, y quizá una vuelta más
        for extra in range(-2, 3):
            span = sign * (turns + 2 * np.pi * extra)
            if span.min() >= MIN_WRAP and (best is None or span.max() < best.max()):
                best = span
    middle = (radius(np.array(fixed.at)) + radius(np.array(turning.at))) / 2
    radial = abs(radius(np.array(fixed.at)) - radius(np.array(turning.at)))
    longest = middle * best.max() + radial
    stored = middle * (best.max() - best.min())
    inner = design.HORN_RADIUS * 1e3 + CLEARANCE  # el resalte
    outer = max(radius(np.array(fixed.at)), radius(np.array(turning.at))) + route.radius * 1e3
    area = np.pi * (outer ** 2 - inner ** 2)
    return {"radio_mm": round(middle, 1), "vueltas_rad": [round(float(best.min()), 2), round(float(best.max()), 2)],
            "largo_max_mm": round(float(longest), 1), "se_guarda_mm": round(float(stored), 1),
            "area_del_anillo_mm2": round(float(area), 0), "area_del_cable_guardado_mm2": round(float(stored * CABLE_WIDTH), 0),
            "cabe": bool(stored * CABLE_WIDTH <= area)}


def check(route, poser):
    solids = solids_for(route.limb)
    postures = [(label, angles) for label, limb, angles in sweeps() if limb == route.limb] or [("cero", {})]
    pairs = routes.segments(route)
    rigid_shapes = []
    for first, second in pairs:
        rigid = set(first.bodies) & set(second.bodies)
        rigid_shapes.append((sorted(rigid)[0], capsule(first.at, second.at, route.radius)) if rigid else None)
    longest = 0.0
    worst = {}
    for label, angles in postures:
        poser.pose(angles)
        length = 0.0
        for index, (first, second) in enumerate(pairs):
            start = poser.point(first.bodies[0], first.at)
            end = poser.point(second.bodies[0], second.at)
            length += float(np.linalg.norm(end - start))
            if rigid_shapes[index]:
                body, shape = rigid_shapes[index]
                placed = shape.transform(poser.transform(body))
                attached = set(first.bodies) & set(second.bodies)
            else:
                placed = capsule(start, end, route.radius)
                attached = set(first.bodies) | set(second.bodies)
            for item in solids:
                name, body = item[0], item[1]
                if excluded((first, second), name):
                    continue
                other = poser.place(item)
                if rigid_shapes[index] and body in attached:
                    continue  # un tramo fijo, con lo de su mismo cuerpo, se mira una vez, en la postura cero
                if body in attached and near(placed, other, 0) and (placed ^ other).volume() > OVERLAP:
                    gap = 0.0
                else:
                    if not near(placed, other, CLEARANCE + 1):
                        continue
                    gap = float(placed.min_gap(other, CLEARANCE + 1))
                key = f"tramo {index + 1} / {name}"
                if key not in worst or gap < worst[key]["mm"]:
                    worst[key] = {"mm": round(gap, 2), "postura": label, "rad": {k: float(v) for k, v in angles.items()}}
        longest = max(longest, length)
    result = {"tramos": [[np.round(a.at, 1).tolist(), np.round(b.at, 1).tolist()] for a, b in pairs]}
    if route.coil:
        coil = coil_length(route, poser, [angles for _, angles in postures])
        result["enrollado"] = coil
        longest += coil["largo_max_mm"]
    fits = [length for length in route.lengths if length * 1e3 - longest >= routes.SLACK * 1e3]
    result["largo_max_mm"] = round(longest, 1)
    result["cable_mm"] = (round(fits[0] * 1e3) if fits else None) if route.lengths else "a medida"
    result["sobra_mm"] = round(fits[0] * 1e3 - longest, 1) if fits else None
    if not route.centered:  # lo de dentro del tronco no es simétrico: los tramos fijos al tronco se miran también a la derecha
        result["dentro_de_su_cuerpo_mm3_lado_derecho"] = own_body_overlaps(mirrored(route), solids, "torso")
    result["en_el_camino_de_la_bateria_mm3"] = battery_path_overlaps(route)
    result["pellizcos"] = {key: value for key, value in worst.items() if value["mm"] < CLEARANCE - ROUNDING}
    result["mas_cerca"] = dict(sorted(worst.items(), key=lambda item: item[1]["mm"])[:5])
    result["dentro_de_su_cuerpo_mm3"] = own_body_overlaps(route, solids)
    result["cumple"] = bool((fits or not route.lengths) and not result["pellizcos"] and not result["dentro_de_su_cuerpo_mm3"]
                            and not result.get("dentro_de_su_cuerpo_mm3_lado_derecho") and not result["en_el_camino_de_la_bateria_mm3"]
                            and (not route.coil or result["enrollado"]["cabe"]))
    return result


def main():
    poser = Poser()
    report = {"criterio": {"holgura_mm": CLEARANCE, "sobra_mm": routes.SLACK * 1e3, "radio_del_cable_mm": routes.CABLE_RADIUS * 1e3,
                           "largos_mm": [round(length * 1e3) for length in routes.LENGTHS]}, "cables": {}}
    for route in routes.ROUTES:
        result = check(route, poser)
        result["cables"] = 1 if route.centered else 2
        report["cables"][route.name] = result
        print(f"{route.name}: {result['largo_max_mm']} mm, cable de {result['cable_mm']} (sobra {result['sobra_mm']})  "
              f"{'cumple' if result['cumple'] else 'NO cumple'}")
        for key, value in result["pellizcos"].items():
            print(f"   pellizco {key}: {value['mm']} mm en {value['postura']} {value['rad']}")
        for key, value in {**result["dentro_de_su_cuerpo_mm3"], **result.get("dentro_de_su_cuerpo_mm3_lado_derecho", {})}.items():
            print(f"   atraviesa {key}: {value} mm³")
        for key, value in result["en_el_camino_de_la_bateria_mm3"].items():
            print(f"   en el camino de la batería {key}: {value} mm³")
        if route.coil:
            print(f"   enrollado: {result['enrollado']}")
    report["cruces"] = {key: gap for key, gap in crossings().items() if gap < 0}
    for key, gap in report["cruces"].items():
        print(f"   se cruzan {key}: {gap} mm")
    counts = {}
    for result in report["cables"].values():
        counts[result["cable_mm"]] = counts.get(result["cable_mm"], 0) + result["cables"]
    report["cables_por_largo"] = {str(key): value for key, value in counts.items()}
    report["cumple"] = all(result["cumple"] for result in report["cables"].values()) and not report["cruces"]
    OUTPUT.write_text(json.dumps(report, indent=1, ensure_ascii=False) + "\n", encoding="utf-8")
    print(f"Cables por largo (los dos lados): {report['cables_por_largo']}")
    print(f"{'Cumple' if report['cumple'] else 'NO cumple'}. Informe en {OUTPUT.relative_to(hd1910.ROOT)}")


if __name__ == "__main__":
    main()
