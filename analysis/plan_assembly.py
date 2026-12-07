"""
Busca un orden de montaje en el que cada grupo entra en su sitio y se puede atornillar cada tornillo de las piezas impresas, y dice
qué tornillos no tienen ninguno. Escribe `results/assembly_plan.json`, del que sale la guía de montaje (documentation/assembly.md).

Cada tornillo une una pieza con un servo (a su caja, por una placa de sujeción, o a su bocina, por un brazo o una placa), o una tapa
con el tubo del tronco. Una unión es el grupo de tornillos de una pieza a un servo. Al atornillar una unión, el destornillador solo
puede chocar con lo que ya está unido a la pieza o al servo: lo suelto se aparta. Las articulaciones ya montadas se giran a mano (los
servos sin corriente).

Criterio, fijado el 7 de diciembre antes de calcular: el destornillador es un cilindro de Ø3,5 mm (E: la caña de un destornillador de
precisión PH0 o de una llave hexagonal de 1,3 mm) y 50 mm de largo, a lo largo del eje del tornillo desde la cara de su cabeza. Lo
tapa una pieza o un servo (caja, bocinas y salidas de cable) que se mete en él en la postura cero y en todas las del recorrido que se
prueban. Cumple si hay un orden de las uniones en el que ningún tornillo está tapado por lo que ya está unido (cada elemento por
separado al buscar el orden, y después, en ese orden, todos a la vez en una misma postura), contando también el
tornillo central de cada bocina, que se pone por el hueco del brazo, y en el que cada grupo entra en el otro sin meterse en él (ver
`Insertion`). Cada lado se monta por su cuenta, en el orden que haga falta. En el informe, cada unión dice qué grupo se mueve (el más
pequeño, como se haría a mano) y de qué lado llega respecto al otro.

Lo que no comprueba: el giro al meter una pieza (solo caminos rectos, o de dos tramos), el mango del destornillador más allá de 50 mm,
la mano que sujeta las piezas, los cables (se enchufan aparte) ni la cabeza, sin dibujar. Cuando una pieza del otro lado tapa un
tornillo, se gira ese lado con el del tornillo en la postura cero, no los dos a la vez.

    .venv/bin/python analysis/plan_assembly.py
"""

import json
import sys

import manifold3d
import numpy as np

import hd1910
import printed_parts as parts
import robot_design as design
from sweep_geometry import OVERLAP, SIDE_BODIES, Poser, drawn_parts, obstacles, sweeps

OUTPUT = hd1910.ROOT / "results" / "assembly_plan.json"
TOOL_RADIUS = 0.00175  # m (E)
TOOL_LENGTH = 0.05  # m (E)
START = 0.0002  # m: la caña empieza justo fuera de la cara de la cabeza
SEARCH_LIMIT = 20000  # estados de la búsqueda del orden, como mucho
INSERT_DISTANCE = 200.0  # mm: más que el robot; sale cuando queda fuera del otro grupo
INSERT_STEP = 2.0  # mm
FLEX = 0.001  # m (E): lo que se abre cada brazo de una U de PETG al pasar sobre la placa o la bocina
DIRECTIONS = {"de delante": (1, 0, 0), "de detrás": (-1, 0, 0), "de la izquierda": (0, 1, 0), "de la derecha": (0, -1, 0),
              "de arriba": (0, 0, 1), "de abajo": (0, 0, -1)}  # de dónde viene lo que se une
POSE_EVERY = 4  # de las posturas del recorrido, una de cada tantas
TUBE = "tubo del tronco"
INTERIOR = "interior del tronco"
RIGHT = " derecha"
JOINT_NAMES = {"hip_yaw": "cadera yaw", "hip_roll": "cadera roll", "hip_pitch": "cadera pitch", "knee": "rodilla",
               "ankle_pitch": "tobillo pitch", "ankle_roll": "tobillo roll", "shoulder_pitch": "hombro pitch",
               "shoulder_roll": "hombro roll", "neck_yaw": "cuello"}
SIDED_JOINTS = design.LEG_JOINTS + design.ARM_JOINTS


def servo_item(joint, right=False):
    return f"servo de {JOINT_NAMES[joint]}" + (RIGHT if right and joint in SIDED_JOINTS else "")


def item_of(name):
    """El elemento que se monta de una vez al que pertenece un sólido de `obstacles` o una pieza."""
    for joint in JOINT_NAMES:
        if name.startswith((f"left_{joint} ", f"{joint} ", f"bocina de {joint} ", f"salida de cable de {joint} ")):
            return servo_item(joint)
    if any(name == item.name for item in design.TORSO_CONTENTS):
        return INTERIOR
    return name


def solids():
    """Sólidos de todo el robot en la postura cero: (elemento, sólido de `sweep_geometry` con nombre único, sólido izquierdo del que
    es reflejo o None). Los del lado derecho son los izquierdos reflejados. La suela va con el pie: no se cuenta aparte."""
    found = []
    for solid in drawn_parts() + obstacles():
        name, body, horn, shape = solid
        if name.startswith("right_") or name == "suela":
            continue
        item = item_of(name)
        found.append((item, solid, None))
        if mirror_name(item) != item:
            found.append((mirror_name(item), (f"{name}{RIGHT}", body, horn, shape.mirror((0, 1, 0))), solid))
    return found


def hole_owner(point, direction):
    """(articulación, "caja" o "bocina") del servo en el que rosca un tornillo, o None (las tapas, al tubo)."""
    for servo in design.SERVOS:
        shaft, axis, long_end, across = parts.frame(servo.joint)
        if abs(np.dot(direction, axis)) < 0.99:
            continue
        relative = point - shaft
        along, u, w = np.dot(relative, axis), np.dot(relative, long_end), np.dot(relative, across)
        if abs(along) > 0.025:
            continue
        if np.hypot(u, w) < parts.HORN_HOLE_RADIUS + 0.0005:
            return servo.joint, "bocina"
        if -design.SERVO_SHORT_END - 0.001 < u < design.SERVO_LONG_END + 0.001 and abs(w) < design.SERVO_HALF_WIDTH + 0.001:
            return servo.joint, "caja"
    return None


def holes():
    """Tornillos de las piezas del lado izquierdo y del tronco (los de los servos del lado derecho del tronco, reflejados): (pieza, cuerpo,
    punto de la cara de la cabeza en m, dirección hacia fuera, unión). La unión es (pieza, elemento al que va)."""
    found, seen = [], set()
    for part in parts.PARTS:
        for item in part.primitives:
            countersunk = item.shape == "cilindro" and item.cut and item.end_radius > item.radius
            central = item.shape == "cilindro" and item.cut and item.radius == parts.CENTER_RELIEF
            if not (countersunk or central):
                continue
            start, end = np.array(item.start), np.array(item.end)
            direction = (end - start) / np.linalg.norm(end - start)
            mirrored = end * (1, -1, 1), direction * (1, -1, 1)
            if end[1] < -1e-6 and not part.per_side and (hole_owner(*mirrored) or ("",))[0] not in design.CENTERED:
                end, direction = mirrored  # el del servo del lado derecho es el reflejo de uno del izquierdo
            key = (part.name, tuple(np.round(end, 5)))
            if key in seen:
                continue
            seen.add(key)
            owner = hole_owner(end, direction)
            target = TUBE if owner is None else servo_item(owner[0])
            kind = "tapa" if owner is None else ("tornillo central de la bocina" if central else owner[1])
            found.append({"pieza": part.name, "cuerpo": part.body, "punto": end, "hacia": direction,
                          "union": (part.name, target), "tipo": kind})
    return found


def tool(hole):
    point, direction = hole["punto"], hole["hacia"]
    return parts.primitive_solid(parts.cylinder(point + direction * START, point + direction * TOOL_LENGTH, TOOL_RADIUS))


def overlaps(poser, hole_shape, hole_body, entry):
    """Si el sólido de `entry` se mete en el destornillador. Las posturas de `poser` son del lado izquierdo: con un sólido del lado
    derecho, se le aplican a él (reflejadas) y el lado izquierdo, con el tornillo, queda en cero."""
    _, solid, left = entry
    if left is None:
        return (hole_shape.transform(poser.transform(hole_body)) ^ poser.place(solid)).volume() > OVERLAP
    return (hole_shape ^ poser.place(left).mirror((0, 1, 0))).volume() > OVERLAP


def blockers(found, everything):
    """Para cada tornillo, los elementos que lo tapan en la postura cero y en todas las posturas probadas; y, para la comprobación
    final, en qué posturas lo tapa cada sólido."""
    poser = Poser()
    shapes = [tool(hole) for hole in found]
    at_zero = []
    for hole, shape in zip(found, shapes):
        at_zero.append({index for index, entry in enumerate(everything) if overlaps(poser, shape, hole["cuerpo"], entry)})
    poses = [angles for number, (_, _, angles) in enumerate(sweeps()) if number % POSE_EVERY == 0]
    free_somewhere = [set() for _ in found]
    pending = {(h, s) for h, blocked in enumerate(at_zero) for s in blocked}
    for number, angles in enumerate(poses):
        if not pending:
            break
        poser.pose(angles)
        for h, s in sorted(pending):
            if not overlaps(poser, shapes[h], found[h]["cuerpo"], everything[s]):
                free_somewhere[h].add(s)
                pending.discard((h, s))
        if number % 100 == 0:
            print(f"  postura {number} de {len(poses)}: quedan {len(pending)} choques por probar", file=sys.stderr)
    hard = [{everything[s][0] for s in blocked - free} for blocked, free in zip(at_zero, free_somewhere)]
    return hard, shapes, poses


class Assembly:
    """Qué elementos están unidos entre sí, con los dos lados."""

    def __init__(self, items):
        self.group = {item: frozenset([item]) for item in items}

    def join(self, first, second):
        merged = self.group[first] | self.group[second]
        for item in merged:
            self.group[item] = merged
        return merged


def mirror_name(item):
    if item.endswith(RIGHT):
        return item
    sided = item.startswith("servo de") and any(item == servo_item(joint) for joint in SIDED_JOINTS)
    return item + RIGHT if sided or item in {part.name for part in parts.PARTS if part.per_side} else item


def swap_side(item):
    if item.endswith(RIGHT):
        return item[:-len(RIGHT)]
    return mirror_name(item)


def box_corners(shape):
    corners = np.array(shape.bounding_box())
    return corners[:3], corners[3:]


class Insertion:
    """Si un grupo ya unido entra en el otro en línea recta: lo que se une se acerca desde INSERT_DISTANCE en una de las seis
    direcciones de los ejes sin meterse en el otro grupo. Los servos entran con sus bocinas puestas: no se quitan (decisión del dueño, 7
    de diciembre). Los cables se enchufan después: las salidas de cable no cuentan. Los brazos de una U se abren hasta FLEX al pasar."""

    def __init__(self, everything, horn_joins, u_joins):
        self.shapes = {}
        for item, solid, _ in everything:
            self.shapes.setdefault(item, []).append((solid[0], solid[3]))
        self.horn_joins, self.u_joins, self.cache = horn_joins, u_joins, {}

    def group_solid(self, group):
        pieces = [shape for item in group for name, shape in self.shapes.get(item, []) if not name.startswith("salida de cable")]
        return manifold3d.Manifold.batch_boolean(pieces, manifold3d.OpType.Add)

    def __call__(self, join, assembly):
        fixed, moving = assembly.group[join[0]], assembly.group[join[1]]
        key = (join, fixed, moving)
        if key not in self.cache:
            self.cache[key] = self.direction(join, self.group_solid(fixed), self.group_solid(moving))
        return self.cache[key]

    def direction(self, join, fixed, moving):
        """Por dónde entra, o None: en línea recta desde una dirección, o en dos tramos (llega por una y entra por otra, como un servo
        que entra en el tronco por la boca de atrás y después se apoya en la pared)."""
        low, high = box_corners(fixed)

        def straight(start, step):
            """Desde `start` (mm), si sale libre por `step` hasta quedar fuera del otro grupo: True; si no, lo recorrido antes de
            tocar."""
            for distance in np.arange(INSERT_STEP, INSERT_DISTANCE + INSERT_STEP / 2, INSERT_STEP):
                offset = np.array(start) + np.array(step) * distance
                moved = moving.translate(tuple(offset))
                m_low, m_high = box_corners(moved)
                if np.any(m_low > high) or np.any(m_high < low):
                    return True
                overlap = moved ^ fixed
                if overlap.volume() > OVERLAP and not self.flexes(join, overlap):
                    return distance - INSERT_STEP
            return INSERT_DISTANCE

        reach = {}
        for label, step in DIRECTIONS.items():
            reach[label] = straight((0, 0, 0), step)
            if reach[label] is True:
                return label
        for last, step in DIRECTIONS.items():  # el último tramo, desde la posición final
            for distance in np.arange(INSERT_STEP, reach[last] + INSERT_STEP / 2, INSERT_STEP):
                start = np.array(step) * distance
                for first, other in DIRECTIONS.items():
                    if first != last and np.dot(other, step) == 0 and straight(start, other) is True:
                        return f"{first}, y {last.removeprefix('de ').removeprefix('la ')} los últimos {distance:.0f} mm"
        return None

    def flexes(self, join, overlap):
        if join not in self.u_joins:
            return False
        axis = self.u_joins[join]
        return all(np.subtract(*box_corners(piece)[::-1])[axis] <= FLEX * 1e3 for piece in overlap.decompose())


def plan(joins, hard_by_join, items, insertion):
    """Orden de las uniones de los dos lados y del tronco en el que ningún tornillo está tapado por lo ya unido y cada grupo entra en
    el otro. Las del lado derecho son las izquierdas reflejadas, con lo que las tapa reflejado. Búsqueda en profundidad con memoria de
    los estados sin salida: lo unido solo crece, así que una unión imposible no vuelve a ser posible."""
    every, hard = list(joins), dict(hard_by_join)
    for join in joins:
        mirror = tuple(map(swap_side, join))
        if mirror != join:
            every.append(mirror)
            hard[mirror] = [{swap_side(item) for item in blocked} for blocked in hard_by_join[join]]
    dead, deepest, visited = set(), [[]], [0]

    def screwable(assembly, join):
        group = assembly.group[join[0]] | assembly.group[join[1]]
        return not any(items & group for items in hard[join])

    def built(order):
        assembly = Assembly(items)
        for first, second in order:
            assembly.join(first, second)
        return assembly

    def search(done, order):
        if len(done) == len(every):
            return order
        if done in dead:
            return None
        if len(order) > len(deepest[0]):
            deepest[0] = list(order)
        visited[0] += 1
        if visited[0] > SEARCH_LIMIT:
            return None
        assembly = built(order)
        pending = [join for join in every if join not in done]
        ready = [join for join in pending if screwable(assembly, join)]
        if len(ready) < len(pending):  # unos tornillos tapados ya no se destapan
            dead.add(done)
            return None

        def harm(join):  # cuántas uniones pendientes quedarían con tornillos tapados
            after = built(order + [join])
            return sum(not screwable(after, other) for other in pending if other != join)

        def horn_first(join):  # mejor meter el servo en su sitio antes de ponerle la pieza de las bocinas
            return any(other[1] == join[1] and other != join for other in pending) and insertion.horn_joins.get(join[1]) == join

        if any(insertion(join, assembly) is None for join in ready):  # tampoco vuelve a entrar lo que ya no entra
            dead.add(done)
            return None
        for join in sorted(ready, key=lambda join: (harm(join), horn_first(join))):
            print(f"  {len(order) + 1}. {join[0]} → {join[1]}", file=sys.stderr)
            result = search(done | {join}, order + [join])
            if result is not None:
                return result
        dead.add(done)
        return None

    return search(frozenset(), []) or None, hard, deepest[0], every, built


def opposite(direction):
    """La misma entrada vista desde el otro grupo: cada dirección, al revés."""
    swaps = {"delante": "detrás", "detrás": "delante", "izquierda": "derecha", "derecha": "izquierda", "arriba": "abajo", "abajo": "arriba"}
    return " ".join(swaps.get(word.rstrip(","), word.rstrip(",")) + ("," if word.endswith(",") else "") for word in direction.split())


def built_before(order, count, items):
    assembly = Assembly(items)
    for first, second in order[:count]:
        assembly.join(first, second)
    return assembly


def clear_somewhere(poser, poses, shape, hole, entries):
    """Si hay una postura en la que ningún sólido de `entries` tapa el tornillo: el lado izquierdo girado y el derecho en cero, o al
    revés."""
    for angles in [{}] + poses:
        poser.pose(angles)
        if not any(overlaps(poser, shape, hole["cuerpo"], (item, solid, None)) for item, solid, left in entries if left is None) and \
                not any((shape ^ solid[3]).volume() > OVERLAP for item, solid, left in entries if left is not None):
            return angles
        if not any((shape ^ solid[3]).volume() > OVERLAP for item, solid, left in entries if left is None) and \
                not any(overlaps(poser, shape, hole["cuerpo"], entry) for entry in entries if entry[2] is not None):
            return angles
    return None


def main():
    everything = solids()
    items = sorted({entry[0] for entry in everything} | {mirror_name(entry[0]) for entry in everything})
    found = holes()
    print(f"{len(found)} tornillos del lado izquierdo y el tronco; buscando qué los tapa…")
    hard, shapes, poses = blockers(found, everything)
    joins = sorted({hole["union"] for hole in found})
    impossible, stuck = [], set()
    for h, hole in enumerate(found):
        if hard[h] & {hole["union"][0], hole["union"][1]}:
            stuck.add(h)
            impossible.append({"pieza": hole["pieza"], "tipo": hole["tipo"], "va_a": hole["union"][1],
                               "cabeza_mm": [round(v * 1e3, 1) for v in hole["punto"]], "hacia": [round(v, 2) for v in hole["hacia"]],
                               "lo_tapa": sorted(hard[h])})
            print(f"Sin orden posible: {hole['pieza']} → {hole['union'][1]} ({hole['tipo']}), cabeza en "
                  f"{impossible[-1]['cabeza_mm']} mm, tapado por {sorted(hard[h])}")
    # el orden se busca sin los tornillos que no tienen ninguno: hay que cambiar su pieza
    hard_by_join = {join: [hard[h] for h, hole in enumerate(found) if hole["union"] == join and h not in stuck] for join in joins}
    horn_joins, u_joins = {}, {}
    for join in joins:
        screws = [hole for hole in found if hole["union"] == join and hole["tipo"] == "bocina"]
        if screws:
            horn_joins[join[1]] = join
            horn_joins[swap_side(join[1])] = tuple(map(swap_side, join))
            directions = {tuple(np.round(hole["hacia"], 3)) for hole in screws}
            if len(directions) == 2:  # brazos a los dos lados: una U
                axis = int(np.argmax(np.abs(screws[0]["hacia"])))
                u_joins[join] = u_joins[tuple(map(swap_side, join))] = axis
    insertion = Insertion(everything, horn_joins, u_joins)
    order, hard_all, deepest, every, built = plan(joins, hard_by_join, items, insertion)
    report = {"criterio": {"destornillador_diametro_mm": TOOL_RADIUS * 2e3, "destornillador_largo_mm": TOOL_LENGTH * 1e3,
                           "posturas": f"cero y una de cada {POSE_EVERY} del recorrido"},
              "tornillos": len(found), "uniones": len(joins), "sin_orden_posible": impossible,
              "orden": None, "cumple": False}
    if order is None:
        print("No hay orden de montaje. Lo más lejos que llega:")
        for number, join in enumerate(deepest, 1):
            print(f"  {number}. {join[0]} → {join[1]}")
        assembly, done = built(deepest), frozenset(deepest)
        stuck_joins = []
        for join in every:
            if join in done:
                continue
            group = assembly.group[join[0]] | assembly.group[join[1]]
            covering = sorted(set().union(*[items & group for items in hard_all[join]])) if hard_all[join] else []
            enters = insertion(join, assembly)
            stuck_joins.append({"pieza": join[0], "a": join[1], "tornillos_tapados_por": covering, "entra": enters})
            print(f"  pendiente: {join[0]} → {join[1]}: tornillos tapados por {covering}; entra: {enters}")
        report["atasco"] = {"orden_hasta_ahi": [list(join) for join in deepest], "pendientes": stuck_joins}
    else:
        report["orden"] = []
        for join in order:
            left = tuple(map(swap_side, join)) if join[0].endswith(RIGHT) or join[1].endswith(RIGHT) else join
            kinds = {}
            for hole in found:
                if hole["union"] == left:
                    kinds[hole["tipo"]] = kinds.get(hole["tipo"], 0) + 1
            blocked_later = sorted(set().union(*hard_all[join])) if hard_all[join] else []
            before = built_before(order, len(report["orden"]), items)
            entra = insertion(join, before)
            # se describe moviendo el grupo pequeño, como se monta a mano; la dirección es la de ese grupo respecto al otro
            fixed, moving = before.group[join[0]], before.group[join[1]]
            if len(moving) > len(fixed):
                fixed, moving, entra = moving, fixed, opposite(entra)
            report["orden"].append({"pieza": join[0], "a": join[1], "tornillos": kinds, "se_mueve": sorted(moving), "llega": entra,
                                    "antes_de_unir": blocked_later})
            print(f"{len(report['orden']):2d}. {join[0]} → {join[1]}: {kinds}" + (f"; antes de unir {blocked_later}" if blocked_later else ""))
        poser, assembly, failed = Poser(), Assembly(items), []
        for join in order:
            group = assembly.join(*join)
            right = join[0].endswith(RIGHT) or join[1].endswith(RIGHT)
            left_join = tuple(map(swap_side, join)) if right else join
            group = {swap_side(item) for item in group} if right else group
            entries = [entry for entry in everything if entry[0] in group]
            for h, hole in enumerate(found):
                if hole["union"] == left_join and h not in stuck and clear_somewhere(poser, poses, shapes[h], hole, entries) is None:
                    failed.append(f"{join[0]} → {join[1]}, cabeza en {[round(v * 1e3, 1) for v in hole['punto']]} mm")
                    print(f"Tapado con todo lo unido a la vez: {failed[-1]}")
        report["tapados_con_todo_lo_unido"] = failed
        report["cumple"] = not impossible and not failed
    OUTPUT.write_text(json.dumps(report, ensure_ascii=False, indent=1) + "\n", encoding="utf-8")
    print(f"{'Cumple' if report['cumple'] else 'NO cumple'}: {len(impossible)} tornillos sin orden posible. "
          f"Guardado en {OUTPUT.relative_to(hd1910.ROOT)}")
    if not report["cumple"]:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
