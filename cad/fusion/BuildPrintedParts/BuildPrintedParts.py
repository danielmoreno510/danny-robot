"""
Danny - Dibuja en un documento nuevo las piezas impresas, en su sitio del robot en la postura cero, con las cajas de los servos al lado.

Lee results/printed_parts.json, que escribe analysis/check_printed_parts.py con las primitivas de analysis/printed_parts.py: cada pieza es
la suma de sus cajas y cilindros menos los que llevan «resta». Un componente por pieza y lado; las del tronco, que ya llevan los dos lados, una sola vez. Devuelve el volumen de cada pieza para
compararlo con el que calcula Python. No toca otros documentos abiertos.
"""

import json
import os

import adsk.core
import adsk.fusion

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.realpath(__file__)))))
PARTS = os.path.join(ROOT, "results", "printed_parts.json")
LAYOUT = os.path.join(ROOT, "results", "servo_layout.json")
CM = 100.0  # la API trabaja en cm
SIDES = (("izquierda", 1), ("derecha", -1))


def point(values, sign):
    return adsk.core.Point3D.create(values[0] * CM, sign * values[1] * CM, values[2] * CM)


def primitive_body(temporary, primitive, sign):
    start, end = primitive["desde_m"], primitive["hasta_m"]
    if primitive["forma"] == "caja":
        low = [min(a, b) for a, b in zip(start, end)]
        high = [max(a, b) for a, b in zip(start, end)]
        center = point([(a + b) / 2 for a, b in zip(low, high)], sign)
        size = [(b - a) * CM for a, b in zip(low, high)]
        box = adsk.core.OrientedBoundingBox3D.create(center, adsk.core.Vector3D.create(1, 0, 0), adsk.core.Vector3D.create(0, 1, 0),
                                                    *size)
        return temporary.createBox(box)
    return temporary.createCylinderOrCone(point(start, sign), primitive["radio_m"] * CM, point(end, sign),
                                          primitive["radio_final_m"] * CM)


def part_body(temporary, primitives, sign):
    added = [primitive_body(temporary, p, sign) for p in primitives if not p["resta"]]
    body = added[0]
    for tool in added[1:]:
        temporary.booleanOperation(body, tool, adsk.fusion.BooleanTypes.UnionBooleanType)
    for p in primitives:
        if p["resta"]:
            temporary.booleanOperation(body, primitive_body(temporary, p, sign), adsk.fusion.BooleanTypes.DifferenceBooleanType)
    return body


def build(app):
    report = json.loads(open(PARTS, encoding="utf-8").read())
    layout = json.loads(open(LAYOUT, encoding="utf-8").read())
    document = app.documents.add(adsk.core.DocumentTypes.FusionDesignDocumentType)
    document.name = "Danny - piezas impresas"
    design = adsk.fusion.Design.cast(app.activeProduct)
    design.designType = adsk.fusion.DesignTypes.DirectDesignType
    root = design.rootComponent
    temporary = adsk.fusion.TemporaryBRepManager.get()
    volumes = {}
    for part in report["piezas"]:
        for side, sign in SIDES if part["por_lado"] else (("", 1),):
            name = f"{part['nombre']} {side}".strip()
            occurrence = root.occurrences.addNewComponent(adsk.core.Matrix3D.create())
            occurrence.component.name = name
            body = occurrence.component.bRepBodies.add(part_body(temporary, part["primitivas"], sign))
            body.name = part["nombre"]
            volumes[name] = {"fusion_mm3": round(body.volume * 1e3, 1), "python_mm3": part["volumen_mm3"]}
    servos = root.occurrences.addNewComponent(adsk.core.Matrix3D.create()).component
    servos.name = "cajas de servo (referencia)"
    for box in layout["cajas"]:
        if not box["nombre"].endswith(" caja"):
            continue
        center = adsk.core.Point3D.create(*[value * CM for value in box["centro_m"]])
        size = [2 * value * CM for value in box["medias_m"]]
        oriented = adsk.core.OrientedBoundingBox3D.create(center, adsk.core.Vector3D.create(1, 0, 0), adsk.core.Vector3D.create(0, 1, 0),
                                                          *size)
        servos.bRepBodies.add(temporary.createBox(oriented)).name = box["nombre"]
    viewport = app.activeViewport
    camera = viewport.camera
    camera.eye = adsk.core.Point3D.create(40, -35, 12)
    camera.target = adsk.core.Point3D.create(0, 0, 6)
    camera.upVector = adsk.core.Vector3D.create(0, 0, 1)
    camera.isFitView = True
    viewport.camera = camera
    return {"documento": document.name, "volumenes": volumes, "cumple_comprobacion": report["cumple"]}
