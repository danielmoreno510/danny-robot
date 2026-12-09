"""
Danny - Dibuja en un documento nuevo la colocación de servos de la arquitectura: una caja por servo, soporte y pieza, en la postura cero.

Lee results/servo_layout.json, que escribe analysis/check_servo_layout.py. Un componente por cuerpo del modelo (tronco, muslo...). Son
envolventes para ver la disposición, no las piezas finales. No toca otros documentos abiertos.
"""

import json
import os

import adsk.core
import adsk.fusion

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.realpath(__file__)))))
LAYOUT = os.path.join(ROOT, "results", "servo_layout.json")
CM = 100.0  # la API trabaja en cm
def build(app):
    layout = json.loads(open(LAYOUT, encoding="utf-8").read())
    document = app.documents.add(adsk.core.DocumentTypes.FusionDesignDocumentType)
    document.name = "Danny - colocación de servos"
    design = adsk.fusion.Design.cast(app.activeProduct)
    design.designType = adsk.fusion.DesignTypes.DirectDesignType
    root = design.rootComponent
    temporary = adsk.fusion.TemporaryBRepManager.get()
    components, count = {}, 0
    for box in layout["cajas"]:
        body_name = box["cuerpo"]
        if body_name not in components:
            occurrence = root.occurrences.addNewComponent(adsk.core.Matrix3D.create())
            occurrence.component.name = body_name
            components[body_name] = occurrence.component
        center = adsk.core.Point3D.create(*[value * CM for value in box["centro_m"]])
        length, width, height = (2 * value * CM for value in box["medias_m"])
        oriented = adsk.core.OrientedBoundingBox3D.create(center, adsk.core.Vector3D.create(1, 0, 0), adsk.core.Vector3D.create(0, 1, 0),
                                                          length, width, height)
        body = components[body_name].bRepBodies.add(temporary.createBox(oriented))
        body.name = box["nombre"]
        count += 1
    viewport = app.activeViewport
    camera = viewport.camera
    camera.eye = adsk.core.Point3D.create(60, -45, 25)
    camera.target = adsk.core.Point3D.create(0, 0, 15)
    camera.upVector = adsk.core.Vector3D.create(0, 0, 1)
    camera.isFitView = True
    viewport.camera = camera
    return {"documento": document.name, "cajas": count, "componentes": len(components), "altura_mm": layout["altura_mm"],
            "cumple": layout["cumple"]}
