"""
Elige cómo apoyar cada pieza impresa en la cama: de las seis caras de su caja (cada pieza está dibujada con las caras alineadas con los
ejes), la que deja menos superficie que necesita soporte. Escribe `results/print_orientation.json`.

Criterios, fijados el 7 de diciembre antes de calcular:
- Necesita soporte una cara que mira hacia abajo a más de 45° de la vertical (voladizo) y no está sobre la cama. Se mide su área
  proyectada en la cama, en mm².
- Solo valen las que apoyan en la cama 100 mm² o más, y 4 mm² o más por cada mm de alto (E: menos se despega, más en una pieza alta).
  Era 150 mm² para todas; se cambió el 8 de diciembre porque el muslo, sin las tiras junto a la ranura, apoya 108 mm² por detrás, con
  20 mm de alto, y de lado pide tres veces más soporte. El laminador añade un borde de adherencia.
- De esas, la de menos área de soporte; si dos se quedan a 1 mm² o menos, la de más apoyo.
- El pie va siempre con la suela abajo: la suela de TPU se imprime con él, debajo (multimaterial).
Lo que no comprueba: puentes cortos (los techos de los agujeros de los tornillos cuentan como voladizo aunque se imprimen sin soporte),
alabeo, ni la resistencia según la dirección de las capas.

    .venv/bin/python analysis/choose_print_orientation.py
"""

import json

import numpy as np

import hd1910
import printed_parts as parts

OUTPUT = hd1910.ROOT / "results" / "print_orientation.json"
OVERHANG = np.cos(np.radians(45))
ON_BED = 0.05  # mm: lo que está a esta altura o menos de la cama, apoya
TIE = 1.0  # mm²
MIN_BED = 100.0  # mm² (E)
BED_PER_HEIGHT = 4.0  # mm² por mm de alto (E)
DOWN = {"−z": (0, 0, -1), "+z": (0, 0, 1), "−x": (-1, 0, 0), "+x": (1, 0, 0), "−y": (0, -1, 0), "+y": (0, 1, 0)}
NAMES = {"−z": "abajo", "+z": "arriba", "−x": "detrás", "+x": "delante", "−y": "derecha", "+y": "izquierda"}
FIXED = {"pie": "−z"}  # la suela, debajo


def triangles(part):
    mesh = parts.part_solid(part).to_mesh()
    vertices = np.asarray(mesh.vert_properties)[:, :3]
    return vertices[np.asarray(mesh.tri_verts)]


def score(corners, down):
    """Área de soporte y área sobre la cama (mm²) con la cara `down` de la pieza sobre la cama."""
    down = np.asarray(down, dtype=float)
    height = -corners @ down  # altura sobre la cama, salvo una constante
    height -= height.min()
    normals = np.cross(corners[:, 1] - corners[:, 0], corners[:, 2] - corners[:, 0]) / 2  # área × normal
    areas = np.linalg.norm(normals, axis=1)
    facing = (normals @ down) / np.maximum(areas, 1e-12)  # coseno entre la normal y la vertical hacia abajo
    on_bed = height.max(axis=1) <= ON_BED
    projected = areas * np.abs(facing)
    support = projected[(facing > OVERHANG) & ~on_bed].sum()
    bed = projected[(facing > OVERHANG) & on_bed].sum()
    return float(support), float(bed), float(height.max())


def main():
    report = {"criterio": {"voladizo_grados": 45, "apoyo_minimo_mm2": MIN_BED, "apoyo_por_mm_de_alto_mm2": BED_PER_HEIGHT,
                           "empate_mm2": TIE}, "piezas": {}}
    for part in parts.PARTS:
        if part.name == "suela":
            continue
        corners = triangles(part)
        options = {label: score(corners, down) for label, down in DOWN.items()}
        if part.name in FIXED:
            best = FIXED[part.name]
        else:
            stable = {label: option for label, option in options.items() if option[1] >= max(MIN_BED, BED_PER_HEIGHT * option[2])}
            least = min(support for support, _, _ in stable.values())
            best = max((label for label, (support, _, _) in stable.items() if support <= least + TIE), key=lambda label: options[label][1])
        support, bed, height = options[best]
        report["piezas"][part.name] = {
            "cara_sobre_la_cama": f"{best} ({NAMES[best]}, en la postura del robot)", "soporte_mm2": round(support), "apoyo_mm2": round(bed),
            "alto_mm": round(height, 1), "por_lado": part.per_side,
            "opciones": {label: {"soporte_mm2": round(s), "apoyo_mm2": round(b)} for label, (s, b, _) in options.items()}}
        print(f"{part.name:28s} cara {best} ({NAMES[best]:9s}) sobre la cama: soporte {support:6.0f} mm², apoyo {bed:6.0f} mm², "
              f"alto {height:.1f} mm")
    OUTPUT.write_text(json.dumps(report, indent=1, ensure_ascii=False) + "\n", encoding="utf-8")
    print(f"Guardado en {OUTPUT.relative_to(hd1910.ROOT)}")


if __name__ == "__main__":
    main()
