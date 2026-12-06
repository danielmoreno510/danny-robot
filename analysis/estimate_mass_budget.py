"""
Presupuesto de masa y de energía de la arquitectura (`robot_design.py`).

Suma la masa de cada pieza por grupos y la compara con el objetivo de 0,8 kg y el límite de 0,9 kg. Con la potencia de los servos al
caminar adelante (`results/walking_loads.json`, de estimate_walking_loads.py), comprueba que la batería da 20 minutos (R1). Todo lo
que no sea masa de servo es estimado (E).

    .venv/bin/python analysis/estimate_mass_budget.py
"""

import json

import hd1910
import robot_design as design

TARGET_G, LIMIT_G = 800.0, 900.0
AUTONOMY_MIN = 20.0
SERVO_MARGIN = 1.5  # E: la política, los impactos y el driver gastan más que la marcha generada
COMPUTER_W = 6.0  # E: Orange Pi Zero 3W con cámara y NPU en marcha; unos 7 W de pico según reseñas
AUDIO_AND_SENSORS_W = 1.0  # E
REGULATOR_EFFICIENCY = 0.9  # E: regulador de 5 V
USABLE_FRACTION = 0.8  # E: no descargar la LiPo por debajo del 20 %
WALKING_LOADS = hd1910.ROOT / "results" / "walking_loads.json"
OUTPUT = hd1910.ROOT / "results" / "mass_budget.json"


def main():
    groups = {"batería": design.BATTERY_G, "servos": design.servo_count() * design.SERVO_G}
    parts = [{"pieza": "servo HD-1910 con cable", "unidades": design.servo_count(), "g": groups["servos"], "fuente": "V"}]
    for part in design.PARTS:
        count = 2 if part.per_side else 1
        grams = part.grams * count
        groups[part.group] = groups.get(part.group, 0.0) + grams
        parts.append({"pieza": part.name, "unidades": count, "g": grams, "fuente": part.source})
    total = design.total_grams()
    walking = json.loads(WALKING_LOADS.read_text(encoding="utf-8"))
    if walking["masa_g"] != total:
        raise SystemExit("walking_loads.json es de otra masa: ejecuta antes estimate_walking_loads.py")
    servo_w = walking["ordenes"]["adelante"]["masa x1.0"]["potencia_servos_W_7.4V"]
    total_w = servo_w * SERVO_MARGIN + (COMPUTER_W + AUDIO_AND_SENSORS_W) / REGULATOR_EFFICIENCY
    needed_wh = total_w * AUTONOMY_MIN / 60 / USABLE_FRACTION
    autonomy = design.BATTERY_WH * USABLE_FRACTION / total_w * 60
    report = {
        "masa_total_g": total, "objetivo_g": TARGET_G, "limite_g": LIMIT_G,
        "grupos_g": {name: round(grams, 1) for name, grams in groups.items()}, "piezas": parts,
        "energia": {"servos_marcha_W": servo_w, "margen_servos": SERVO_MARGIN, "ordenador_W": COMPUTER_W,
                    "audio_y_sensores_W": AUDIO_AND_SENSORS_W, "total_W": round(total_w, 2),
                    "necesaria_Wh": round(needed_wh, 2), "bateria_Wh": design.BATTERY_WH, "autonomia_min": round(autonomy, 1)},
        "cumple_masa": total <= LIMIT_G, "cumple_objetivo_masa": total <= TARGET_G, "cumple_R1": autonomy >= AUTONOMY_MIN,
    }
    OUTPUT.write_text(json.dumps(report, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    for name, grams in sorted(groups.items(), key=lambda item: -item[1]):
        print(f"{name:32s} {grams:6.0f} g")
    print(f"{'total':32s} {total:6.0f} g  (objetivo {TARGET_G:.0f}, límite {LIMIT_G:.0f})")
    print(f"Potencia {total_w:.1f} W (E): la batería de {design.BATTERY_WH} Wh da {autonomy:.0f} min; R1 pide {AUTONOMY_MIN:.0f}")
    print(f"Guardado en {OUTPUT.relative_to(hd1910.ROOT)}")


if __name__ == "__main__":
    main()
