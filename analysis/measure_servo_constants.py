"""
Mide dos constantes del HD-1910 sin pasar por ningún modelo: la ganancia real del firmware (cuánto PWM aplica por radián
de error de posición) y la resistencia del motor.

El registro de carga (`present_load`) es el PWM que aplica el servo, en 0,1 %. Su cociente con el error (objetivo - posición) es la
ganancia del firmware sin pasar por ningún modelo. Se mide en tres sitios, con cargas de 0,02 a 0,51 N·m:
- las grabaciones de 97 g del banco del servo (results/bench_bam/<label>/raw/), con el servo moviéndose;
- las pruebas de calor de los servos A y B (results/bench_servo_<A|B>_heat.json), quietos con 0,51 N·m;
- las pausas de una pierna sujeta en el banco (`--leg-trace`, por defecto results/bench_left_leg_move.json), cada articulación quieta.
Solo cuentan las muestras con más de `servo_records.MIN_ERROR_RAD` de error.

El modelo BAM del entrenamiento hace PWM = firmware_kp · error_gain · error_gain_ratio · error. Medido el 3 de diciembre de 2026: el
servo aplica unos 5,2 por radián en los tres sitios, que es lo que da el firmware Feetech con P = 32 (PWM en milésimas = P/4 por
cuenta de error: 8 · 4096 / 2π / 1000 = 5,2), y el modelo de xgoduck hacía 7,0 (`error_gain_ratio` = 1,32).

**Resistencia:** con el servo quieto no hay fuerza contraelectromotriz y la corriente (`current`, en mA: con esa unidad las dos
medidas coinciden) es PWM · tensión / R más un consumo fijo de la electrónica. Se ajusta una recta en las muestras quietas
(|velocidad| < STILL_RAD_S) de las grabaciones de 97 g; como comprobación, la primera muestra de cada prueba de calor (servo frío),
quitando ese consumo fijo. Medido el 3 de diciembre de 2026: 6,0 Ω en las dos, frente a 4,9 Ω del modelo de xgoduck. Con el servo
caliente la corriente baja (de 0,80 a 0,55 A en la prueba de calor, con el mismo PWM): la resistencia sube con la temperatura, y
el modelo no lo tiene en cuenta.
Escribe results/servo_constants.json, que usa `fit_servo_model.py`.

Uso: .venv/bin/python analysis/measure_servo_constants.py
"""

import argparse
import json
import math
import pathlib

import numpy as np

import hd1910
import servo_records

HEAT_TESTS = ("A", "B")
LEG_TRACE = hd1910.ROOT / "results" / "bench_left_leg_move.json"
REPORT = hd1910.ROOT / "results" / "servo_constants.json"
STILL_RAD_S = 0.05
XGODUCK = json.loads((hd1910.ROOT / "analysis" / "xgoduck_1910_m6_parameters.json").read_text())
FIRMWARE_DUTY_PER_COUNT = 32 / 4 / 1000  # el firmware Feetech: PWM (0-1000) = P · error en cuentas / 4


def recordings(label):
    rows = {}
    for path in servo_records.raw_recordings(label):
        log = json.loads(open(path).read())
        on = [e for e in log["entries"] if e["torque_enable"]]
        gain, samples = servo_records.duty_per_radian([e["goal_position"] - e["position"] for e in on], [e["load"] for e in on])
        rows[path.rsplit("/", 1)[-1]] = {"duty_per_rad": round(gain, 3), "samples": samples}
    return rows


def resistance(label):
    """R en ohmios y consumo fijo en mA, con las muestras quietas de las grabaciones de 97 g."""
    volts, current = [], []
    for path in servo_records.raw_recordings(label):
        for e in json.loads(open(path).read())["entries"]:
            if e["torque_enable"] and abs(e["speed"]) < STILL_RAD_S:
                volts.append(abs(e["load"]) / 1000 * e["input_volts"])
                current.append(e["current"])
    slope, idle = np.polyfit(volts, current, 1)
    return 1000 / slope, idle, len(volts), max(volts)


def heat_tests(idle_ma):
    rows = {}
    for label in HEAT_TESTS:
        run = json.loads((hd1910.ROOT / "results" / f"bench_servo_{label}_heat.json").read_text())
        trace = run["trace"]
        gain, samples = servo_records.duty_per_radian([math.radians(s["sag_deg"]) for s in trace], [s["load"] for s in trace])
        cold = trace[0]
        rows[label] = {"duty_per_rad": round(gain, 3), "samples": samples,
                       "sag_deg": round(float(np.median([s["sag_deg"] for s in trace])), 2),
                       "cold_resistance_ohm": round(cold["load"] / 1000 * cold["voltage_v"] / ((cold["current"] - idle_ma) / 1000), 2),
                       "current_ma": [cold["current"], trace[-1]["current"]], "temperature_c": [cold["temperature_c"], trace[-1]["temperature_c"]]}
    return rows


def leg_holds(path):
    trace = json.loads(path.read_text())["trace"]
    joints = [k for k in trace[0] if isinstance(trace[0][k], dict)]
    rows = {}
    for joint in joints:
        held = [s[joint] for s in trace if s["phase"].startswith("sujetar")]
        gain, samples = servo_records.duty_per_radian([math.radians(h["target_deg"] - h["angle_deg"]) for h in held],
                                                      [h["present_load"] for h in held])
        if gain is not None:
            rows[joint] = {"duty_per_rad": round(gain, 3), "samples": samples}
    return rows


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--label", default="A", help="servo de las grabaciones de 97 g")
    parser.add_argument("--leg-trace", type=pathlib.Path, default=LEG_TRACE)
    args = parser.parse_args()
    ohm, idle, still, top = resistance(args.label)
    sources = {"recordings_97g": recordings(args.label), "heat_tests": heat_tests(idle), "leg_holds": leg_holds(args.leg_trace)}
    values = [row["duty_per_rad"] for group in sources.values() for row in group.values()]
    measured = float(np.median(values))
    model = servo_records.model_duty_per_radian(XGODUCK)
    report = {
        "date": "medido con las grabaciones del 14 de noviembre y del 3 de diciembre de 2026",
        "duty_per_rad": round(measured, 3), "spread": [round(min(values), 3), round(max(values), 3)],
        "firmware_duty_per_rad": round(FIRMWARE_DUTY_PER_COUNT * 4096 / (2 * math.pi), 3),
        "xgoduck_duty_per_rad": round(model, 3),
        "resistance_ohm": round(ohm, 2), "idle_current_ma": round(idle, 1), "resistance_samples": still,
        "resistance_max_volts": round(top, 2), "xgoduck_resistance_ohm": XGODUCK["R"], "leg_trace": args.leg_trace.name, "sources": sources,
        "note": "PWM por radián de error: registro de carga (0,1 % del PWM) entre el error, mediana de las muestras con más de "
                f"{servo_records.MIN_ERROR_RAD} rad de error",
    }
    REPORT.write_text(json.dumps(report, indent=2, ensure_ascii=False) + "\n")
    for name, group in sources.items():
        print(f"{name}: " + ", ".join(f"{k} {v['duty_per_rad']}" for k, v in group.items()))
    print(f"Medido: {measured:.2f} por radián ({min(values):.2f}-{max(values):.2f}); firmware con P = 32: "
          f"{report['firmware_duty_per_rad']}; xgoduck: {model:.2f}")
    print(f"Resistencia: {ohm:.2f} Ω con {still} muestras quietas (consumo fijo {idle:.0f} mA); prueba de calor en frío: "
          + ", ".join(f"{k} {v['cold_resistance_ohm']} Ω" for k, v in sources["heat_tests"].items())
          + f"; xgoduck: {XGODUCK['R']:.2f} Ω")
    print(f"Escrito {REPORT}")


if __name__ == "__main__":
    main()
