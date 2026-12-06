"""
Comprueba si un modelo BAM del servo reproduce el banco.

Para cada grabación de results/bench_bam/<label>/raw/ (grabadas en el banco con 97 g), la remuestrea a DT_S como `bam.process`,
simula el péndulo con el modelo siguiendo los mismos objetivos y el mismo par activo, y mide el error medio absoluto (MAE) de la
posición, como `bam.fit`. Compara tres modelos:
- `analysis/hd1910_bam_parameters.json`, el que usa el entrenamiento (de `fit_servo_model.py` desde el de xgoduck);
- `analysis/xgoduck_1910_m6_parameters.json`, el de xgoduck_rl (`1910_m6`) sin tocar, que se usó hasta el 3 de diciembre;
- `feetech_sts3215_7_4V` m6 de BAM (Rhoban), identificado con un STS3215.
Como referencia trivial, el error de suponer que el servo está siempre en el objetivo (solo con el par activo).

**Ganancia:** todas las grabaciones se simulan con kp = 32. El servo, en modo 4, se movió igual con P = 4, 8, 16 y 32 (medido el 14 de
noviembre), así que la ganancia que usa es la de fábrica; las etiquetas de kp de los archivos son las que se escribieron, no las que
aplicó.

Criterio para dar por bueno un modelo para el entrenamiento, fijado el 14 de noviembre después de ver las grabaciones de 97 g y
**antes** de grabar con una carga mayor: con cada carga grabada,
1. MAE medio de todas sus grabaciones de como mucho MAX_MEAN_MAE_DEG;
2. ninguna grabación por encima de MAX_LOG_MAE_DEG;
3. mejor que la referencia trivial en cada grabación.
Los umbrales salen de lo visto con 97 g (0,22° de media y 0,49° como máximo con el modelo de xgoduck, frente a 0,6-2,9° de la
referencia): un modelo que sirva no debería empeorar más del doble con más carga.

Añadido el 3 de diciembre de 2026, antes de reajustar el modelo, porque con carga quieta el de xgoduck cedía demasiado poco (5,4°
frente a 7,6-7,9° en la prueba de calor):
4. su ganancia del firmware (PWM por radián de error) a MAX_GAIN_ERROR de la medida (results/servo_constants.json);
5. sosteniendo la carga de las pruebas de calor de los servos A y B (0,51 N·m, `servo_records.pendulum_sag`, con `hd1910.Servos` en
   MuJoCo, como el robot, y la tensión que leyó cada servo), cede lo mismo que el real (mediana de la sujeción) a MAX_SAG_ERROR_DEG.

Escribe results/servo_model_check.json.

Uso: .venv/bin/python analysis/evaluate_servo_model.py --label A
"""

import argparse
import json
import os
import tempfile
from collections import defaultdict

import numpy as np
from bam import simulate
from bam.logs import Logs
from bam.model import load_model, load_model_from_dict

import hd1910
import servo_records

MAX_MEAN_MAE_DEG = 0.5
MAX_LOG_MAE_DEG = 1.0
MAX_GAIN_ERROR = 0.05
MAX_SAG_ERROR_DEG = 1.0
XGODUCK = hd1910.ROOT / "analysis" / "xgoduck_1910_m6_parameters.json"
CONSTANTS = hd1910.ROOT / "results" / "servo_constants.json"


def mae_deg(model, log):
    positions, _, _ = simulate.Simulator(model).rollout_log(log, simulate_control=True)
    measured = np.array([e["position"] for e in log["entries"]])
    return float(np.degrees(np.mean(np.abs(np.array(positions) - measured))))


def trivial_deg(log):
    on = [e for e in log["entries"] if e["torque_enable"]]
    return float(np.degrees(np.mean([abs(e["goal_position"] - e["position"]) for e in on])))


def heat_sag(servo, test):
    """Caída de `hd1910.Servos` con los parámetros `servo` en la prueba de calor: los pone un momento en hd1910.SERVO, que es lo
    que lee."""
    saved = dict(hd1910.SERVO)
    hd1910.SERVO.update(servo)
    try:
        return servo_records.pendulum_sag(test["mass_kg"], test["angle_deg"], test["volts"], test["arm_mass_kg"], test["length_m"])[0]
    finally:
        hd1910.SERVO.clear()
        hd1910.SERVO.update(saved)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--label", default="A")
    args = parser.parse_args()
    raw = servo_records.raw_recordings(args.label)
    if not raw:
        raise SystemExit(f"No hay grabaciones en results/bench_bam/{args.label}/raw/")
    ours = {"training_hd1910_m6": dict(hd1910.SERVO), "xgoduck_hd1910_m6": json.loads(XGODUCK.read_text())}
    models = {name: load_model_from_dict(servo_records.bam_parameters(servo)) for name, servo in ours.items()}
    models["rhoban_sts3215_m6"] = load_model(motor_name="feetech_sts3215_7_4V", model="m6")
    with tempfile.TemporaryDirectory() as tmp:
        servo_records.resample(raw, tmp)
        logs = Logs(tmp).logs

    rows = []
    for log in sorted(logs, key=lambda item: os.path.basename(item["filename"])):
        row = {"file": os.path.basename(log["filename"]), "mass_kg": log["mass"], "length_m": log["length"],
               "trajectory": log["trajectory"], "recorded_kp": log["recorded_kp"], "trivial_deg": round(trivial_deg(log), 3)}
        for name, model in models.items():
            row[name] = round(mae_deg(model, log), 3)
        rows.append(row)

    by_mass = defaultdict(list)
    for row in rows:
        by_mass[row["mass_kg"]].append(row)
    measured_gain = json.loads(CONSTANTS.read_text())["duty_per_rad"]
    heat = {label: servo_records.heat_test(label) for label in ("A", "B")}
    verdicts = {}
    for name in models:
        loads = {}
        for mass, group in sorted(by_mass.items()):
            values = [r[name] for r in group]
            criteria = {
                "mean_mae": {"value": round(float(np.mean(values)), 3), "limit": MAX_MEAN_MAE_DEG,
                             "passes": float(np.mean(values)) <= MAX_MEAN_MAE_DEG},
                "worst_log": {"value": max(values), "limit": MAX_LOG_MAE_DEG, "passes": max(values) <= MAX_LOG_MAE_DEG},
                "beats_trivial": {"value": sum(r[name] < r["trivial_deg"] for r in group), "of": len(group),
                                  "passes": all(r[name] < r["trivial_deg"] for r in group)},
            }
            loads[f"{mass * 1000:.0f} g"] = {"criteria": criteria, "passes": all(c["passes"] for c in criteria.values())}
        verdict = {"loads": loads}
        if name in ours:
            gain = servo_records.model_duty_per_radian(ours[name])
            sags = {label: round(heat_sag(ours[name], test), 2) for label, test in heat.items()}
            error = max(abs(sags[label] - test["sag_deg"]) for label, test in heat.items())
            verdict["gain"] = {"value": round(gain, 3), "measured": measured_gain, "limit": MAX_GAIN_ERROR,
                               "passes": abs(gain / measured_gain - 1) <= MAX_GAIN_ERROR}
            verdict["heat_sag"] = {"value": sags, "real": {label: test["sag_deg"] for label, test in heat.items()},
                                   "limit": MAX_SAG_ERROR_DEG, "passes": error <= MAX_SAG_ERROR_DEG}
        verdict["passes"] = all(v["passes"] for v in loads.values()) and all(
            verdict[k]["passes"] for k in ("gain", "heat_sag") if k in verdict)
        verdicts[name] = verdict
        print(f"{name}:")
        for load, v in loads.items():
            c = v["criteria"]
            print(f"  {load}: MAE medio {c['mean_mae']['value']}°, peor {c['worst_log']['value']}°, mejor que la referencia en "
                  f"{c['beats_trivial']['value']}/{c['beats_trivial']['of']} -> {'cumple' if v['passes'] else 'NO cumple'}")
        if "gain" in verdict:
            g, h = verdict["gain"], verdict["heat_sag"]
            print(f"  ganancia {g['value']} por radián (medida {g['measured']}) -> {'cumple' if g['passes'] else 'NO cumple'}")
            print(f"  prueba de calor: cede {h['value']}°, real {h['real']}° -> "
                  f"{'cumple' if h['passes'] else 'NO cumple'}")
    report = {
        "label": args.label, "dt_s": servo_records.DT_S, "applied_kp": servo_records.APPLIED_KP,
        "criteria": {"max_mean_mae_deg": MAX_MEAN_MAE_DEG, "max_log_mae_deg": MAX_LOG_MAE_DEG,
                     "fixed": "14 de noviembre de 2026, tras ver 97 g y antes de grabar con más carga",
                     "max_gain_error": MAX_GAIN_ERROR, "max_sag_error_deg": MAX_SAG_ERROR_DEG,
                     "added": "3 de diciembre de 2026, antes de reajustar el modelo"},
        "loads_recorded_g": sorted(round(m * 1000) for m in by_mass), "verdicts": verdicts, "logs": rows,
    }
    out = hd1910.ROOT / "results" / "servo_model_check.json"
    out.write_text(json.dumps(report, indent=2, ensure_ascii=False) + "\n")
    print(f"Escrito {out}")


if __name__ == "__main__":
    main()
