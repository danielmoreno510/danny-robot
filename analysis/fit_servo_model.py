"""
Reajusta el modelo BAM del HD-1910 con las constantes medidas del servo y las grabaciones del banco del servo.

El modelo de xgoduck (`1910_m6`, analysis/xgoduck_1910_m6_parameters.json) hacía un 35 % más de PWM por error que el HD-1910 real
(`error_gain_ratio` = 1,32) y sosteniendo carga cedía demasiado poco: 5,4° frente a 7,6-7,9° en la prueba de calor, y unas 4 veces
menos que el real sosteniendo una pierna en el banco. Siempre parte de los parámetros de xgoduck:
- fija la ganancia y la resistencia medidas (results/servo_constants.json, `measure_servo_constants.py`), y deja `kt` como estaba:
  da 11,5 rad/s en vacío a 7,4 V (ficha: 11,9) y cae dentro de lo que dice la fuerza contraelectromotriz de las grabaciones (0,54-0,65
  N·m/A, según el signo de la corriente). Ajustado libre subía a 0,76, que limitaría el servo a 6,4 rad/s con el PWM con que se
  midieron 8,1 rad/s;
- deja `q_offset` y `command_delay` a 0, porque `hd1910.Servos` (el del robot y el entrenamiento) no los aplica, y `max_velocity` como estaba;
- reajusta los demás minimizando el error medio absoluto (MAE) de la posición en las grabaciones de 97 g, como `bam.fit` (Powell de
  scipy, con los límites de BAM).

Validación aparte, con datos que no entran en el ajuste: `evaluate_servo_model.py` (las pruebas de calor, 0,51 N·m quietos). Probado el 3 de diciembre: con la resistencia de xgoduck (4,91 Ω) el ajuste da 0,22° con
97 g pero cede 6,5° en la prueba de calor (real 7,6-7,9°); meter la prueba de calor en el ajuste lo dejaba frágil (la caída depende
de dónde lo clava el rozamiento; MAE 1,19°).

Escribe los parámetros en analysis/hd1910_bam_parameters.json, que también usa el entrenamiento, y el ajuste
en results/servo_model_fit.json.

Uso: .venv/bin/python analysis/fit_servo_model.py --date "3 de diciembre de 2026"
"""

import argparse
import json
import tempfile

import numpy as np
from bam import simulate
from bam.logs import Logs
from bam.model import load_model_from_dict
from scipy.optimize import minimize

import hd1910
import servo_records

START = hd1910.ROOT / "analysis" / "xgoduck_1910_m6_parameters.json"
CONSTANTS = hd1910.ROOT / "results" / "servo_constants.json"
REPORT = hd1910.ROOT / "results" / "servo_model_fit.json"
UNUSED_IN_ROBOT = ("q_offset", "command_delay")
FIXED = ("error_gain_ratio", "R", "kt", "max_velocity") + UNUSED_IN_ROBOT
MAX_EVALUATIONS = 4000
SOURCE = ("Ajustado el {date} con `analysis/fit_servo_model.py` desde `1910_m6` de LuwuDynamics/xgoduck_rl (Apache-2.0): "
          "ganancia (error_gain_ratio) y resistencia medidas (results/servo_constants.json), kt de xgoduck, q_offset y "
          "command_delay a 0, y el resto reajustado con las grabaciones de 97 g (results/servo_model_fit.json). "
          "error_gain y max_pwm salen de bam/feetech/actuator.py; firmware_kp es 32, la de fábrica del HD-1910 en modo 4.")


def mean_mae_deg(model, batch):
    positions, _, _ = simulate.Simulator(model).rollout_log(batch, simulate_control=True)
    measured = np.array([e["position"] for e in batch["entries"]])
    return float(np.degrees(np.mean(np.abs(np.array(positions) - measured))))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--label", default="A", help="servo de las grabaciones de 97 g")
    parser.add_argument("--date", required=True, help="fecha del ajuste, para la nota de los parámetros")
    args = parser.parse_args()
    original = json.loads(START.read_text())
    constants = json.loads(CONSTANTS.read_text())
    start = {**original, "R": constants["resistance_ohm"], **{name: 0.0 for name in UNUSED_IN_ROBOT}}
    start["error_gain_ratio"] = constants["duty_per_rad"] / (start["firmware_kp"] * start["error_gain"])

    with tempfile.TemporaryDirectory() as tmp:
        servo_records.resample(servo_records.raw_recordings(args.label), tmp)
        batch = Logs(tmp).make_batch()
    bounds = load_model_from_dict(servo_records.bam_parameters(start)).get_parameters()
    free = [name for name in bounds if name not in FIXED]
    low = np.array([bounds[n].min for n in free])
    span = np.array([bounds[n].max for n in free]) - low

    def parameters(x):
        return {**start, **{n: float(v) for n, v in zip(free, low + span * np.clip(x, 0, 1))}}

    def score(values):
        return mean_mae_deg(load_model_from_dict(servo_records.bam_parameters(values)), batch)

    x0 = np.array([(start[n] - lo) / s for n, lo, s in zip(free, low, span)])
    before = score(parameters(x0))
    print(f"Con las constantes medidas y el resto de xgoduck: MAE medio {before:.3f}°")
    result = minimize(lambda x: score(parameters(x)), x0, method="Powell", bounds=[(0, 1)] * len(free),
                      options={"maxfev": MAX_EVALUATIONS, "xtol": 1e-4, "ftol": 1e-6})
    fitted = {**parameters(result.x), "source": SOURCE.format(date=args.date)}
    after = score(fitted)
    print(f"Ajustado: MAE medio {after:.3f}° en {result.nfev} evaluaciones")

    ordered = {"source": fitted["source"], **{k: v for k, v in fitted.items() if k != "source"}}
    hd1910.PARAMETERS.write_text(json.dumps(ordered, indent=1, ensure_ascii=False) + "\n")
    report = {
        "date": args.date, "label": args.label, "start": START.name, "fixed": list(FIXED), "constants": CONSTANTS.name,
        "evaluations": int(result.nfev), "mean_mae_deg": {"start": round(before, 3), "fitted": round(after, 3)},
        "changes": {n: {"xgoduck": original[n], "fitted": fitted[n]} for n in bounds if original[n] != fitted[n]},
    }
    REPORT.write_text(json.dumps(report, indent=2, ensure_ascii=False) + "\n")
    for name, change in report["changes"].items():
        print(f"  {name}: {change['xgoduck']:.5g} -> {change['fitted']:.5g}")
    print(f"Escritos {hd1910.PARAMETERS} y {REPORT}")


if __name__ == "__main__":
    main()
