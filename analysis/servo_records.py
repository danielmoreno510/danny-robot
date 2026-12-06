"""
Grabaciones del banco del servo y lo que se mide con ellas. Módulo compartido por `measure_servo_constants.py`,
`fit_servo_model.py` y `evaluate_servo_model.py`.

- `resample`: pasa las grabaciones del banco a la rejilla de BAM;
- `duty_per_radian`: el PWM que aplica el firmware por radián de error, leído del registro de carga (`present_load`, en 0,1 % del
  PWM), que no depende del modelo;
- `pendulum_sag`: cuánto cede el modelo del servo (`hd1910.Servos`, el del entrenamiento) sosteniendo un péndulo quieto, como la
  prueba de calor.
"""

import glob
import json
import math
import os

import mujoco
import numpy as np

import hd1910
from hd1910 import Servos

RECORDINGS = hd1910.ROOT / "results" / "bench_bam"
DT_S = 0.005
APPLIED_KP = 32  # en modo 4 el servo se movió igual con P = 4, 8, 16 y 32 (14 de noviembre): aplica la de fábrica
INTERPOLATED = ("position", "speed", "goal_position", "torque_enable", "input_volts")
NOT_BAM = ("source", "error_gain", "max_pwm", "firmware_kp")  # notas de nuestro JSON que BAM no lee
MIN_ERROR_RAD = 0.01  # por debajo, una cuenta de error (0,0015 rad) ya cambia mucho el cociente
LIFT_SPEED_RAD_S = 0.5  # como en la prueba de calor del banco
SETTLE_S = 3.0

PENDULUM = """<mujoco><option timestep="0.002"/>
<worldbody><body name="base"><freejoint/><geom type="box" size=".02 .02 .02" mass="1"/>
<body name="arm"><joint name="servo" type="hinge" axis="1 0 0"/>
<geom type="capsule" fromto="0 0 0 0 0 -{length}" size=".004" mass="{arm_mass}"/>
<geom type="sphere" pos="0 0 -{length}" size=".01" mass="{mass}"/></body></body></worldbody>
<equality><weld body1="base"/></equality>
<actuator><motor joint="servo"/></actuator></mujoco>"""


def raw_recordings(label):
    return sorted(glob.glob(str(RECORDINGS / label / "raw" / "*.json")))


def bam_parameters(servo):
    """Los parámetros que lee BAM, sin nuestras notas."""
    return {k: v for k, v in servo.items() if k not in NOT_BAM}


def resample(raw, out_dir):
    """Como `bam.process`: interpolación lineal a DT_S; además pone kp = APPLIED_KP."""
    for path in raw:
        log = json.loads(open(path).read())
        times = np.array([e["timestamp"] for e in log["entries"]])
        grid = np.arange(0.0, times[-1], DT_S)
        columns = {k: np.interp(grid, times, [float(e[k]) for e in log["entries"]]) for k in INTERPOLATED}
        entries = [{"timestamp": float(t), **{k: float(columns[k][i]) for k in INTERPOLATED}} for i, t in enumerate(grid)]
        for entry in entries:
            entry["torque_enable"] = entry["torque_enable"] > 0.5
        out = {**log, "dt": DT_S, "kp": APPLIED_KP, "recorded_kp": log["kp"], "entries": entries}
        with open(os.path.join(out_dir, os.path.basename(path)), "w") as f:
            json.dump(out, f)


def duty_per_radian(errors_rad, loads):
    """Cociente PWM / error (mediana) con los registros de carga (0-1000) y su error, si el error pasa de MIN_ERROR_RAD."""
    errors, duty = np.abs(np.asarray(errors_rad, float)), np.abs(np.asarray(loads, float)) / 1000
    keep = errors > MIN_ERROR_RAD
    return (float(np.median(duty[keep] / errors[keep])) if keep.any() else None), int(keep.sum())


def model_duty_per_radian(servo):
    return servo["firmware_kp"] * servo["error_gain"] * servo["error_gain_ratio"]


def pendulum_sag(mass, angle_deg, volts, arm_mass, length):
    """Grados que cede el modelo: sube la carga puesta a LIFT_SPEED_RAD_S hasta `angle_deg` de la vertical y la sujeta SETTLE_S.
    Devuelve (caída, par de la gravedad en N·m)."""
    model = mujoco.MjModel.from_xml_string(PENDULUM.format(length=length, arm_mass=arm_mass, mass=mass))
    data = mujoco.MjData(model)
    servos = Servos(model, volts)
    servos.reset(data)
    target = math.radians(angle_deg)
    while data.time < target / LIFT_SPEED_RAD_S + SETTLE_S:
        servos.step(data, np.array([min(target, LIFT_SPEED_RAD_S * data.time)]))
    angle = math.degrees(data.qpos[7])
    torque = 9.81 * (mass + arm_mass / 2) * length * math.sin(math.radians(angle))
    return angle_deg - angle, torque


def heat_test(label):
    """La prueba de calor del servo `label`: carga, ángulo, tensión leída y caída real (medianas de la sujeción)."""
    run = json.loads((hd1910.ROOT / "results" / f"bench_servo_{label}_heat.json").read_text())
    trace = run["trace"]
    return {**{k: run["settings"][k] for k in ("mass_kg", "arm_mass_kg", "length_m", "angle_deg")},
            "volts": float(np.median([s["voltage_v"] for s in trace])),
            "sag_deg": float(np.median([s["sag_deg"] for s in trace]))}

