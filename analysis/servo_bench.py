"""
Código común de los programas del banco del servo HD-1910: comprobar el servo antes de activar el par, leer su estado,
parar por seguridad y apagar el par comprobándolo.

Las direcciones de memoria son las de la serie STS (`feetech_bus`), sin tabla publicada del HD-1910.
"""

import signal
import statistics
import time

import feetech_bus

COUNTS_PER_TURN = 4096
STATE_ADDRESS, STATE_BYTES = 56, 15  # de present_position (56) a present_current (69-70)
STATE_NAMES = ("present_position", "present_speed", "present_load", "present_voltage_dv", "present_temperature_c", "moving",
               "present_current")
START_TEMPERATURE_C = 40
VOLTAGE_TOLERANCE_V = 0.3
VOLTAGE_RANGE_V = (5.0, 8.6)  # con la fuente a 7,4 V, los arranques bruscos bajan a 5,8 V un instante (14 de noviembre); el servo se protege a 4,0
ZERO_SECONDS, ZERO_SPREAD_COUNTS = 1.0, 3


class SafetyStop(RuntimeError):
    pass


def stop_on_terminate():
    """Convierte SIGTERM y SIGHUP en SystemExit para que los `finally` apaguen el par. Sin esto, al parar el programa desde fuera
    (14 de noviembre, grabación interrumpida) el servo se quedó con el par activo. Contra SIGKILL no hay remedio."""
    def handler(signum, frame):
        raise SystemExit(f"Parado por la señal {signal.Signals(signum).name}")
    for sig in (signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, handler)


def read_state(bus, servo_id, little):
    """Posición, velocidad, carga, tensión, temperatura, movimiento y corriente, en una sola lectura (0,5 ms a 1 Mbaud)."""
    _, raw = bus.read(servo_id, STATE_ADDRESS, STATE_BYTES)
    memory = bytes(STATE_ADDRESS) + raw
    return {name: feetech_bus.value(memory, name, little) for name in STATE_NAMES}


def read_values(bus, servo_id):
    """Lee la memoria entera y la decodifica con la tabla STS. Para con SystemExit si el servo usa otra."""
    _, memory = bus.read(servo_id, 0, feetech_bus.MEMORY_BYTES)
    variant, little = feetech_bus.detect_variant(memory)
    if variant != "STS":
        raise SystemExit(f"Parado sin escribir: variante {variant}; estos programas usan la tabla STS")
    return memory, little, {name: feetech_bus.value(memory, name, little) for name in feetech_bus.REGISTERS}


def prepare(bus, servo_id, supply_volts, start_temperature_c=START_TEMPERATURE_C):
    """Lee la memoria y comprueba, sin escribir, que se puede activar el par. Para con SystemExit si no."""
    memory, little, values = read_values(bus, servo_id)
    voltage, temperature = values["present_voltage_dv"] / 10, values["present_temperature_c"]
    ready = {
        "voltage_v": {"value": voltage, "supply_v": supply_volts, "passes": round(abs(voltage - supply_volts), 3) <= VOLTAGE_TOLERANCE_V},
        "temperature_c": {"value": temperature, "limit": start_temperature_c, "passes": temperature < start_temperature_c},
        "torque_off": {"value": values["torque_enable"], "passes": values["torque_enable"] == 0},
    }
    print(f"Servo {servo_id}: modo {values['mode']}, posición {values['present_position']}, {voltage} V, {temperature} °C")
    check_in_range(values, values["present_position"], "la posición actual")
    if not all(c["passes"] for c in ready.values()):
        raise SystemExit(f"Parado sin activar el par: {ready}")
    return memory, little, values, ready


def check_in_range(values, position, what):
    """Para sin activar el par si `position` sale de los límites de ángulo del servo. En modo 4 la posición pasa de 4095 (varias
    vueltas), pero el objetivo no: el servo B, en 4443, saltó 14° hacia 4095 al activar el par (14 de noviembre)."""
    low, high = values["min_angle"], values["max_angle"]
    if not low <= position <= high:
        raise SystemExit(f"Parado sin activar el par: {what} ({position}) está fuera de {low}-{high}, y el servo iría hacia el límite. "
                         "Gira la bocina (sin el brazo) para que la posición con el brazo vertical quede dentro, con margen")


def check_limits(state, temperature_stop_c):
    """Para si la temperatura pasa del límite o la tensión sale del rango del banco."""
    if state["present_temperature_c"] > temperature_stop_c:
        raise SafetyStop(f"temperatura {state['present_temperature_c']} °C")
    if not VOLTAGE_RANGE_V[0] <= state["present_voltage_dv"] / 10 <= VOLTAGE_RANGE_V[1]:
        raise SafetyStop(f"tensión {state['present_voltage_dv'] / 10} V")


def torque_off(bus, servo_id, little):
    """Apaga el par y devuelve `torque_enable` releído (0 si quedó apagado)."""
    feetech_bus.write_register(bus, servo_id, "torque_enable", 0, little)
    return feetech_bus.read_register(bus, servo_id, "torque_enable", little)


def still_position(bus, servo_id, little):
    """Mediana de la posición durante ZERO_SECONDS; para con SystemExit si el brazo se mueve más de ZERO_SPREAD_COUNTS."""
    positions, began = [], time.monotonic()
    while time.monotonic() - began < ZERO_SECONDS:
        positions.append(read_state(bus, servo_id, little)["present_position"])
        time.sleep(0.01)
    if max(positions) - min(positions) > ZERO_SPREAD_COUNTS:
        raise SystemExit(f"Parado sin activar el par: el brazo se mueve ({max(positions) - min(positions)} cuentas); déjalo quieto")
    return round(statistics.median(positions))












