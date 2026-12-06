"""
Mueve el cero de un servo HD-1910 con su registro de corrección (`position_offset`, dirección 31), sin tocar la bocina.

Para cuando la articulación recta queda cerca del final de la vuelta y su recorrido saldría de 0-4095: en vez de soltar la horquilla
y girar la bocina, se corrige la lectura. `--shift` es lo que debe cambiar la posición leída (-1024 = un cuarto de vuelta hacia abajo).
La tabla es la de la serie STS, sin tabla publicada del HD-1910: se supone `leída = real - corrección`, y si la lectura cambia al
revés se prueba el otro signo una vez. Si no cumple, se deja la corrección que tenía. Medido el 3 de diciembre en los dos servos del
tobillo: una corrección positiva cumple `leída = real - corrección` (módulo una vuelta) y una negativa apenas cambia la lectura; como
la lectura da la vuelta, cualquier cambio se consigue con una corrección positiva (`--shift` negativo, hasta -2047).

No activa el par: el servo debe estar quieto. Desbloquea la EEPROM (`lock` = 0), escribe la corrección, la vuelve a bloquear y relee.
Escribe results/bench_servo_<label>_offset.json. Que el objetivo (`goal_position`) use la misma lectura corregida no se ve aquí: se
prueba después con `move_servo.py`, cuyo criterio 2 (no salta al activar el par) falla si no.

Criterio, fijado el 3 de diciembre de 2026 antes de la primera prueba:
1. el par está apagado antes y después (`torque_enable` = 0);
2. la posición leída cambia `--shift` a ±TOLERANCE_COUNTS, con el servo quieto, contando módulo una vuelta (4096): en el modo 4 la
   lectura da la vuelta por el borde al aplicar la corrección y puede arrastrar una vuelta entera de más o de menos (medido el 3 de
   diciembre en los servos del tobillo; criterio ampliado ese día, antes solo valía el cambio exacto). La vuelta que arrastra se
   comprueba después, quitando la corriente y releyendo.
3. la corrección releída es la escrita;
4. la EEPROM (0-39) queda igual salvo la corrección (31-32);
5. la EEPROM queda bloqueada (`lock` = 1).

Uso: .venv/bin/python analysis/set_servo_offset.py --label C_antiguo --id 4 --shift -1024
"""

import argparse
import json
import time

import hd1910
import feetech_bus
from servo_bench import read_values, still_position

EEPROM_BYTES = 40
TOLERANCE_COUNTS = 10
COUNTS_PER_TURN = 4096


def shift_error(change, shift):
    """Diferencia entre el cambio leído y el pedido, módulo una vuelta."""
    return (change - shift + COUNTS_PER_TURN // 2) % COUNTS_PER_TURN - COUNTS_PER_TURN // 2
OFFSET_LIMIT = (1 << 11) - 1  # signo y magnitud en 11 bits


def write_offset(bus, servo_id, offset, little):
    feetech_bus.write_register(bus, servo_id, "lock", 0, little)
    feetech_bus.write_register(bus, servo_id, "position_offset", offset, little)
    time.sleep(0.05)
    feetech_bus.write_register(bus, servo_id, "lock", 1, little)
    time.sleep(0.05)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--label", required=True, help="nombre del servo, para el informe")
    parser.add_argument("--id", type=int, required=True)
    parser.add_argument("--shift", type=int, required=True, help="cambio de la posición leída, en cuentas (-1024 = 1/4 de vuelta)")
    parser.add_argument("--baud", type=int, default=feetech_bus.DEFAULT_BAUD)
    parser.add_argument("--port", default=None)
    args = parser.parse_args()

    bus = feetech_bus.Bus(args.port, args.baud)
    attempts = []
    try:
        before, little, values = read_values(bus, args.id)
        if values["torque_enable"]:
            raise SystemExit("Parado sin escribir: el par está activo; apágalo antes")
        original = values["position_offset"]
        start = still_position(bus, args.id, little)
        print(f"Servo {args.id}: posición {start}, corrección {original}, modo {values['mode']}")
        for sign in (-1, 1):
            offset = original + sign * args.shift
            if abs(offset) > OFFSET_LIMIT:
                raise SystemExit(f"Parado sin escribir: la corrección {offset} no cabe en ±{OFFSET_LIMIT}")
            write_offset(bus, args.id, offset, little)
            now = still_position(bus, args.id, little)
            attempts.append({"offset": offset, "position": now, "shift": now - start})
            print(f"  corrección {offset}: posición {now} (cambio {now - start})")
            if abs(shift_error(now - start, args.shift)) <= TOLERANCE_COUNTS:
                break
        else:
            write_offset(bus, args.id, original, little)
            attempts.append({"offset": original, "position": still_position(bus, args.id, little), "restored": True})
            print(f"  ninguna cumple: se deja la corrección original ({original})")
        after, _, after_values = read_values(bus, args.id)
    finally:
        bus.close()

    final = attempts[-1]
    offset_bytes = range(feetech_bus.REGISTERS["position_offset"][0], feetech_bus.REGISTERS["position_offset"][0] + 2)
    changed = [a for a in range(EEPROM_BYTES) if a not in offset_bytes and before[a] != after[a]]
    criteria = {
        "torque_off": {"value": [values["torque_enable"], after_values["torque_enable"]],
                       "passes": values["torque_enable"] == 0 and after_values["torque_enable"] == 0},
        "position_shift": {"value": final["position"] - start, "target": args.shift, "tolerance": TOLERANCE_COUNTS,
                           "passes": not final.get("restored") and abs(shift_error(final["position"] - start, args.shift)) <= TOLERANCE_COUNTS},
        "offset_read_back": {"value": after_values["position_offset"], "written": final["offset"],
                             "passes": after_values["position_offset"] == final["offset"]},
        "eeprom_unchanged_except_offset": {"value": changed, "passes": not changed},
        "eeprom_locked": {"value": after_values["lock"], "passes": after_values["lock"] == 1},
    }
    report = {
        "servo": "HD-1910", "label": args.label, "id": args.id, "date": time.strftime("%Y-%m-%d %H:%M"), "mode": values["mode"],
        "start_position": start, "original_offset": original, "shift_requested": args.shift, "attempts": attempts,
        "memory_before": list(before), "memory_after": list(after), "criteria": criteria,
        "passes": all(c["passes"] for c in criteria.values()),
    }
    out = hd1910.ROOT / "results" / f"bench_servo_{args.label}_offset.json"
    out.write_text(json.dumps(report, indent=2, ensure_ascii=False) + "\n")
    print("Criterio:")
    for name, c in criteria.items():
        print(f"  {'cumple' if c['passes'] else 'NO cumple'}  {name}: {c['value']}")
    print(f"Escrito {out}")


if __name__ == "__main__":
    main()
