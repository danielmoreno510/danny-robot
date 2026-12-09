# Servo HD-1910

Feetech HD-1910-C001: servo de bus TTL (protocolo STS) y sin núcleo. Lo usan también el XGO-Duck y el Microduck. Se controla con la
placa FE-URT-2 por USB. Todo lo de aquí está medido con nuestros servos, salvo lo marcado E.

## Curva y modelo

Medido en el banco del 14 de noviembre al 3 de diciembre de 2026. Las fuentes son `results/servo_constants.json`,
`results/servo_model_fit.json` y `results/servo_model_check.json`. El par de bloqueo y la velocidad en vacío se calculan con los
parámetros medidos (`hd1910.stall_torque` y `hd1910.no_load_speed`).

| Dato | Medido | Ficha |
|---|---|---|
| Par de bloqueo | 0,749 N·m a 7,4 V; 0,607 N·m a 6 V | 1,47 N·m |
| Velocidad en vacío | 11,5 rad/s a 7,4 V | 11,9 rad/s |
| Ganancia del firmware | 5,22 de PWM por radián de error (modo 4, P = 32 de fábrica): unos 4,0 N·m/rad a 7,4 V | — |
| Resistencia del motor | 5,98 Ω | — |
| Cesión sosteniendo 0,51 N·m quieto | 7,9° y 7,6° (dos servos); el modelo, 8,0° y 7,9° | — |
| Calor sosteniendo 0,51-0,53 N·m | De 37 a 70 °C en 122 s y de 28 a 70 °C en 158 s (`results/bench_servo_{A,B}_heat.json`) | — |

**Para diseñar se usa la curva medida, nunca la ficha:** el servo da la mitad de par. Las cargas sostenidas altas lo calientan en
dos o tres minutos.

Los parámetros BAM están en `analysis/hd1910_bam_parameters.json`. Son los del `1910_m6` de
[xgoduck_rl](https://github.com/LuwuDynamics/xgoduck_rl) (Apache 2.0; copia en `analysis/xgoduck_1910_m6_parameters.json`),
reajustados con nuestras medidas. La simulación y el entrenamiento usan este archivo. `analysis/hd1910.py` es el módulo
compartido: parámetros, curva par-velocidad y `Servos`, que convierte los actuadores de un modelo MuJoCo en servos BAM.

Para reproducir la medida y la comprobación del modelo:

```bash
.venv/bin/python analysis/measure_servo_constants.py
```

```bash
.venv/bin/python analysis/evaluate_servo_model.py --label A
```

`fit_servo_model.py` rehace el ajuste y sobrescribe los parámetros, así que solo se usa si se vuelve a medir. En la comprobación, el
modelo de xgoduck sin reajustar y el del STS3215 de Rhoban salen «NO cumple»: es lo esperado, y por eso se reajustó.

## Medidas físicas

Medidas el 10 de noviembre de 2026 con un calibrador de 0,1 mm y una báscula de 1 g, en un servo. La etiqueta dice HD1910M.

| Cota | Medido | Plano oficial |
|---|---|---|
| Caja | 33,9 × 19,9 × 22,8 mm (22,8 entre caras de bocina) | 34 × 20 × 23 |
| De bocina a bocina | 27,9 mm (6 de diciembre, sin tocar los tornillos centrales): cada bocina sobresale 2,55 mm de la caja | 29 |
| Sobre los tornillos centrales | 28,5 con uno y 29,6 con los dos: sus cabezas sobresalen 0,6 y 1,1 mm de la bocina | — |
| Muesca de las tomas | Empieza donde acaba la bocina (foto) y acaba a 11,7 mm del extremo largo: de 8,0 a 12,8 mm del eje (4,8 mm a lo largo; probablemente el 4,9 sin identificar de las fotos del 6 de diciembre). Baja 7,5 mm desde la cara de la bocina (22,8 − 15,3, medido el 7 de diciembre) | — |
| Bocina | Ø16 (plano); agujeros en un círculo de Ø12 | Ø15,99, ocho agujeros de Ø1,6 cada 45° en un círculo de Ø12 |
| Fijación del cuerpo | — | Cuatro agujeros de Ø1,6 en las esquinas de la cara de la bocina, a 30 × 16 entre centros y centrados en la caja (el eje está 7,5 mm fuera del centro) |
| Eje de salida | — | A 24,5 mm del extremo largo y 9,5 del corto, en el centro del ancho |
| Masa | 23 g, más 1 g del cable | 21-22,5 g |
| Cables | Sueltos, con conector en los dos extremos: los hay de 8 y de 15 cm (dueño, 6 de diciembre) | 15 cm |
| Conector | Dos tomas AMP 2.0 de 3 pines a 2 mm de paso, para encadenar (dueño, 6 de diciembre): una en cada cara ancha, las dos en una muesca junto a la cara de la bocina libre, entre la bocina y el extremo largo. La clavija entra paralela al eje desde la cara de la bocina y queda a ras; el cable sale a lo largo del eje, hacia fuera (fotos del 6 de diciembre). Posición: fila «Muesca de las tomas» | — |

- **Una sola bocina motriz.** La muesca del conector da a la cara de la bocina libre.
- **Tornillos de bocina:** en montaje entraron **M2** sin forzar, aunque el plano diga Ø1,6. Los de la bolsa son M1,6 con 4 mm
  bajo la cabeza, demasiado cortos para atravesar una pieza y llegar a la bocina.
- **Tornillo central de la bocina:** M2,5 × 6 según la tienda, sin medir.
- **Fijación de la caja:** cuatro agujeros en cada cara de bocina (dato del dueño, 6 de diciembre); hay tornillos de cabeza plana de
  muchos largos.
- **Tornillo central de la bocina:** su cabeza mide Ø5 (robot anterior) y sobresale 0,6 o 1,1 mm según el lado (tabla).
- **Sin identificar:** 14,3 y 15,7 mm, de fotos del 6 y 7 de diciembre. 14,3 no puede ser del extremo corto a la muesca: la bocina
  llega a 17,5 mm y taparía la clavija.
- **Sin medir:** fondo de los agujeros de bocina y de fijación (los largos salen del robot anterior: entraron M2 × 6 por 2,8 mm
  de placa a la bocina y M2 × 5 a la caja), el eje sin bocina (no hace falta: las bocinas no se quitan) y las medidas de la
  clavija.

## Banco

La fuente va a 7,4 V en los bornes G/V1 de la FE-URT-2, con un adaptador de jack a bornes. Por USB la placa da solo 4,4 V: basta para
leer, no para mover. La pantalla de la fuente marca de más: con 7,4 en pantalla, el multímetro dio 7,25 V en el borne. Cada programa
lleva su criterio en la cabecera y escribe su informe en `results/bench_servo_<label>_*.json`.

| Para | Comando |
|---|---|
| Leer un servo sin escribir nada | `.venv/bin/python analysis/read_servo.py --label A --supply-volts 7.4 --watch 10` |
| Cambiar el ID (servo **solo** en el bus) | `.venv/bin/python analysis/set_servo_id.py --label A --new-id 2` |
| Corregir el cero sin desmontar | `.venv/bin/python analysis/set_servo_offset.py --label A --id 2 --shift -1024` |
| Primer movimiento, con el par limitado y sin carga | `.venv/bin/python analysis/move_servo.py --label A --id 2 --supply-volts 7.4` |

- **Los servos nuevos vienen con ID 1.** Hay que cambiarlo con el servo solo en el bus y antes de atornillarlo: dos servos con el mismo
  ID no se pueden separar sin desconectar uno.
- **La corrección de cero** se guarda en el servo y se mantiene al quitar la corriente.
- **La rampa interna del servo** retrasa el movimiento de forma variable: se usa con aceleración 0.

## Inventario de servos (6 de diciembre de 2026)

Hay 13 servos: 12 con ID puesto y uno con el de fábrica. Las correcciones de cero dependen de cómo se montó cada bocina, así que se
revisan al montar el robot. Fuente: `results/bench_servo_*_id.json` y `results/bench_servo_*_offset.json`.

| ID | Corrección de cero |
|---|---|
| 1 | −1024 |
| 2 | −1024 |
| 3 | −2047 |
| 4 | — |
| 5 | −2047 |
| 6 | −2047 |
| 7 | −1024 |
| 8 | −2047 |
| 9 | −2047 |
| 10 | −2047 |
| 11 | — |
| 12 | — |
| 1 (de fábrica) | — |

El decimotercero sale de la cuenta (3 + 10 comprados − 12 con ID), sin comprobar en el bus. En el robot, los 12 con ID van en las
piernas, y brazos y cuello llevan del 13 al 17 (`SERVO_IDS` en `analysis/robot_design.py`, tabla en [assembly.md](assembly.md)).
