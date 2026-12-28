# Encadenar movimientos: andar, cuclillas y patada (M3)

Cada movimiento tiene su política. En el robot hay que pasar de una a otra sin caer; aquí se mide en simulación.

## Criterio (mío, fijado el 28 dic 2026, antes de medir)

Una secuencia seguida de unos 30 s, a 6 y 7,4 V, con la aleatorización completa y sin empujones: andar, parar 1 s, bajar a cuclillas, subir, andar, parar 1 s, dar la
patada y andar. Al menos el **95 % de los robots** la acaba sin caer, con la rodilla a 0,1 rad o menos de la referencia en cuclillas y adelantando el pie de la patada 60 mm o más. La velocidad media
de cada tramo andando es de al menos 0,1053 m/s, el 90 % de la orden. Los límites de rodilla, pie y velocidad son los que ya se usaban para cada política suelta.

La marcha recibe orden cero 1 s antes de cada cambio y 1 s al volver, y la política nueva pasa 1 s de pie antes de moverse. El paso de levantarse a la marcha se mide aparte ([getup-training.md](getup-training.md)).

## Cómo medirlo (desde `training/`)

```
.venv/Scripts/python.exe scripts/measure_transitions.py --name marcha_brazos_b --vin 7.4 [--blend 0]
.venv/Scripts/python.exe scripts/record_sequence_video.py --name secuencia_movimientos --vin 7.4
```

Tarda unos 3 minutos si a la vez se entrena.

## Resultado

**Con la marcha vigente, `marcha_brazos_b`, acaba y cumple el 100,0 % a 7,4 V y el 100,0 % a 6 V**; el tramo andando más lento va a 0,1261 y 0,1142 m/s
(`results/training_transitions_marcha_brazos_b_{7.4,6.0}V.json`). La comparación con el cambio de golpe se hizo con la anterior, `marcha_ciclo_c`:

**Cumple con una mezcla de 0,5 s en cada cambio de política** (256 robots, `marcha_ciclo_c`, `cuclillas_a` y `patada_a`):

| | 7,4 V, con mezcla | 6 V, con mezcla | 7,4 V, de golpe |
|---|---|---|---|
| **Acaban la secuencia y cumplen** | **100 %** | **100 %** | **37,1 %** |
| Caídas al pasar a cuclillas, aún de pie / al bajar | 0 / 0 | 0 / 0 | 150 / 11 |
| Caídas en los demás tramos, patada incluida | 0 | 0 | 0 |
| Velocidad andando, el tramo más lento | 0,1177 m/s | 0,1098 m/s | 0,1112 m/s |
| Avance del pie en la patada, media | 105 mm | 103 mm | 105 mm |

- **Por qué cae de golpe:** la marcha, con orden cero, se queda quieta con las rodillas unos 0,3 rad más dobladas y los tobillos 0,34 rad más inclinados que la postura de pie. `cuclillas_a` solo ha empezado desde
  la postura de pie. Parar 3 s en vez de 1 no lo arregla (38 de 64 caídas frente a 40).
- **Qué debe hacer el robot:** durante medio segundo, mandar una media de las acciones de las dos políticas, pasando poco a poco de la que sale a la que entra, cada una con sus propias observaciones. Está en
  `training/src/danny_training/skills.py`.
- **Cambio después de la primera medida corta:** la mezcla y el segundo de pie se añadieron al ver las caídas; los límites no cambiaron.
- **Los brazos:** al parar, la marcha los levanta; `skills.py` los baja ([point-and-look.md](point-and-look.md)). La medida de golpe se hizo antes de añadirlo.
- **Sin comprobar:** con empujones durante el cambio, desde andar sin parar antes, y en el robot real.

Datos: `results/training_transitions_marcha_ciclo_c_{7.4,6.0}V.json` y `..._sin_mezcla_7.4V.json`.
