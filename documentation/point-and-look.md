# Señalar (M4) y mirar (M5)

## Idea

El cuello y los brazos no sostienen al robot. En vez de entrenar otra política, la marcha con orden cero lo mantiene de pie y, encima, se mandan directamente los ángulos del brazo que señala o del cuello.
La marcha nunca ha visto esos ángulos, así que se prueban dos formas: que los vea (`--observe real`) o que las vea siempre en la postura de pie (`--observe hidden`).

## Criterio (fijado el 28 dic 2026, antes de medir)

A 6 y 7,4 V, con la aleatorización completa y sin empujones, en al menos el **95 % de los robots de cada caso**:

- **Señalar:** cada brazo hacia delante, delante y arriba, en diagonal y al lado; llega en 1 s, espera 2 s y vuelve en 1 s. No cae, el tronco no se inclina más de 0,05 rad respecto a como estaba, solo
  apoyan las plantas, ninguna pieza toca otra, el uso medio de cada servo del brazo en la espera no pasa del 66 % del bloqueo a 7,4 V ni del 90 % a 6 V, y el brazo apunta a 0,2 rad o menos de la dirección pedida.
- **Mirar:** el cuello va a 1,4, −1,4 y 0 rad, 1 s en cada uno. Llega a 0,1 rad o menos, el tronco gira menos de 0,02 rad, los pies se mueven menos de 2 mm y el tronco no se inclina más de 0,05 rad.

Los límites son los de `analysis/check_motions.py`; el 95 %, los 0,2 rad de puntería y los 0,1 rad del cuello los pongo yo.

## Cómo medirlo (desde `training/`)

```
.venv/Scripts/python.exe scripts/measure_point_and_look.py --name marcha_brazos_b --vin 7.4 --observe hidden
```

## Resultado con `marcha_brazos_b` (28 dic 2026): cumple todo

El robot anda 2 s, para otros 2 y entonces señala o mira; 64 robots por caso, con los ángulos escondidos (`hidden`). Ninguna caída:

| | 7,4 V | 6 V | Límite |
|---|---|---|---|
| Señalar, los 8 casos | 100 % | 100 % | 95 % |
| Mirar | 100 % | 100 % | 95 % |
| Error de puntería, percentil 95 del peor caso | 0,090 rad | 0,097 rad | 0,2 rad |
| Inclinación del tronco, percentil 95 del peor caso | 0,013 rad | 0,015 rad | 0,05 rad |
| Al mirar, giro del tronco, percentil 95 | 0,006 rad | 0,005 rad | 0,02 rad |

Datos: `results/training_point_and_look_marcha_brazos_b_hidden_{7.4,6.0}V.json`. Con esta marcha, `skills.py` sigue mandando brazos y cuello aparte cuando está parada: hace falta para señalar y mirar.

## Resultado anterior con `marcha_ciclo_c` (28 dic 2026): mirar fallaba a 7,4 V

**Señalar cumple a 7,4 y 6 V. Mirar cumple a 6 V, pero no a 7,4 V.** El robot anda 2 s, para otros 2 y entonces señala o mira; 64 robots por caso, ninguna caída, con los ángulos escondidos (`hidden`):

| | 7,4 V | 6 V | Límite |
|---|---|---|---|
| Señalar, el peor de los 8 casos | 98,4 % | 100 % | 95 % |
| **Mirar** | **82,8 %** | 98,4 % | 95 % |
| Error de puntería, percentil 95 del peor caso | 0,054 rad | 0,068 rad | 0,2 rad |
| Al mirar, giro del tronco, percentil 95 | 0,023 rad | 0,011 rad | 0,02 rad |
| Al mirar, movimiento de los pies, percentil 95 | 2,6 mm | 1,1 mm | 2 mm |

Una primera medida igual a 7,4 V dio 92,2 % en mirar: con 64 robots oscila, pero tampoco cumplía.

- **Causa: al parar después de andar, la marcha se queda con los brazos levantados**, unos 2,4 rad, en todos los robots y en las cuatro direcciones probadas (`results/training_stop_marcha_ciclo_c_7.4V.json`,
  `scripts/measure_stop.py`). Si empieza parada los deja a 0,6 rad. No depende de lo rápido que frene ni del punto del paso en que pare. El premio de postura de mjlab deja de empujar con los brazos tan lejos.
- **Arreglo provisional:** con la marcha parada, `skills.py` baja los brazos y se los enseña a la política en la postura de pie. El cuerpo se mueve entonces algo más, y por eso mirar no llega.
- **Arreglo de fondo:** castigar los brazos y el cuello fuera de sitio con orden cero (`DANNY_STILL_ARMS_WEIGHT`); es lo que llevan `marcha_brazos_a` y `marcha_brazos_b`.
- **Corrección:** las primeras medidas empezaban con el robot parado y daban que todo cumplía; no valían, porque en la realidad llega andando. En ellas, dejar que la marcha viera los ángulos reales hacía fallar
  mirar y la mayoría de los casos de señalar; no se ha repetido después de andar ni se guarda el fichero.
- **Sin comprobar:** señalar o mirar andando, con empujones, con los dos brazos a la vez, elegir los ángulos a partir de un punto visto por la cámara, y el robot real.

Datos: `results/training_point_and_look_marcha_ciclo_c_hidden_{7.4,6.0}V.json`. Vídeo de todo seguido: `results/videos/secuencia_movimientos.mp4`.
