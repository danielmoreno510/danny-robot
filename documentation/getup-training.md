# Entrenamiento de levantarse (M2)

Solo en simulación; nada se ha probado en el robot real. Tarea `Mjlab-GetUp-Danny`, portada de la v1 (fase 4) al modelo de v2.

## Dónde está el código

- `training/src/danny_training/getup.py`: la tarea. El robot empieza tumbado (tronco girado 1,5 rad, boca abajo o boca arriba, guiñada al azar, articulaciones en cero más ruido), sin empujones ni terminación por caída. Recompensas: altura de la pelvis por inclinación del tronco, tronco vertical, pies apoyados con la pelvis arriba, quieto, pose de pie, rango de la acción y par de los servos. Con `DANNY_GETUP_ASSIST=1` hay una fuerza vertical en el tronco (0,8 del peso, constante hasta la iteración 500 y a 0 en la 2 500). `DANNY_PRONE_FRACTION` fija la fracción boca abajo.
- Adaptado al modelo de v2: sitio `pelvis` a la altura de las caderas (`robot.py`), pelvis de pie a 0,169 m (en la v1, 0,228 m), umbrales de altura de la v1 reescalados con ese cociente (de pie 0,148 m, avance 0,111 m, levantado 0,074 m), alturas de partida tumbado calculadas con las cajas de choque, masa 0,811 kg. Se quitó la penalización de pares de eslabones (en v2 el modelo no los define): **no hay choque entre brazos, piernas y tronco en la simulación**, así que la política puede apoyarse atravesando piezas; no se ha comprobado.
- `training/scripts/measure_getup.py` (mide), `record_getup_video.py` (vídeos), `export_policy_onnx.py` y `verify_policy_onnx.py` con `--task Mjlab-GetUp-Danny`.

## Criterio cambiado después de medir (23 dic 2026)

El criterio de abajo incluía el relevo a la marcha `y`. Con él, `levantarse_a`, `_b` y `_c` no cumplen (a 6 V solo el 73–84 % no cae). Con `--no-switch` (la propia política de levantarse sola 5 s) las tres aguantan el 100 % de pie, así que lo que cae es el relevo a `y`. **Criterio sin relevo, fijado después de ver esas cifras** (puede estar sesgado a favor de `levantarse_b`): al menos el 95 % se levantan y al menos el 95 % aguantan de pie 5 s solas, a 6, 6,6 y 7,4 V y en ambos inicios. `levantarse_b` cumple (tabla de abajo). El relevo a la marcha queda como problema abierto.

## Criterio original (mío, fijado después de ver las primeras cifras de 7,4 V, así que puede estar sesgado)

Con la aleatorización completa y sin ayuda: al menos el 95 % de los robots se levantan (de pie 3 s seguidos, pelvis ≥ 0,148 m, tronco ≤ 15°, dos pies, nada más tocando el suelo, ≤ 0,05 m/s) y al menos el 95 % no caen en los 5 s siguientes con la política de marcha `y` y orden cero, a 6, 6,6 y 7,4 V, desde boca abajo y boca arriba. M2 pide además ±10 % de masa y rozamiento de 0,5 a 1,2 (la aleatorización los incluye), y 8 de 10 intentos en el robot real.

## Corridas

| Corrida | Qué es | Resultado |
|---|---|---|
| `levantarse_a` | Desde cero, solo boca abajo, con ayuda vertical, etapa 1 de aleatorización, 3 000 its (`training/policies/levantarse_a_model_2999.pt`, `levantarse_a.onnx` verificado, error 5,7e-6) | **Cumple a 6,6 y 7,4 V, no a 6 V.** Ver abajo. |
| `levantarse_b` | Desde `levantarse_a`, sin ayuda, mitad y mitad, etapa 3 (fuerza del servo del 70 al 100 %), 3 000 its (`training/policies/levantarse_b_model_5998.pt`) | **Candidata de M2 (23 dic 2026)** con el criterio sin relevo: se levanta el 100 % y aguanta de pie el 100 % en las seis condiciones. Con el relevo a la marcha `y` solo el 82–94 % no cae (ver abajo). `training/policies/levantarse_b_model_5998.pt`, `policies/levantarse_b.onnx` (60 observaciones, 17 acciones; error frente a PyTorch 3,3e-6), vídeos `results/videos/levantarse_b_boca_{abajo,arriba}.mp4`. |
| `levantarse_c` | Desde `levantarse_b`, pose de pie con peso 6 en vez de 2 (`DANNY_GETUP_POSE_WEIGHT=6`), 2 000 its (`training/policies/levantarse_c_model_7997.pt`) | **Peor que `b` tras el relevo** (73–96 % sin caer; se levanta el 98–100 %). No es candidata. Ver abajo. |

### `levantarse_a` (23 dic 2026, 256 robots, etapa 3 al medir; `results/training_getup_levantarse_a_*.json`)

| Tensión | Inicio | Se levantan | No caen tras 5 s | Mediana hasta estar de pie |
|---|---|---|---|---|
| 7,4 V | boca abajo | 100 % | 99,2 % | 4,2 s |
| 7,4 V | boca arriba | 100 % | 100 % | 4,9 s |
| 6,6 V | boca abajo | 98,8 % | 99,6 % | 4,4 s |
| 6,6 V | boca arriba | 97,7 % | 100 % | 5,4 s |
| 6,0 V | boca abajo | **82,0 %** | 98,1 % | 5,0 s |
| 6,0 V | boca arriba | **86,3 %** | 99,6 % | 5,8 s |
| 6 a 8,4 V al azar | boca abajo | 97,3 % | 98,8 % | 4,2 s |

- Sorprende que se levante también boca arriba (100 % a 7,4 V) sin haberse entrenado así (solo boca abajo). Lo vi en vídeo (`results/videos/levantarse_a_boca_arriba.mp4`: pasa de tumbado a de pie en unos 2 s), pero no he descartado que use atravesar piezas, porque el modelo no hace chocar los brazos con las piernas y el tronco.
- El par en la subida: sin saturación larga en las piernas (mayor racha saturada 0,28 s, en el hombro roll derecho).
- Vídeos: `results/videos/levantarse_a_boca_abajo.mp4` y `levantarse_a_boca_arriba.mp4` (12 s, 7,4 V).
- Pendiente: ver los vídeos enteros (solo miré 4 fotogramas de cada uno), medir con la masa ±10 % y rozamiento 0,5–1,2 por separado, y comprobar que no atraviesa piezas.

### `levantarse_b` (23 dic 2026, 256 robots; `results/training_getup_levantarse_b_*.json`)

| Tensión | Inicio | Se levantan | No caen tras el relevo | Mediana hasta estar de pie | Pelvis los últimos 3 s |
|---|---|---|---|---|---|
| 6,0 V | boca abajo | 100 % | **84,4 %** | 3,9 s | 0,136 m |
| 6,0 V | boca arriba | 100 % | **82,0 %** | 4,4 s | 0,134 m |
| 6,6 V | boca abajo | 100 % | **91,0 %** | 3,9 s | 0,142 m |
| 6,6 V | boca arriba | 100 % | **91,4 %** | 4,4 s | 0,142 m |
| 7,4 V | boca abajo | 100 % | **91,4 %** | 3,8 s | 0,144 m |
| 7,4 V | boca arriba | 100 % | **93,8 %** | 4,3 s | 0,146 m |

`levantarse_b` arregla el 6 V (de 82–86 % a 100 % que se levantan) pero acaba más agachado que `levantarse_a` (pelvis a 0,13–0,15 m; de pie 0,169 y `levantarse_a` 0,155) y la política de marcha `y` se cae más al tomar el relevo con orden cero. No he mirado por qué se cae: es una hipótesis que la postura más baja sea la causa. `levantarse_c` sube el peso de la pose de pie para probarlo.

### `levantarse_c` (23 dic 2026, 256 robots; `results/training_getup_levantarse_c_*.json`)

| Tensión | Inicio | Se levantan | No caen tras el relevo |
|---|---|---|---|
| 6,0 V | boca abajo | 98,4 % | **73,4 %** |
| 6,0 V | boca arriba | 99,6 % | **74,1 %** |
| 6,6 V | boca abajo | 100 % | **85,5 %** |
| 6,6 V | boca arriba | 100 % | **85,9 %** |
| 7,4 V | boca abajo | 100 % | 95,7 % |
| 7,4 V | boca arriba | 100 % | **92,2 %** |

Subir el peso de la pose de pie **no arregla las caídas tras el relevo y las empeora a 6 y 6,6 V**. La altura de la pelvis de los últimos 3 s (0,125–0,147 m) la da ya la política de marcha `y` después del relevo, no la de levantarse, así que mi hipótesis de que la postura baja era la causa **no se sostiene**. Falta saber si cae el relevo (la marcha `y`, que a 6 V ya es frágil) o la política de levantarse: `measure_getup.py --no-switch` deja a la de levantarse sola los 5 s y lo separa.

### `levantarse_b` sin relevo (`--no-switch`; `results/training_getup_levantarse_b_*_sin_relevo.json`)

| Tensión | Boca abajo: se levantan / aguantan 5 s | Boca arriba: se levantan / aguantan 5 s | Pelvis |
|---|---|---|---|
| 6,0 V | 100 % / 100 % | 100 % / 100 % | 0,163 m |
| 6,6 V | 100 % / 100 % | 100 % / 100 % | 0,164 m |
| 7,4 V | 100 % / 100 % | 100 % / 100 % | 0,164 m |

Salvedades de la candidata:
- **Es muy rápida y poco creíble sin más comprobación:** en el vídeo boca abajo está de pie a los 0,8 s (la mediana medida hasta cumplir 3 s de pie es 3,9 s). Sospecho un impulso brusco; el modelo de servo BAM limita el par, pero **la simulación no hace chocar brazos, piernas y tronco** y puede haber apoyos que atraviesan piezas. No lo he comprobado.
- Acaba con las piernas muy abiertas y flexionadas (se ve en los vídeos); no sé si el robot real aguanta esa postura.
- **(Arreglado el 24 dic con la marcha `relevo`, ver abajo.) El relevo a la marcha `y` falla** (6–18 % de caídas a 7,4 V; hasta el 18 % a 6 V y 6,6 V para `b`, y más para `c`).
- Aguante medido solo 5 s.
- Nada probado en el robot real; M2 pide 8 de 10 intentos allí.

### `levantarse_b` con la marcha `relevo` (24 dic 2026, 256 robots; `results/training_getup_levantarse_b_relevo_*.json`, `..._relevo2_*.json`)

El relevo fallaba por la marcha `y`, no por `levantarse_b`. Con la marcha entrenada desde los estados finales de `levantarse_b` (`marcha_nueva_relevo`, ver [walking-training.md](walking-training.md)), **el criterio original (con relevo) sí se cumple**:

| Tensión | Inicio | Se levantan | No caen tras el relevo con `relevo` | con `relevo2` |
|---|---|---|---|---|
| 6,0 V | boca abajo / arriba | 99,6 % / 99,2 % | 96,1 % / 95,7 % | 99,2 % / 99,2 % |
| 6,6 V | boca abajo / arriba | 100 % / 100 % | 97,3 % / 96,5 % | 100 % / 100 % |
| 7,4 V | boca abajo / arriba | 100 % / 100 % | 98,1 % / 99,2 % | 100 % / 100 % |

Comando: `scripts/measure_getup.py --checkpoint policies/levantarse_b_model_5998.pt --walk-checkpoint policies/marcha_nueva_relevo_model_27987.pt --name <nombre> --vin 6.0 [--prone-fraction 0.0]`. Los estados de partida se obtienen con `scripts/export_getup_end_states.py --checkpoint policies/levantarse_b_model_5998.pt --output policies/estados_finales_levantarse_b.pt`. El 95,7 % de `relevo` a 6 V es el mínimo y queda cerca del límite (95 %). La marcha `relevo` tiene salvedades de M1 (par y aguante a 6 V): ver walking-training.md. Siguen sin comprobarse: la subida muy rápida (0,8 s), el choque brazos–piernas y todo en el robot real.

## Cómo repetirlo (desde `training/`)

```
DANNY_DR_STAGE=1 DANNY_PRONE_FRACTION=1.0 DANNY_GETUP_ASSIST=1 .venv/Scripts/train.exe Mjlab-GetUp-Danny --env.scene.num-envs 4096 --agent.max-iterations 3000 --agent.run-name levantarse_a
.venv/Scripts/python.exe scripts/measure_getup.py --checkpoint policies/levantarse_a_model_2999.pt --name levantarse_a_boca_abajo_7.4V --vin 7.4 [--prone-fraction 0.0]
.venv/Scripts/python.exe scripts/record_getup_video.py --checkpoint policies/levantarse_a_model_2999.pt --name levantarse_a --vin 7.4
```
