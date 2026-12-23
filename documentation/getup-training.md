# Entrenamiento de levantarse (M2)

Solo en simulación; nada se ha probado en el robot real. Tarea `Mjlab-GetUp-Danny`, portada de la v1 (fase 4) al modelo de v2.

## Dónde está el código

- `training/src/danny_training/getup.py`: la tarea. El robot empieza tumbado (tronco girado 1,5 rad, boca abajo o boca arriba, guiñada al azar, articulaciones en cero más ruido), sin empujones ni terminación por caída. Recompensas: altura de la pelvis por inclinación del tronco, tronco vertical, pies apoyados con la pelvis arriba, quieto, pose de pie, rango de la acción y par de los servos. Con `DANNY_GETUP_ASSIST=1` hay una fuerza vertical en el tronco (0,8 del peso, constante hasta la iteración 500 y a 0 en la 2 500). `DANNY_PRONE_FRACTION` fija la fracción boca abajo.
- Adaptado al modelo de v2: sitio `pelvis` a la altura de las caderas (`robot.py`), pelvis de pie a 0,169 m (en la v1, 0,228 m), umbrales de altura de la v1 reescalados con ese cociente (de pie 0,148 m, avance 0,111 m, levantado 0,074 m), alturas de partida tumbado calculadas con las cajas de choque, masa 0,811 kg. Se quitó la penalización de pares de eslabones (en v2 el modelo no los define): **no hay choque entre brazos, piernas y tronco en la simulación**, así que la política puede apoyarse atravesando piezas; no se ha comprobado.
- `training/scripts/measure_getup.py` (mide), `record_getup_video.py` (vídeos), `export_policy_onnx.py` y `verify_policy_onnx.py` con `--task Mjlab-GetUp-Danny`.

## Criterio (mío, fijado después de ver las primeras cifras de 7,4 V, así que puede estar sesgado)

Con la aleatorización completa y sin ayuda: al menos el 95 % de los robots se levantan (de pie 3 s seguidos, pelvis ≥ 0,148 m, tronco ≤ 15°, dos pies, nada más tocando el suelo, ≤ 0,05 m/s) y al menos el 95 % no caen en los 5 s siguientes con la política de marcha `y` y orden cero, a 6, 6,6 y 7,4 V, desde boca abajo y boca arriba. M2 pide además ±10 % de masa y rozamiento de 0,5 a 1,2 (la aleatorización los incluye), y 8 de 10 intentos en el robot real.

## Corridas

| Corrida | Qué es | Resultado |
|---|---|---|
| `levantarse_a` | Desde cero, solo boca abajo, con ayuda vertical, etapa 1 de aleatorización, 3 000 its (`training/policies/levantarse_a_model_2999.pt`, `levantarse_a.onnx` verificado, error 5,7e-6) | **Cumple a 6,6 y 7,4 V, no a 6 V.** Ver abajo. |
| `levantarse_b` | Desde `levantarse_a`, sin ayuda, mitad y mitad, etapa 3 (fuerza del servo del 70 al 100 %), 3 000 its | En curso |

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

## Cómo repetirlo (desde `training/`)

```
DANNY_DR_STAGE=1 DANNY_PRONE_FRACTION=1.0 DANNY_GETUP_ASSIST=1 .venv/Scripts/train.exe Mjlab-GetUp-Danny --env.scene.num-envs 4096 --agent.max-iterations 3000 --agent.run-name levantarse_a
.venv/Scripts/python.exe scripts/measure_getup.py --checkpoint policies/levantarse_a_model_2999.pt --name levantarse_a_boca_abajo_7.4V --vin 7.4 [--prone-fraction 0.0]
.venv/Scripts/python.exe scripts/record_getup_video.py --checkpoint policies/levantarse_a_model_2999.pt --name levantarse_a --vin 7.4
```
