# Agacharse y sentarse en cuclillas (M3)

En este robot sentarse es ponerse en cuclillas con las plantas en el suelo ([robot-model.md](robot-model.md)), así que agacharse y sentarse son la misma
tarea: `Mjlab-Squat-Danny` (`training/src/danny_training/squat.py`). No se porta `sit.py` de la v1, que sentaba al robot en el suelo.

- **Orden:** una profundidad de 0 (de pie, rodilla 1,15 rad) a 1 (en cuclillas, rodilla 2,2), suavizada a 0,6 por segundo. En el robot hay que suavizarla igual.
- **Observaciones:** las 60 de levantarse más la profundidad (61). Acciones: 17.
- **Postura de referencia:** calculada con la cinemática del modelo. Se para en rodilla 2,2 y tobillo −1,0 para no trabajar contra los topes (2,4 y −1,05).
- **Choques:** se entrena y se mide con el choque completo del cuerpo (`DANNY_SELF_COLLISION=1`).

## Criterio (fijado el 26 dic 2026, antes de entrenar)

Secuencia: de pie, media profundidad, cuclillas y de pie otra vez, con la aleatorización completa y sin empujones. Al menos el **95 % de los robots** cumple en
el último segundo de **todas** las posturas: sin caer, error de rodilla de 0,1 rad o menos, tronco a 0,2 rad o menos, los dos pies en el suelo y nada más
tocándolo, y par medio de cada articulación de las piernas de como mucho el 66 % del bloqueo a 7,4 V y el 90 % a 6 V. Son los límites de
`analysis/check_motions.py`; el 95 % y el error de rodilla los pongo yo.

## Corridas

| Corrida | Qué cambia | Resultado |
|---|---|---|
| `cuclillas_a` | Desde cero, etapa 3 de aleatorización, 3 000 its (`training/policies/cuclillas_a_model_2999.pt`) | **Candidata: cumple a 7,4 y 6 V** |

## Resultado: `cuclillas_a` cumple (26 dic 2026)

256 robots por tensión: **el 100 % hace bien la secuencia entera a 7,4 y a 6 V** (`results/training_squat_cuclillas_a_{7.4,6.0}V.json`). ONNX en
`policies/cuclillas_a.onnx` (error máximo frente a PyTorch 1,1e-5, `results/training_onnx_cuclillas_a.json`) y vídeo en `results/videos/cuclillas_a.mp4`.

| Peor postura de la secuencia (percentil 95) | 7,4 V | 6 V | Límite |
|---|---|---|---|
| Error de rodilla | 0,048 rad | 0,056 rad | 0,1 |
| Inclinación del tronco (en cuclillas) | 0,188 rad | 0,189 rad | 0,2 |
| Par medio de la articulación más cargada, sobre el bloqueo | 32 % | 34 % | 66 % / 90 % |

- **Baja la pelvis 37 mm**, de 168 a 131 mm: es lo que dan las piernas con los pies planos. No llega a sentarse en el suelo.
- **La inclinación va cerca del límite** porque la postura de referencia ya se inclina 0,18 rad: el tobillo no da para más.
- **Con empujones** de ±0,12 m/s cada 3 a 6 s a 7,4 V, fuera del criterio, no cae ninguno y el 94,5 % cumple todo; el resto levanta un pie para recuperarse
  (`training_squat_cuclillas_a_empujones_7.4V.json`).
- **En el robot**, la orden de profundidad se suaviza a 0,6 por segundo y ángulo = postura de pie + 0,3 × acción. Sin probar allí. El paso desde y hacia la marcha necesita una mezcla de medio segundo ([transitions.md](transitions.md)).

## Cómo repetirlo (desde `training/`)

```
export PYTHONUTF8=1 DANNY_SELF_COLLISION=1
DANNY_DR_STAGE=3 .venv/Scripts/train.exe Mjlab-Squat-Danny --env.scene.num-envs 4096 --agent.max-iterations 3000 --agent.run-name cuclillas_a
.venv/Scripts/python.exe scripts/measure_squat.py --checkpoint policies/cuclillas_a_model_2999.pt --name cuclillas_a --vin 7.4 [--push-speed 0.12]
.venv/Scripts/python.exe scripts/record_squat_video.py --checkpoint policies/cuclillas_a_model_2999.pt --name cuclillas_a --vin 7.4
```
