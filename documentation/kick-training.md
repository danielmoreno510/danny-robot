# Patada (M3)

Tarea `Mjlab-Kick-Danny` (`training/src/danny_training/kick.py`), solo con el pie derecho. Al recibir la orden, el robot pasa el peso al pie izquierdo, levanta
el derecho, lo lanza hacia delante en 0,25 s y vuelve a quedarse de pie; dura 4,6 s. La referencia usa las fases de `analysis/check_motions.py`, pero parte de la
postura de pie de la marcha (rodilla 1,15 rad). En la cinemática, el pie llega 104 mm por delante del de apoyo y ninguna caja de choque se solapa en los 12
instantes mirados.

- **Observaciones:** la fase de la patada (0 a 1) y si está en curso, más las de la marcha sin el reloj. Acciones: 17.
- **Choques:** se entrena y se mide con el choque completo del cuerpo (`DANNY_SELF_COLLISION=1`).

## Criterio (fijado el 26 dic 2026, antes de entrenar)

A 6 y 7,4 V, con la aleatorización completa y sin empujones, al menos el **95 % de los robots**: no cae, no toca el suelo con el pie que patea entre el pie
recogido y el final del golpe, adelanta ese pie 60 mm o más respecto al de apoyo, solo apoya las plantas y acaba con los dos pies en el suelo y el tronco a 0,2 rad
o menos (media del último segundo). Los límites de contacto e inclinación son los de `check_motions.py`; los 60 mm y el 95 % los pongo yo. La velocidad del pie se anota sin exigirla.

**Aclaración del 26 dic, antes de la medida oficial:** los contactos que no son de las plantas se cuentan desde la orden de patear. En una medida intermedia el 80 % de
los robots fallaba solo porque, en la primera décima de segundo, el robot cae 1 mm al colocarlo y la montura del pie roza el suelo.

## Corridas

| Corrida | Qué cambia | Resultado |
|---|---|---|
| `patada_a` | Desde cero, etapa 3 de aleatorización, 3 000 its (`training/policies/patada_a_model_2999.pt`) | **Candidata: cumple a 7,4 y 6 V** |

## Resultado: `patada_a` cumple (27 dic 2026)

256 robots por tensión (`results/training_kick_patada_a_{7.4,6.0}V.json`). ONNX en `policies/patada_a.onnx` (error máximo frente a PyTorch 3,8e-5,
`results/training_onnx_patada_a.json`) y vídeo con dos patadas en `results/videos/patada_a.mp4`.

| | 7,4 V | 6 V | Criterio |
|---|---|---|---|
| **Cumplen todo** | **98,0 %** | **99,2 %** | 95 % |
| No caen | 100 % | 100 % | |
| Pie de la patada en el aire durante el golpe | 100 % | 100 % | |
| Solo apoyan las plantas | 98,0 % | 99,2 % | |
| Avance del pie, mediana (percentil 5) | 105 mm (102) | 103 mm (100) | 60 mm |
| Velocidad máxima del pie hacia delante, mediana | 0,73 m/s | 0,66 m/s | solo se anota |

- **Los pocos que fallan** rozan el suelo con una pieza que no es la planta; no se ha mirado cuál ni cuándo.
- **Sin comprobar:** patear un objeto (no hay pelota en la simulación), con empujones, y el robot real. El paso desde y hacia la marcha cumple ([transitions.md](transitions.md)).
- **Solo con el pie derecho.** Para el izquierdo hay que reflejar la política o entrenar otra.
- **En el robot:** la orden es la fase (0 a 1 en 4,6 s) y si está en curso; ángulo = postura de pie + 0,3 × acción.

## Cómo repetirlo (desde `training/`)

```
export PYTHONUTF8=1 DANNY_SELF_COLLISION=1
DANNY_DR_STAGE=3 .venv/Scripts/train.exe Mjlab-Kick-Danny --env.scene.num-envs 4096 --agent.max-iterations 3000 --agent.run-name patada_a
.venv/Scripts/python.exe scripts/measure_kick.py --checkpoint policies/patada_a_model_2999.pt --name patada_a --vin 7.4
.venv/Scripts/python.exe scripts/record_kick_video.py --checkpoint policies/patada_a_model_2999.pt --name patada_a --vin 7.4
```
