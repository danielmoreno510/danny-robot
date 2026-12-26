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
| `cuclillas_a` | Desde cero, etapa 3 de aleatorización, 3 000 its | En cola |
