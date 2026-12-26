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

## Corridas

| Corrida | Qué cambia | Resultado |
|---|---|---|
| `patada_a` | Desde cero, etapa 3 de aleatorización, 3 000 its | En cola |
