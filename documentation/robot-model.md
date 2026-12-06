# Modelo de MuJoCo

**Estado, 6 de diciembre de 2026:** exportado del CAD y comprobado (etapa 2.3), con la cabeza aún como una caja con su masa. Se
regenera cada vez que cambia una pieza.

`analysis/export_robot_model.py` escribe `model/danny.xml` y las mallas de las piezas impresas en `model/meshes/` (OBJ, en mm). Todo sale
de la misma fuente que el CAD: los cuerpos y las articulaciones de `analysis/robot_design.py`, y las piezas de `analysis/printed_parts.py`.
Las cifras salen de `results/robot_model.json`.

## Qué lleva

- **Cuerpos y articulaciones:** los de la arquitectura ([architecture.md](architecture.md)): tronco con base libre, 6 articulaciones por
  pierna, 2 por brazo y el cuello, con sus ejes y rangos.
- **Lo que se ve y pesa:** las piezas impresas, con la masa y la inercia de su volumen en PETG (la suela, en TPU); las cajas de los
  servos (24 g cada una); la batería y la Orange Pi con disipador en su sitio. Lo demás de cada cuerpo va en una caja con la masa que le
  falta para ser la de `robot_design.py`: en el tronco, la electrónica pequeña, los cables y los tornillos (E, en el centro del tronco);
  en la cabeza, la carcasa, la cámara y el audio (E).
- **Choques:** las cajas envolventes de `check_servo_layout.py`, en el grupo 3, que el visor oculta. Las mallas no chocan: MuJoCo usa su
  envolvente convexa, que rellenaría las U. Choca todo con todo, también padre con hijo.
- **Actuadores:** servos de posición equivalentes al HD-1910 a 7,4 V con la ganancia de firmware 32: 4,0 N·m/rad, bloqueo de 0,75 N·m,
  freno eléctrico y rozamiento base del modelo medido ([servo-hd1910.md](servo-hd1910.md)). Sirven para verlo y probar posturas; el
  entrenamiento usa el modelo BAM completo, con el rozamiento que crece con la carga (`analysis/hd1910.py`).

## Criterios

| Criterio | Resultado |
|---|---|
| La masa de cada cuerpo es la de `robot_design.py`, a 0,5 g o menos, y el total, la del presupuesto | **Cumple**: 813,8 g para 813,5 |
| Cada malla está en su sitio: su caja envolvente coincide con la de la pieza a 0,01 mm o menos | **Cumple**: 0,0 mm |
| Con los servos sujetando la postura cero, de pie 5 s, el tronco no baja más de 5 mm ni se inclina más de 0,05 rad | **Cumple**: baja 0,32 mm y se inclina 0,021 rad |
| Al final solo tocan el suelo las dos plantas, y nada más se toca | **Cumple** |

## Qué no se ha comprobado

- La cabeza, el soporte de la Orange Pi, la electrónica pequeña y los cables son cajas o masas estimadas.
- Las cajas de choque son envolventes: más grandes que las piezas en algunos sitios (choques de más) y más pequeñas en otros, como el
  resalte de las bocinas o los tacos del tronco.
- Que mjlab cargue el modelo tal cual (lo hará el amigo al registrarlo).
- Caminar, levantarse y lo demás: es la etapa 3.

## Cómo reproducirlo

Exportarlo y comprobarlo (unos segundos):

```bash
.venv/bin/python analysis/export_robot_model.py
```

Verlo en el visor, de pie, con los servos sujetando la postura cero (en el panel de la derecha se mueven las articulaciones con los
controles):

```bash
.venv/bin/python -m mujoco.viewer --mjcf=model/danny.xml
```
