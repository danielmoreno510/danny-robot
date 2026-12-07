# Modelo de MuJoCo

**Estado, 6 de diciembre de 2026:** exportado del CAD y comprobado (etapa 2.3), con la cabeza aún como una caja con su masa. Se
regenera cada vez que cambia una pieza.

`analysis/export_robot_model.py` escribe `model/danny.xml` y las mallas de las piezas impresas en `model/meshes/` (OBJ, en mm). Todo sale
de la misma fuente que el CAD: los cuerpos y las articulaciones de `analysis/robot_design.py`, y las piezas de `analysis/printed_parts.py`.
Las cifras salen de `results/robot_model.json`.

## Qué lleva

- **Cuerpos y articulaciones:** los de la arquitectura ([architecture.md](architecture.md)): tronco con base libre, 6 articulaciones por
  pierna, 2 por brazo y el cuello, con sus ejes y rangos. En el lado derecho, roll y yaw llevan el eje al revés: un mismo ángulo da
  el movimiento en espejo en los dos lados.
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
| La masa de cada cuerpo es la de `robot_design.py`, a 0,5 g o menos, y el total, la del presupuesto | **Cumple**: 815,4 g para 815,3 |
| Cada malla está en su sitio: su caja envolvente coincide con la de la pieza a 0,01 mm o menos | **Cumple**: 0,0 mm |
| Con los servos sujetando la postura cero, de pie 5 s, el tronco no baja más de 5 mm ni se inclina más de 0,05 rad | **Cumple**: baja 0,32 mm y se inclina 0,021 rad |
| Al final solo tocan el suelo las dos plantas, y nada más se toca | **Cumple** |

## Levantarse (M2)

`analysis/search_get_up.py` busca secuencias fijas, sin realimentación, con los servos BAM del HD-1910. No es como se levantará el
robot, que lo hará la política, sino la prueba de que los brazos de 13 cm, los rangos y el par bastan. Una secuencia fija queda
fácilmente al filo: las primeras que se encontraron fallaban con el robot apenas girado sobre el suelo o con sus ángulos redondeados.
Por eso cada intento se juega desde cuatro caídas casi iguales, tres de ellas con un error fijo de unos 0,02 rad en los ángulos
objetivo. Como la búsqueda se ajusta a esas cuatro, el margen se mide aparte: 20 intentos con un error al azar de 0,02 rad, distinto
en cada servo. Las cifras salen de `results/get_up_*.json`.

| Tarea | Criterio | Buscada a 7,4 V | Buscada a 6 V |
|---|---|---|---|
| Levantarse boca abajo | Al final, tronco a menos de 0,2 rad de la vertical, a la altura de pie (95 %) y solo los pies en el suelo, desde las 4 caídas | **Cumple**; con error al azar, 4 de 20 | **Cumple**; con error al azar, 6 de 20 |
| Girarse de boca arriba a boca abajo | Al final, el pecho a menos de 0,3 rad de mirar al suelo, desde las 4 caídas | **Cumple**; con error al azar, 20 de 20 | **Cumple**; con error al azar, 19 de 20 |
| Girarse y levantarse, seguidos | El de levantarse, empezando donde deja el giro, desde las 4 caídas | **No cumple**: 2 de 4 | **No cumple**: 2 de 4 |
| Levantarse boca arriba, sin girarse | El de levantarse | No se encontró: 0 de 4, y las dos semillas se quedan tumbadas | — |

Boca arriba no se incorpora: al doblar la cadera suben las piernas, que pesan menos que el tronco, y los brazos solo van 1 rad hacia
atrás. Girarse sale en pocas generaciones y con mucho margen; levantarse boca abajo tiene poco (4 y 6 de 20), y por eso la cadena falla en
alguna caída. Es tan justo que, al pasar la toma medida al CAD (7 de diciembre, 1,8 g más en 815), la secuencia anterior bajó a 3
de 4 caídas y hubo que buscarla de nuevo.

Cada secuencia sirve para la condición en la que se buscó: en cada una de las demás cambia una sola cosa. La de levantarse a 7,4 V
cumple en ninguna caída a 6 V y en 1 o 2 de 4 con ±10 % de masa o rozamiento de 0,5 o 1,2; la de 6 V, en 2 o 3 de 4 con ±10 % de
masa o rozamiento de 0,5 o 1,2. Las de girarse aguantan todas las condiciones.

**Conclusión:** M2 es posible. Existe, a 7,4 V y a 6 V, una secuencia que levanta al robot boca abajo y otra que lo gira desde boca
arriba, así que los brazos, los rangos y el par bastan. Pero el margen sin realimentación es pequeño. Aguantar errores y todas las
condiciones a la vez, con lo que mide la IMU, es trabajo de la política (M2 pide 6 V, ±10 % de masa y rozamiento de 0,5 a 1,2).

## Sentarse, agacharse, patada, empujón, señalar y mirar (M3 a M5)

`analysis/check_motions.py` prueba cada movimiento generado, sin realimentación, a 7,4 V y a 6 V, con los criterios fijados en el
script antes de ejecutarlo. El uso de un servo se mide como en M1: par de carga más rozamiento, entre el par disponible a esa
velocidad. En las posturas que se mantienen tiene un límite del 66 % a 7,4 V y del 90 % a 6 V; el más alto en cualquier fase solo se
informa. Las cifras salen de `results/motions.json`.

| Movimiento | Criterio | 7,4 V | 6 V |
|---|---|---|---|
| Agacharse: media sentadilla (rodilla 1,2 rad) | Tronco a menos de 0,2 rad, solo tocan las plantas, nada choca y uso en la espera en el límite | **Cumple**: 0,04 rad; en la espera, rodilla al 18 % | **Cumple**: 0,05 rad; rodilla al 22 % |
| Sentarse en cuclillas (rodilla 2,4, tobillo en su tope de −1,05) | El mismo | **Cumple**: 0,195 rad; en la espera, cadera al 12 %; bajando, rodilla al 21 % | **Cumple**: 0,196 rad; 14 % y 27 % |
| Patada: brazo de ese lado abierto, peso sobre el otro pie (cadera roll 0,28 rad), pie arriba y lanzado adelante (cadera −1,2) en 0,25 s | Acaba de pie, nada choca y el pie de la patada no toca el suelo | **Cumple**: 0,085 rad como mucho; cadera roll de apoyo al 31 % con el peso sobre un pie y al 60 % en el golpe | **Cumple**: 0,084 rad; 38 % y 75 % |
| Señalar con cada brazo: delante, delante y arriba, en diagonal y al lado | Tronco a menos de 0,05 rad, solo tocan las plantas, nada choca y uso en el límite | **Cumple** las 8: 0,009 rad; 6 % | **Cumple** las 8: 0,009 rad; 7 % |
| Mirar: el cuello salta a ±1,4 rad | En todo el movimiento, el tronco gira menos de 0,02 rad, los pies se mueven menos de 2 mm y el tronco se inclina menos de 0,05 rad | **Cumple**: 0,00006 rad y 0,002 mm | **Cumple**: 0,00005 rad y 0,001 mm |
| Empujón de 0,1 s en el tronco, de pie y sin realimentación (solo se informa) | — | Aguanta 0,22 N·s hacia delante, 0,11 hacia atrás y 0,32 de lado | 0,23, 0,11 y 0,32 |

En la patada, el pie sube 28,5 mm al levantarlo y 63,3 mm al patear. El cuello, al saltar, va saturado (más del 100 %): es lo que se
le pide, y no dice nada del par que sobra. Los pares sobran en lo demás: lo justo es el equilibrio. En cuclillas, el tobillo llega a
su tope y el tronco se inclina 0,195 rad para que el centro de masa quede sobre los pies, justo bajo el límite de 0,2. Hacia atrás
aguanta la mitad de empujón que hacia delante porque, de pie, el centro de masa queda 17,9 mm por detrás del centro de la planta. En la
patada, con el brazo de ese lado a cero, la cadera lo empujaba; y si el pie se apoyaba con el peso aún sobre el otro, el robot se iba
de lado. La patada abre el brazo y apoya el pie mientras el peso vuelve al centro. Todo eso lo corrige la política con la IMU.

## Qué no se ha comprobado

- La cabeza, el soporte de la Orange Pi, la electrónica pequeña y los cables son cajas o masas estimadas.
- Las cajas de choque son envolventes: más grandes que las piezas en algunos sitios (choques de más) y más pequeñas en otros, como el
  resalte de las bocinas o los tacos del tronco.
- Que mjlab cargue el modelo tal cual (lo hará el amigo al registrarlo).
- Caminar en este modelo: M1 se calculó con el modelo de cajas y las masas del CAD (`estimate_walking_loads.py`).
- Que la política haga M2 a M5 con realimentación, y recuperar un empujón dando un paso: etapa 4.
- Que el sentido de giro de cada servo real del lado derecho coincida con el del modelo, que lo refleja: lo tendrá que fijar el
  programa del robot (etapa 5.2).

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

Volver a evaluar las secuencias de levantarse guardadas, sin buscar (menos de un minuto), y a 6 V:

```bash
.venv/bin/python analysis/search_get_up.py --evaluate
```

```bash
.venv/bin/python analysis/search_get_up.py roll prone --evaluate --volts 6
```

Ver levantarse boca abajo en el visor (`roll` para girarse; en macOS, con mjpython):

```bash
.venv/bin/mjpython analysis/search_get_up.py prone --show
```

Comprobar M3 a M5 (unos 15 s):

```bash
.venv/bin/python analysis/check_motions.py
```
