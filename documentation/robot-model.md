# Modelo de MuJoCo

**Estado, 6 de diciembre de 2026:** exportado del CAD y comprobado (paso 4.9), con la cabeza aún como una caja con su masa. Se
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
| La masa de cada cuerpo es la de `robot_design.py`, a 0,5 g o menos, y el total, la del presupuesto | **Cumple**: 813,8 g para 813,7 |
| Cada malla está en su sitio: su caja envolvente coincide con la de la pieza a 0,01 mm o menos | **Cumple**: 0,0 mm |
| Con los servos sujetando la postura cero, de pie 5 s, el tronco no baja más de 5 mm ni se inclina más de 0,05 rad | **Cumple**: baja 0,33 mm y se inclina 0,019 rad |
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
| Levantarse boca abajo | Al final, tronco a menos de 0,2 rad de la vertical, a la altura de pie (95 %) y solo los pies en el suelo, desde las 4 caídas | **Cumple**; con error al azar, 19 de 20 | **Cumple**; con error al azar, 14 de 20 |
| Girarse de boca arriba a boca abajo | Al final, el pecho a menos de 0,3 rad de mirar al suelo, desde las 4 caídas | **Cumple**; con error al azar, 20 de 20 | **Cumple**; con error al azar, 20 de 20 |
| Girarse y levantarse, seguidos | El de levantarse, empezando donde deja el giro, desde las 4 caídas | **Cumple**: 4 de 4 | **Cumple**: 4 de 4 |
| Levantarse boca arriba, sin girarse | El de levantarse | No se encontró: 0 de 4, y las dos semillas se quedan tumbadas | — |

Boca arriba no se incorpora: al doblar la cadera suben las piernas, que pesan menos que el tronco, y los brazos solo van 1 rad hacia
atrás. Girarse sale en pocas generaciones y con mucho margen; levantarse boca abajo, menos (19 y 14 de 20). La cadena, girarse y levantarse
seguidos, cumple en las cuatro caídas. Es tan justo que cada cambio pequeño del
modelo deja la de levantarse en 3 de 4 caídas y hay que buscarla de nuevo: al pasar la toma
medida al CAD (1,8 g más) y al separar el hombro 3 mm del tronco con los pasos de cable (0,6 g menos en el tronco); y al ensanchar 1 mm el paso
del cable de cadera yaw, que solo cambia las mallas (la masa del modelo es la de `robot_design.py`), y al colocar los componentes del tronco (1 g más y la masa repartida de otra manera; las piezas pesan con su malla, así que mover
medio milímetro el hueco de una tapa también cuenta), todo el 7 de diciembre. Con las guías de la batería (2,2 g más en el tronco)
las dos siguieron cumpliendo. Con los cambios del montaje (6,2 g menos en el tronco y las caderas, y 813 g en total) la de 6 V
quedó en 3 de 4, y la primera que se encontró de nuevo levantaba desde las cuatro caídas pero no desde donde deja el giro (1 de 4). Desde
entonces, al buscar levantarse, una semilla solo vale si también se levanta tras el giro guardado: a 6 V lo consiguió la cuarta. Con las
ranuras para meter los servos con sus bocinas (811 g) la cadena de 6 V bajó a 2 de 4, y se buscó de nuevo: lo consiguió la segunda.
Con la placa de caderas (814 g, 9 de diciembre) la de 6 V siguió cumpliendo y la de 7,4 V quedó en 3 de 4; se buscó de nuevo y lo
consiguió la primera semilla.

Cada secuencia sirve para la condición en la que se buscó: en cada una de las demás cambia una sola cosa. La de levantarse a 7,4 V
cumple en 2 de 4 caídas a 6 V, en 4 de 4 a 8,4 V (la batería llena) y en 3 o 4 de 4 con ±10 % de masa o rozamiento de 0,5 o 1,2;
la de 6 V, en 2 de 4 a 8,4 V y en 0 a 4 de 4 con ±10 % de masa o rozamiento de 0,5 o 1,2. La de girarse a 7,4 V aguanta todas
las condiciones menos 6 V (3 de 4); la de 6 V, todas menos 8,4 V (ninguna). Una secuencia fija sirve solo cerca de su tensión.

### Corriente por rama del bus

Cada pierna, cada brazo y el cuello van en una rama de la placa del bus, y toda su corriente pasa por el conector AMP 2.0 del primer
cable. Se mide en las simulaciones con la del modelo del servo: la del motor por el ciclo de trabajo, sin la electrónica del servo.
Criterio, fijado antes de medir: 2 A o menos en 1 s por rama (E, lo que aguanta un contacto de 2 mm de paso como el JST PH; el del
servo no tiene hoja de datos). Lo peor es girarse y levantarse seguidos (`results/get_up_chain.json` y `get_up_chain_6v.json`):

| Secuencia, tensión | Pierna: pico, en 1 s | Brazo: pico, en 1 s | Todos los servos: pico, en 1 s |
|---|---|---|---|
| La de 7,4 V, a 7,4 V | 2,21 A, 0,65 A | 1,83 A, 0,47 A | 4,61 A, 1,77 A |
| La de 7,4 V, a 8,4 V | 2,40 A, 0,68 A | 1,91 A, 0,47 A | 4,65 A, 1,76 A |
| La de 6 V, a 6 V | 1,64 A, 0,98 A | 1,38 A, 0,63 A | 3,91 A, 1,96 A |
| La de 6 V, a 8,4 V (no se levanta) | 2,30 A, 1,40 A | 1,94 A, 0,49 A | 5,10 A, 2,77 A |

**Cumple:** la rama más cargada lleva 1,40 A en 1 s, y los picos de 2,4 A duran menos. Sentarse, la patada, señalar y mirar se quedan
por debajo (`results/motions.json`: 0,23 A en 1 s por pierna, y 1,16 A de pico en el cuello al saltar a 1,4 rad). Sin comprobar: la
corriente real de los servos, si su firmware la limita, y lo que aguantan sus pistas entre las dos tomas; la política puede pedir más
que estas secuencias.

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
| Sentarse en cuclillas (rodilla 2,4, tobillo en su tope de −1,05) | El mismo | **Cumple**: 0,188 rad; en la espera, cadera al 12 %; bajando, rodilla al 22 % | **Cumple**: 0,189 rad; 14 % y 27 % |
| Patada: brazo de ese lado abierto, peso sobre el otro pie (cadera roll 0,28 rad), pie arriba y lanzado adelante (cadera −1,2) en 0,25 s | Acaba de pie, nada choca y el pie de la patada no toca el suelo | **Cumple**: 0,085 rad como mucho; cadera roll de apoyo al 31 % con el peso sobre un pie y al 60 % en el golpe | **Cumple**: 0,085 rad; 38 % y 74 % |
| Señalar con cada brazo: delante, delante y arriba, en diagonal y al lado | Tronco a menos de 0,05 rad, solo tocan las plantas, nada choca y uso en el límite | **Cumple** las 8: 0,008 rad; 6 % | **Cumple** las 8: 0,008 rad; 7 % |
| Mirar: el cuello salta a ±1,4 rad | En todo el movimiento, el tronco gira menos de 0,02 rad, los pies se mueven menos de 2 mm y el tronco se inclina menos de 0,05 rad | **Cumple**: 0,00006 rad y 0,002 mm | **Cumple**: 0,00005 rad y 0,001 mm |
| Empujón de 0,1 s en el tronco, de pie y sin realimentación (solo se informa) | — | Aguanta 0,22 N·s hacia delante, 0,11 hacia atrás y 0,32 de lado | 0,23, 0,11 y 0,32 |

En la patada, el pie sube 28,6 mm al levantarlo y 63,3 mm al patear. El cuello, al saltar, va saturado (más del 100 %): es lo que se
le pide, y no dice nada del par que sobra. Los pares sobran en lo demás: lo justo es el equilibrio. En cuclillas, el tobillo llega a
su tope y el tronco se inclina 0,188 rad para que el centro de masa quede sobre los pies, justo bajo el límite de 0,2. Hacia atrás
aguanta la mitad de empujón que hacia delante porque, de pie, el centro de masa queda 17,5 mm por detrás del centro de la planta. En la
patada, con el brazo de ese lado a cero, la cadera lo empujaba; y si el pie se apoyaba con el peso aún sobre el otro, el robot se iba
de lado. La patada abre el brazo y apoya el pie mientras el peso vuelve al centro. Todo eso lo corrige la política con la IMU.

## Qué no se ha comprobado

- La cabeza, el soporte de la Orange Pi, la electrónica pequeña y los cables son cajas o masas estimadas.
- Las cajas de choque son envolventes: más grandes que las piezas en algunos sitios (choques de más) y más pequeñas en otros, como el
  resalte de las bocinas o los tacos del tronco.
- Que mjlab cargue el modelo tal cual (lo hará el amigo al registrarlo).
- Caminar en este modelo: M1 se calculó con el modelo de cajas y las masas del CAD (`estimate_walking_loads.py`).
- Que la política haga M2 a M5 con realimentación, y recuperar un empujón dando un paso: fase 7.
- Que el sentido de giro de cada servo real del lado derecho coincida con el del modelo, que lo refleja: lo tendrá que fijar el
  programa del robot (pasos 6.6 y 8.2).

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
