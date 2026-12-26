# Plan del proyecto

Fuente de verdad del estado. El proyecto va en ocho fases, cada una con sus pasos. Cada paso tiene su criterio, fijado antes de
hacerlo; cada fase termina en una puerta: lo que tiene que cumplirse para pasar a la siguiente. Una fase termina con implementación,
validación reproducible, documentación y una auditoría independiente. Las fases 6 a 8 se solapan: el amigo entrena (7) mientras el
dueño imprime y monta (6 y 8). **Nada se compra sin aprobación del dueño.**

Fase actual: **4, CAD**. La puerta para imprimir las piernas y el tronco se cumple en el CAD (7 de diciembre); lo siguiente es
la pieza de prueba (6.1), y en paralelo la cabeza (4.10) cuando estén la Orange Pi y la cámara.

## Fase 1: investigación

| Paso | Trabajo | Estado |
|---|---|---|
| 1.1 | Referencias: XGO-Duck (mismo servo, código Apache 2.0, piezas sin licencia: no se copian) y Microduck (objetivo de movimiento) | Hecho |
| 1.2 | Servo HD-1910 medido en el banco: curva par-velocidad, medidas físicas y modelo BAM | Hecho ([servo-hd1910.md](documentation/servo-hd1910.md)) |

**Puerta:** el servo está medido y su modelo reproduce el banco (`evaluate_servo_model.py`). Cumplida.

## Fase 2: definición

| Paso | Trabajo | Estado |
|---|---|---|
| 2.1 | Requisitos y criterios: movimiento (M1 a M5), autonomía, visión y conversación | Hecho: aprobados el 6 de diciembre de 2026 ([requirements.md](documentation/requirements.md)) |

**Puerta:** requisitos aprobados por el dueño. Cumplida.

## Fase 3: diseño

| Paso | Trabajo | Estado |
|---|---|---|
| 3.1 | Estimación con un modelo de cajas: marcha y levantarse | Hecho el 6 de diciembre: M1 cumple, y M2 es posible boca abajo, sin robustez (E) |
| 3.2 | Arquitectura: medidas, masas, piezas, electrónica, cableado y presupuesto, con números para cada articulación | Hecho: aprobada el 6 de diciembre con brazos de 13 cm ([architecture.md](documentation/architecture.md)): 809 g (E), M1 cumple, 21 min de batería (E) |

**Puerta:** arquitectura aprobada por el dueño. Cumplida.

## Fase 4: CAD (actual)

Las piezas se dibujan por scripts (`analysis/printed_parts.py`; en Fusion con el complemento DannyBridge y
`analysis/run_fusion_script.py`). Las STL para imprimir salen de Python.

| Paso | Trabajo | Estado |
|---|---|---|
| 4.1 | Los 17 servos colocados sin choques, cada articulación en todo su rango | Hecho (`check_servo_layout.py`, `BuildServoLayout`) |
| 4.2 | Piezas de la pierna, el tronco (tubo y dos tapas), el hombro y el brazo, sin choques en todo el recorrido | Hecho (`check_printed_parts.py`, [printed-parts.md](documentation/printed-parts.md)) |
| 4.3 | Recorrido y largo de cada cable | Hecho salvo cadera pitch → tobillo pitch, que pide uno de 16 cm o más (`check_cable_routes.py`) |
| 4.4 | Interior del tronco: batería en guías, componentes con cinta de espuma, corriente por rama del bus | Hecho con medidas de tienda (E); la rama más cargada lleva 1,40 A en 1 s, para 2 A (E) |
| 4.5 | Montable: cada tornillo se puede atornillar en algún orden de montaje | Hecho el 7 de diciembre: con un destornillador de Ø3,5 × 50 mm (E), los 112 tornillos del lado izquierdo y del tronco (el derecho es simétrico) tienen un orden. Para ello cambiaron el bloque de cadera, el de tobillo, el tubo y la tapa trasera ([printed-parts.md](documentation/printed-parts.md), `plan_assembly.py`) |
| 4.6 | Montable: cada servo entra en su sitio, y los brazos de cada U se abren lo bastante para meterlo con sus bocinas | Hecho en el mismo orden: cada servo entra con sus bocinas puestas (no se desmontan), deslizando entre sus dos placas por una ranura del ancho de la bocina, y la segunda pierna entra entera por detrás. Supone que una U se abre 1 mm (E, se ve en el paso 6.1) |
| 4.7 | Guía de montaje: ID de cada servo, cable de cada unión, tornillos y orden | Hecho: [assembly.md](documentation/assembly.md), sin probar con piezas |
| 4.8 | Orientación de impresión de cada pieza | Hecho (`choose_print_orientation.py`) |
| 4.9 | Exportar a MuJoCo | Hecho: `export_robot_model.py` escribe `model/danny.xml` ([robot-model.md](documentation/robot-model.md)). Se repite al cambiar una pieza, con la fase 5.2 |
| 4.10 | Cabeza, con el soporte de la Orange Pi y la cámara | Pendiente: espera a tener la Orange Pi y la cámara |
| 4.11 | Piezas en Fusion, para verlas | Pendiente (`BuildPrintedParts`) |

**Puerta para imprimir las piernas y el tronco:** 4.1 a 4.9 hechas, con el modelo regenerado y 5.2 cumpliendo con él. Cumplida el 7 de diciembre.

**Puerta de la fase:** robot completo, cabeza incluida, sin choques y montable, con tornillos y cables comprobados, y masa estimada de
0,9 kg o menos (objetivo 0,8). Con todo dibujado salvo la cabeza, 811 g.

## Fase 5: simulación en MuJoCo

| Paso | Trabajo | Estado |
|---|---|---|
| 5.1 | Modelo desde el CAD, con colisiones entre eslabones y el servo medido (`analysis/hd1910.py`) | Hecho el 6 de diciembre: `model/danny.xml` con los servos BAM de `hd1910.Servos`; el lado derecho gira en espejo |
| 5.2 | Comprobar M1, y que M2 a M5 son posibles con los rangos y pares; M2 con brazos de 13 cm es el riesgo principal | Hecho. M1 cumple con las masas del CAD, en el modelo de cajas (`results/walking_loads.json`). M2 posible, con poco margen sin realimentación: se levanta boca abajo y se gira desde boca arriba; las dos seguidas, 4 de 4 caídas a las dos tensiones. M3 a M5 posibles a 7,4 y 6 V: en las posturas sostenidas, servos al 39 % como mucho; en el golpe de la patada, al 74 % ([robot-model.md](documentation/robot-model.md)) |
| 5.3 | Modelo de entrenamiento para mjlab | Pendiente: lo hace el amigo al registrar `model/danny.xml` ([training-setup.md](documentation/training-setup.md)) |

**Puerta:** M1 cumple en el modelo del CAD, y M2 a M5 son posibles. Cumplida para lo dibujado; se repite al cambiar una pieza.

## Fase 6: imprimir y montar las piernas y el tronco

| Paso | Trabajo | Estado |
|---|---|---|
| 6.1 | Pieza de prueba (muslo, que lleva una U y una placa con ranura) con dos servos: holguras de 0,5 mm (E), la caja deslizando con sus bocinas por las ranuras, la U abriéndose al meter el servo y los tornillos M2 × 5 y × 6 | Pendiente |
| 6.2 | Largo de los tornillos | Hecho el 7 de diciembre: del kit del dueño, con la rosca que funcionó en el robot anterior ([printed-parts.md](documentation/printed-parts.md)) |
| 6.3 | Comprar lo que falte, con aprobación: 4 servos, 2 cables de 16 cm o más, y la batería y la electrónica del tronco | Pendiente |
| 6.4 | ID y cero de cada servo antes de atornillarlo | Pendiente |
| 6.5 | Imprimir y montar las piernas y el tronco; pesar cada sección y pasarla al modelo | Pendiente |
| 6.6 | Programa básico: leer y mover cada articulación, comprobar su sentido y su rango, con el robot sujeto | Pendiente |

**Puerta:** piernas y tronco montados, cada articulación se mueve en todo su rango en el sentido del modelo, y el modelo lleva las
masas medidas.

## Fase 7: aprendizaje por refuerzo (el amigo, en paralelo con las fases 6 y 8)

| Paso | Trabajo | Estado |
|---|---|---|
| 7.1 | Preparar la RTX 3080 Ti con mjlab ([training-setup.md](documentation/training-setup.md)) | Hecho: entrena en una RTX 3080 Ti con mjlab y RSL-RL |
| 7.2 | Caminar en todas direcciones (M1) | En curso, solo en simulación ([walking-training.md](documentation/walking-training.md)): `k` cumple adelante, atrás, quieto, el par y el aguante, **pero cruza los pies al andar (imposible en el robot real, sin confirmar)**; `s`, que no los cruza, cumple adelante (a 7,4 V), quieto, el par y el aguante con empujones de 0,12 m/s a 7,4 y 6 V, y se queda en el 85 % de atrás, 86 % de giro y lateral 0,012–0,014 de 0,03 m/s. **Comprobado el 22 dic: `k` no es realizable (las piernas se atraviesan hasta 28 mm) y `s` se atraviesa más de 5 mm en atrás y lateral.** Entrenada con el choque entre piernas (`x`, `y`) sí es realizable (0 % de pasos con más de 5 mm), pero con lateral 0,002 m/s y giro 0,19–0,26 rad/s: **decisión del 23 dic: se acepta la lateral y el giro bajos (sin cumplir M1 en esos dos movimientos) y se sigue con M2; la candidata de M1 es `y` (ONNX y vídeos hechos; cumple a 7,4 V quieto, adelante, par y aguante de 300 s con empujones de 0,12 m/s; a 6 V no aguanta los 300 s ni llega al 90 % de la velocidad); variantes con cajas más pequeñas (`z`, `z2`) no mejoran. Se confirmará con el dueño del diseño (Daniel)** |
| 7.3 | Levantarse (M2) | **Candidata `levantarse_g` (26 dic): cumple el criterio en simulación** ([getup-training.md](documentation/getup-training.md)): se levanta el 98–100 % boca abajo y boca arriba a 6, 6,6 y 7,4 V, no cae el 99–100 % al pasar a la marcha y acaba en la postura de pie. `levantarse_b` queda retirada: atravesaba sus piezas. Falta el robot real (8 de 10) y mirar si el golpe entre los servos de cadera y tobillo de una misma pierna, al subir, los daña |
| 7.4 | Sentarse, agacharse, patada, empujones, señalar y mirar (M3 a M5) | En curso, solo en simulación. Agacharse y sentarse en cuclillas, una sola tarea ([squat-training.md](documentation/squat-training.md)): **candidata `cuclillas_a`, cumple al 100 % a 7,4 y 6 V**; la patada con el pie derecho ([kick-training.md](documentation/kick-training.md)): **candidata `patada_a`, cumple el 98 % a 7,4 V y el 99 % a 6 V**; los empujones los recupera la marcha y `relevo` **no cumple** 0,32 N·s hacia atrás ni a la derecha ([push-recovery.md](documentation/push-recovery.md)). Falta señalar y mirar |
| 7.5 | Afinar con las masas y medidas del robot montado | Pendiente |

**Puerta:** políticas robustas a la aleatorización de dominio: tensión de 6 a 8,4 V, masa ±10 % y rozamiento.

## Fase 8: terminar el montaje y probar

| Paso | Trabajo | Estado |
|---|---|---|
| 8.1 | Montar los brazos, la cabeza, la Orange Pi y la cámara | Pendiente |
| 8.2 | Programa del robot: bucle de 50 Hz, ONNX, paro de seguridad y batería | Pendiente |
| 8.3 | De sujeto a libre: postura, marcha y levantarse | Pendiente |
| 8.4 | Visión a bordo (R3) y conversación (R4) | Pendiente |
| 8.5 | Comprobar todos los requisitos | Pendiente |

**Puerta:** todos los requisitos obligatorios cumplen en el robot.
