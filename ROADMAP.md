# Plan del proyecto

Fuente de verdad del estado de cada etapa. Una etapa termina con implementación, validación reproducible, documentación y una
auditoría independiente. **Nada se compra sin aprobación del dueño.**

## Etapa 1: requisitos

| Paso | Trabajo | Estado |
|---|---|---|
| 1.1 | Requisitos y criterios | Hecho: aprobados el 6 de diciembre de 2026 ([requirements.md](documentation/requirements.md)) |
| 1.2 | Servo medido en el banco | Hecho ([servo-hd1910.md](documentation/servo-hd1910.md)) |
| 1.3 | Estimación con un modelo de cajas: marcha y levantarse | Hecho el 6 de diciembre: M1 cumple, y M2 es posible boca abajo, sin robustez (E) |

## Etapa 2: diseño en Autodesk Fusion (actual)

| Paso | Trabajo | Estado |
|---|---|---|
| 2.1 | Arquitectura: medidas, masas, piezas, electrónica, cableado y presupuesto, con números para cada articulación | Hecho: aprobada el 6 de diciembre con brazos de 13 cm ([architecture.md](documentation/architecture.md)): 809 g (E), M1 cumple, 21 min de batería (E). Con todo dibujado salvo la cabeza, 815 g |
| 2.2 | CAD por scripts (complemento DannyBridge y `analysis/run_fusion_script.py`), con barrido de rangos sin choques | En curso: los 17 servos y sus soportes colocados sin choques, con cajas (`check_servo_layout.py`, `BuildServoLayout`); las piezas de la pierna, el tronco (tubo y dos tapas), el hombro y el brazo dibujadas y comprobadas con su forma real (`check_printed_parts.py`, `BuildPrintedParts`, [printed-parts.md](documentation/printed-parts.md)); salidas de cable de las tomas con la toma medida; faltan la cabeza, el soporte de la Orange Pi y el recorrido de los cables |
| 2.3 | Exportar a MJCF | Hecho el 6 de diciembre, con la cabeza como caja: `export_robot_model.py` escribe `model/danny.xml`; masa, sitio de las mallas y de pie 5 s cumplen ([robot-model.md](documentation/robot-model.md)). Se regenera al cambiar una pieza |

**Puerta:** robot completo sin choques y montable, con tornillos y cables comprobados, y masa estimada de 0,9 kg o menos (objetivo 0,8).

## Etapa 3: modelo en MuJoCo

| Paso | Trabajo | Estado |
|---|---|---|
| 3.1 | Modelo desde el CAD, con colisiones entre eslabones y el servo medido (`analysis/hd1910.py`) | Hecho el 6 de diciembre: `model/danny.xml` (2.3) con los servos BAM de `hd1910.Servos`; el lado derecho gira en espejo |
| 3.2 | Comprobar M1, y que M2 a M5 son posibles con los rangos y pares; M2 con brazos de 13 cm es el riesgo principal | Hecho el 6 de diciembre. M1 cumple con las masas del CAD, en el modelo de cajas (`results/walking_loads.json`). M2 posible, con poco margen sin realimentación: se levanta boca abajo y se gira desde boca arriba; las dos seguidas, 2 de 4 caídas. M3 a M5 posibles a 7,4 y 6 V: en las posturas sostenidas, servos al 38 % como mucho; en el golpe de la patada, al 75 % ([robot-model.md](documentation/robot-model.md)) |
| 3.3 | Modelo de entrenamiento para mjlab | Pendiente |

**Puerta:** M1 cumple en el modelo del CAD, y M2 a M5 son posibles.

## Etapa 4: aprendizaje por refuerzo (el amigo, en paralelo con la etapa 5)

| Paso | Trabajo | Estado |
|---|---|---|
| 4.1 | Preparar la RTX 3080 Ti con mjlab ([training-setup.md](documentation/training-setup.md)) | Pendiente |
| 4.2 | Caminar en todas direcciones (M1) | Pendiente |
| 4.3 | Levantarse (M2) | Pendiente |
| 4.4 | Sentarse, agacharse, patada, empujones, señalar y mirar (M3 a M5) | Pendiente |
| 4.5 | Afinar con las masas y medidas del robot montado | Pendiente |

**Puerta:** políticas robustas a la aleatorización de dominio: tensión de 6 a 8,4 V, masa ±10 % y rozamiento.

## Etapa 5: robot físico (el dueño, mientras se entrena)

| Paso | Trabajo | Estado |
|---|---|---|
| 5.1 | Imprimir y montar; pesar cada sección y pasarla al modelo | Pendiente |
| 5.2 | Programa del robot: bucle de 50 Hz, ONNX, paro de seguridad y batería | Pendiente |
| 5.3 | De sujeto a libre: postura, marcha y levantarse | Pendiente |
| 5.4 | Visión a bordo (R3) y conversación (R4) | Pendiente |
| 5.5 | Comprobar todos los requisitos | Pendiente |
