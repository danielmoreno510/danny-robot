# Relevo del proyecto

Punto de entrada para seguir el proyecto desde otro chat u otra computadora. Solo el estado actual y lo siguiente.

**Fecha:** 9 de diciembre de 2026. **Fase:** 4 de 8, CAD ([ROADMAP](ROADMAP.md)): arquitectura aprobada, servos colocados sin choques y piezas de la pierna, el tronco y el brazo dibujadas; modelo de MuJoCo exportado del CAD (4.9); montable, con guía de montaje (4.5 a 4.7; la cadera yaw, con la placa de caderas desde el 9 de diciembre). Paso 5.2 hecho: M2 a M5 son posibles en el modelo del CAD.

## Qué es

Un humanoide pequeño: unos 30 cm, 0,8 kg de objetivo (0,9 como mucho) y 17 servos HD-1910 sin engranajes (6 por pierna, 2 por brazo y 1 de cuello
con la cámara). Hace lo que hace el Microduck de Pollen: caminar en todas direcciones, levantarse solo, sentarse, agacharse, dar una
patada y recuperar empujones. Además señala con los brazos, reconoce objetos y caras con la cámara y habla con una IA local o por internet.

## Cómo se trabaja

1. Diseño en Fusion, por scripts.
2. Modelo en MuJoCo, sacado del CAD.
3. El amigo del dueño entrena con aprendizaje por refuerzo en su computadora mientras el dueño imprime y monta.
4. Se afina con las medidas del robot montado.

## Qué hay

| Qué | Dónde |
|---|---|
| Requisitos y criterios | [documentation/requirements.md](documentation/requirements.md) |
| Arquitectura: dónde va cada servo, rangos, masas, electrónica, cableado y energía | [documentation/architecture.md](documentation/architecture.md) y `analysis/robot_design.py` |
| Plan y estado | [ROADMAP.md](ROADMAP.md) |
| Piezas impresas dibujadas, su comprobación y las medidas del servo que faltan | [documentation/printed-parts.md](documentation/printed-parts.md), `analysis/printed_parts.py` y STL en `cad/parts/` |
| Pautas de diseño | [documentation/design-guidelines.md](documentation/design-guidelines.md) |
| Servo: curva medida, medidas físicas, banco e IDs | [documentation/servo-hd1910.md](documentation/servo-hd1910.md) |
| Material disponible | [documentation/materials.md](documentation/materials.md) |
| Orden de montaje, IDs, tornillos y cables | [documentation/assembly.md](documentation/assembly.md) y `analysis/plan_assembly.py` |
| Modelo de MuJoCo sacado del CAD | [documentation/robot-model.md](documentation/robot-model.md), `model/danny.xml` y `analysis/export_robot_model.py` |
| Preparar la computadora de entrenamiento | [documentation/training-setup.md](documentation/training-setup.md) |
| Puente con Fusion | `cad/fusion/DannyBridge` (complemento, enlazado en la carpeta de complementos de Fusion), `cad/fusion/ReportFusionState`, `cad/fusion/BuildServoLayout` (dibuja la colocación de servos), `cad/fusion/BuildPrintedParts` (dibuja las piezas) y `analysis/run_fusion_script.py` |

## Pendiente de decisión del dueño

- Comprar los 4 servos que faltan para los 17.
- Comprar una Orange Pi Zero 3W de 4 GB y una cámara IMX219 para la prueba de paso ([materials.md](documentation/materials.md)), antes de diseñar la cabeza.
- Comprar o fabricar dos cables de servo de 16 cm o más (20 cm, AMP 2.0 de 3 hilos), de cadera pitch a tobillo pitch: con el de 15 sobran
  4,3 mm y se piden 10 ([printed-parts.md](documentation/printed-parts.md#cables)). Lo decide el dueño más adelante (7 de diciembre).

El amigo (`hgomezcoron` en GitHub) está invitado al repositorio con permiso de escritura desde el 6 de diciembre; tiene que aceptar la
invitación.

## Siguiente paso

Fase 4. Los pasos 4.1 a 4.9 están hechos. La auditoría independiente del 8 de diciembre encontró que la cadera yaw no entraba en el tubo con su bocina de arriba (el plan de montaje solo modelaba una bocina en los servos con una sola placa; ya modela las dos). El dueño no quiere quitar bocinas, así que el 9 se cambió el tronco: la placa de arriba de las cajas de cadera yaw ya no es del tubo, sino una pieza aparte, la **placa de caderas**, que se atornilla a los dos servos en la mesa (4 M2 × 6 cada uno), entra con las dos piernas por la boca de atrás bajo unos rebordes de las paredes y se fija con 2 M2 × 5 a unos tacos del tubo; es también el suelo de la batería. El robot es montable en el CAD (`plan_assembly.py`, unos dos minutos) y la guía de montaje está en [assembly.md](documentation/assembly.md): IDs, orden, por dónde entra cada pieza, tornillos y cables. Cada servo entra con sus bocinas puestas (el dueño no quiere desmontarlas), deslizando por ranuras del ancho de la bocina, salvo la cadera yaw, que va con la placa de caderas. Si cambia una pieza, se repite el plan. Los tornillos salen del kit del dueño, con la rosca que funcionó en el robot anterior (paso 6.2), M2 × 5 en las bocinas para no pasar de lo que sobresale la bocina: no hace falta medir nada más para imprimir. Tras la auditoría también: las ranuras llegan al borde de la placa (no quedan tiras en el aire), el resalte del eslabón de hombro va unido a su placa y la orientación de impresión pide 4 mm² de apoyo por mm de alto. Las masas del CAD están en `robot_design.PARTS` (814 g el robot) y la cadena de cálculos y simulaciones se repitió el 9 de diciembre: todo cumple, y la secuencia de levantarse boca abajo a 7,4 V se buscó de nuevo. La pieza que falta es la cabeza, que espera a la prueba de la Orange Pi y la cámara. El interior del tronco está colocado (7 de diciembre): IMU, placa del bus, regulador,
interruptor en la tapa delantera y conector de la batería, con medidas de tienda (E, `TORSO_CONTENTS`), y sus cables (cinco ramas del
bus y la alimentación). La batería va sobre la placa de caderas, bajo una guía en cada pared, con topes en la tapa trasera; la IMU, la placa del bus y el regulador, con
cinta de espuma. Cada pieza tiene su orientación de impresión (`choose_print_orientation.py`): piernas y tronco están listos para
imprimir, empezando por una pieza de prueba (el muslo) para ver con dos servos las holguras, la caja entrando con sus bocinas por las ranuras y los tornillos. El muslo está cortado en ElegooSlicer, listo para imprimir, en `~/Downloads/danny_impresion/muslo_prueba_petg.3mf` (fuera del repositorio; ajustes en [printed-parts.md](documentation/printed-parts.md#cómo-imprimirlas)). Falta: los cables y el soporte de la Orange Pi, con la placa en mano (va en la
tapa delantera); y rehacer las piezas en Fusion (`BuildPrintedParts`), solo para verlas: las STL para imprimir salen de Python. Cada
pieza nueva se añade a `analysis/printed_parts.py` con las dos formas de unión (brazo sobre bocina y placa de sujeción) y se comprueba
con `check_printed_parts.py`, que ya recorre la pierna y el brazo. Si cambia
una medida o una masa, se cambia en `analysis/robot_design.py` y se repiten los cálculos, y el modelo se regenera con
`export_robot_model.py`. Las salidas de cable de las tomas tienen hueco en las piezas, con la toma medida a lo largo (`SOCKET_U` en
`robot_design.py`, 7 de diciembre); el doblez del cable fuera de la caja sigue estimado (E). El recorrido de cada cable entre servos de
la pierna y del brazo está en `analysis/cable_routes.py`, y las piezas llevan un paso donde los atraviesan; se comprueba con
`check_cable_routes.py` (unos 40 s). Si cambia una pieza o un servo de sitio, se repite. Cadena de la pierna: cadera yaw, roll,
pitch, tobillo pitch, tobillo roll y rodilla; el cable del brazo se enrolla alrededor del hombro pitch, en el hueco de 4 mm entre el
tronco y el eslabón de hombro.

En la fase 5 falta la 5.3, el modelo de entrenamiento para mjlab, que hará el amigo al registrar `model/danny.xml`.

Riesgos abiertos: levantarse con brazos de 13 cm lo consiguen secuencias fijas, cada una en su condición y con poco margen (girarse y
levantarse seguidos, 4 de 4 caídas, pero cada cambio pequeño del modelo obliga a buscar de nuevo la de levantarse boca abajo, con `search_get_up.py prone`, que solo acepta una que también se levante tras el giro guardado; unos 15 minutos si sale con la primera o la segunda semilla; a 6 V, con `--volts 6`), y aguantarlo todo es de la política (M2, [robot-model.md](documentation/robot-model.md#levantarse-m2)); la masa, 814 g para un objetivo de 800; la batería, que da 21 minutos para los 20 pedidos (E); y el tobillo
al caminar hacia delante, al 64 % para un 66 % ([architecture.md](documentation/architecture.md)). Sin calcular: que aguanten los tornillos de caja (2 por placa en los servos con ranura) y los rebordes de 1,5 mm que sujetan la placa de caderas; lo dirán la pieza de prueba y el montaje.

## Poner en marcha

```bash
python3.12 -m venv .venv
```

```bash
.venv/bin/pip install -r requirements.txt
```

Para comprobar que el modelo del servo reproduce el banco:

```bash
.venv/bin/python analysis/evaluate_servo_model.py --label A
```

Para repetir los cálculos de la arquitectura:

```bash
.venv/bin/python analysis/check_servo_layout.py
```

```bash
.venv/bin/python analysis/estimate_walking_loads.py
```

```bash
.venv/bin/python analysis/estimate_mass_budget.py
```

Para comprobar las piezas dibujadas y escribir sus STL:

```bash
.venv/bin/python analysis/check_printed_parts.py
```

Para comprobar el recorrido de los cables (unos 40 s; acaba en «NO cumple» por el cable de cadera pitch a tobillo pitch, que pide
uno de 16 cm o más):

```bash
.venv/bin/python analysis/check_cable_routes.py
```

Para exportar el modelo de MuJoCo y verlo de pie en el visor:

```bash
.venv/bin/python analysis/export_robot_model.py
```

```bash
.venv/bin/python -m mujoco.viewer --mjcf=model/danny.xml
```

Para volver a evaluar las secuencias de levantarse guardadas (M2), sin buscar: escribe `results/get_up_*.json` y acaba con error
porque boca arriba no se levanta:

```bash
.venv/bin/python analysis/search_get_up.py --evaluate
```

```bash
.venv/bin/python analysis/search_get_up.py roll prone --evaluate --volts 6
```

Para repetir las búsquedas: girarse y levantarse boca abajo (unos 25 minutos en 10 núcleos), lo mismo a 6 V (unos 15, el 7 de diciembre) y boca arriba
(unos 13):

```bash
.venv/bin/python analysis/search_get_up.py roll prone
```

```bash
.venv/bin/python analysis/search_get_up.py roll prone --volts 6
```

```bash
.venv/bin/python analysis/search_get_up.py supine --seeds 2 --generations 40
```

Para comprobar sentarse, agacharse, la patada, el empujón, señalar y mirar (M3 a M5, unos 15 s):

```bash
.venv/bin/python analysis/check_motions.py
```

Para ver la secuencia boca abajo en el visor (en macOS, con mjpython; `roll` para girarse):

```bash
.venv/bin/mjpython analysis/search_get_up.py prone --show
```

Para ver la colocación de servos en Fusion (abre un documento nuevo):

```bash
.venv/bin/python analysis/run_fusion_script.py BuildServoLayout
```

Para ver las piezas dibujadas en Fusion (abre otro documento):

```bash
.venv/bin/python analysis/run_fusion_script.py BuildPrintedParts
```

Para comprobar el puente con Fusion, con Fusion abierto y el complemento activado:

```bash
.venv/bin/python analysis/run_fusion_script.py ReportFusionState
```
