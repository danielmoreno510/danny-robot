# Relevo del proyecto

Punto de entrada para seguir el proyecto desde otro chat u otra computadora. Solo el estado actual y lo siguiente.

**Fecha:** 21 de diciembre de 2026. **Fase:** 4 de 8, CAD ([ROADMAP](ROADMAP.md)); en paralelo, el entrenamiento de la marcha (7.2) va en simulación, ver [walking-training.md](documentation/walking-training.md): arquitectura aprobada, servos colocados sin choques y piezas de la pierna, el tronco y el brazo dibujadas; modelo de MuJoCo exportado del CAD (4.9); montable, con guía de montaje (4.5 a 4.7). Paso 5.2 hecho: M2 a M5 son posibles en el modelo del CAD.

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
| Entrenamiento de la marcha (M1): cadena de entrenamientos, criterio, resultados y lo que falla | [documentation/walking-training.md](documentation/walking-training.md) y `training/` (rama `entrenamiento`) |
| Puente con Fusion | `cad/fusion/DannyBridge` (complemento, enlazado en la carpeta de complementos de Fusion), `cad/fusion/ReportFusionState`, `cad/fusion/BuildServoLayout` (dibuja la colocación de servos), `cad/fusion/BuildPrintedParts` (dibuja las piezas) y `analysis/run_fusion_script.py` |

## Entrenamiento de la marcha (M1), a 21 de diciembre de 2026

**Hallazgo del 21 de diciembre: `h` y `k` cruzan los pies al andar** (el pie izquierdo pasa a la derecha del derecho, en todos los movimientos) porque la simulación no hace chocar las piernas entre sí. En el robot real probablemente chocarían, así que sus velocidades pueden estar infladas. **Comprobado el 22 de diciembre con las cajas de choque de las dos piernas** (`training/scripts/measure_leg_interference.py`): `k` no es realizable (las piernas se atraviesan hasta 28 mm en todos los pasos) y `s` (0 % de pies cruzados, `training/policies/marcha_nueva_s_model_18990.pt`) se atraviesa más de 5 mm en atrás (11,6 % de los pasos) y lateral (3,9 % y 32,5 %), con las suelas. `s` cumple a 7,4 V quieto, adelante (0,1094 de 0,117 m/s), el par y el aguante con empujones de 0,12 m/s a 7,4 y 6 V; no cumple atrás 85 %, giro 86 %, lateral 0,012–0,014 de 0,03 m/s. **Entrenando con el choque entre piernas en la simulación** (`DANNY_LEG_COLLISION=1`, `x` e `y`, 6 000 its desde `s`; `training/policies/marcha_nueva_{x,y}_model_*.pt`): es realizable (0 % de pasos con más de 5 mm, 0 % de cruce, sin caídas) y adelante se mantiene (0,110–0,112), pero **atrás 0,057 (82 %), lateral 0,002 y giro 0,19–0,26 rad/s** quedan muy por debajo de M1. Las variantes `t` a `w` de `s` están dentro del ruido entre semillas. Cifras en [walking-training.md](documentation/walking-training.md).

Antes de eso, la política `k` (`training/logs/rsl_rl/danny_walk/2026-12-16_21-45-39_marcha_nueva_k/model_8995.pt`). Con mi criterio provisional
(fijado antes de medir, no sale de los requisitos), a 7,4 V cumple adelante (0,107 de 0,117 m/s), atrás (0,075 de 0,078), quieto y el par de las piernas, y aguanta
300 s con empujones de 0,12 m/s a 7,4 y 6 V. **No cumple:** la lateral (0,008 a 0,011 de 0,03 m/s), los giros (83 % de 0,5 rad/s) ni la velocidad a 6 V (adelante y atrás
por debajo del 90 %). `h`, la anterior a las etapas 2 y 3, camina y gira mejor pero no aguanta empujones. Detalle, cifras, cómo repetirlo y lo que se ignora (tobillo
pitch pegado al tope, objetivos de servo muy fuera de rango, nada probado en el robot real) en [walking-training.md](documentation/walking-training.md).

**Decisión del 23 dic (usuario): se aceptan la lateral y el giro bajos de `y` (candidata de M1, medida completa: a 7,4 V cumple quieto, adelante, par y aguante de 300 s con empujones de 0,12 m/s, a 6 V no aguanta ni llega al 90 % de la velocidad; `z` y `z2`, con cajas más pequeñas, no mejoran) y se sigue con levantarse (M2); pendiente de confirmar con Daniel.** **Levantarse (M2), 26 dic ([getup-training.md](documentation/getup-training.md)): candidata `levantarse_g`, cumple todo el criterio en simulación con el choque completo del cuerpo (`DANNY_SELF_COLLISION=1`); `levantarse_b` queda retirada porque atravesaba sus piezas. Hasta el 26 dic la postura de pie nunca se aplicaba al entrenar (corregido en `robot.py`; las políticas anteriores se convierten con `convert_policy_stand_pose.py`). Entrenando: `marcha_postura_a` (marcha desde cero, por si ese error explica la lateral y el giro). M3: agacharse y sentarse en cuclillas ([squat-training.md](documentation/squat-training.md)), candidata `cuclillas_a`, cumple al 100 % en simulación; y la patada ([kick-training.md](documentation/kick-training.md)), candidata `patada_a`, cumple el 98 % a 7,4 V y el 99 % a 6 V en simulación. Empujones: `relevo` no cumple 0,32 N·s ([push-recovery.md](documentation/push-recovery.md)); hay que reentrenar la marcha con empujones mayores. Faltan señalar y mirar, y todo en el robot real.** Qué sigue en la marcha (hecho: las piernas ya chocan en la simulación, `k` y `s` descartadas, ONNX de `y`): probar la política elegida con el robot sujeto cuando las piernas estén montadas (fase 6).
El código, los resultados y las políticas `h` y `k` están en la rama `entrenamiento` (PR 2, subido el 21 de diciembre: diagnóstico de pies cruzados, variantes `l2` a `r` y políticas `p`, `r` y `s`, esta última con sus medidas; las variantes `t` a `w` (en el mismo techo, dentro del ruido entre semillas), el diagnóstico de choque entre piernas y `scripts/measure_leg_interference.py` están solo en la computadora de entrenamiento, sin subir) (`training/`, `training/policies/` y `results/`); los demás puntos de control de `training/logs/` no se versionan.

## Pendiente de decisión del dueño

- Si M1 admite una marcha lateral de 0,01 m/s (hoy 27 a 45 % de la orden de 0,03) o hay que cambiar la orden o la marcha.
- Comprar los 4 servos que faltan para los 17.
- Comprar una Orange Pi Zero 3W de 4 GB y una cámara IMX219 para la prueba de paso ([materials.md](documentation/materials.md)), antes de diseñar la cabeza.
- Comprar o fabricar dos cables de servo de 16 cm o más (20 cm, AMP 2.0 de 3 hilos), de cadera pitch a tobillo pitch: con el de 15 sobran
  4,3 mm y se piden 10 ([printed-parts.md](documentation/printed-parts.md#cables)). Lo decide el dueño más adelante (7 de diciembre).

El amigo (`hgomezcoron` en GitHub) está invitado al repositorio con permiso de escritura desde el 6 de diciembre; tiene que aceptar la
invitación.

## Siguiente paso

Fase 4. Los pasos 4.1 a 4.9 están hechos: el robot es montable en el CAD (`plan_assembly.py`, unos dos minutos) y la guía de montaje está en [assembly.md](documentation/assembly.md): IDs, orden, por dónde entra cada pieza, tornillos y cables. Cada servo entra con sus bocinas puestas (el dueño no quiere desmontarlas), deslizando por ranuras del ancho de la bocina, la cadera yaw se atornilla desde dentro del tubo y la segunda pierna entra entera por detrás. Si cambia una pieza, se repite el plan. Los tornillos salen del kit del dueño, con la rosca que funcionó en el robot anterior (paso 6.2): no hace falta medir nada más para imprimir. La pieza que falta es la cabeza, que espera a la prueba de la Orange Pi y la cámara. El interior del tronco está colocado (7 de diciembre): IMU, placa del bus, regulador,
interruptor en la tapa delantera y conector de la batería, con medidas de tienda (E, `TORSO_CONTENTS`), y sus cables (cinco ramas del
bus y la alimentación). La batería va en guías del tubo con topes en la tapa trasera; la IMU, la placa del bus y el regulador, con
cinta de espuma. Cada pieza tiene su orientación de impresión (`choose_print_orientation.py`): piernas y tronco están listos para
imprimir, empezando por una pieza de prueba (el muslo) para ver con un servo las holguras, la ranura del eje y los tornillos. Falta: los cables y el soporte de la Orange Pi, con la placa en mano (va en la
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
levantarse seguidos, 4 de 4 caídas, pero cada cambio pequeño del modelo obliga a buscar de nuevo la de levantarse boca abajo, con `search_get_up.py prone`, que solo acepta una que también se levante tras el giro guardado; a 6 V, con `--volts 6`, una hora larga), y aguantarlo todo es de la política (M2, [robot-model.md](documentation/robot-model.md#levantarse-m2)); la masa, 811 g para un objetivo de 800; la batería, que da 21 minutos para los 20 pedidos (E); y el tobillo
al caminar hacia delante, al 64 % para un 66 % ([architecture.md](documentation/architecture.md)).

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

Para repetir las búsquedas: girarse y levantarse boca abajo (unos 25 minutos en 10 núcleos), lo mismo a 6 V (unos 5) y boca arriba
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
