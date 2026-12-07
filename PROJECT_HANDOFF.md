# Relevo del proyecto

Punto de entrada para seguir el proyecto desde otro chat u otra computadora. Solo el estado actual y lo siguiente.

**Fecha:** 7 de diciembre de 2026. **Etapa:** 2.2, CAD en Fusion: arquitectura aprobada, servos colocados sin choques y piezas de la pierna, el tronco y el brazo dibujadas; modelo de MuJoCo exportado del CAD (2.3). Etapa 3.2 hecha: M2 a M5 son posibles en el modelo del CAD.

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
| Modelo de MuJoCo sacado del CAD | [documentation/robot-model.md](documentation/robot-model.md), `model/danny.xml` y `analysis/export_robot_model.py` |
| Preparar la computadora de entrenamiento | [documentation/training-setup.md](documentation/training-setup.md) |
| Puente con Fusion | `cad/fusion/DannyBridge` (complemento, enlazado en la carpeta de complementos de Fusion), `cad/fusion/ReportFusionState`, `cad/fusion/BuildServoLayout` (dibuja la colocación de servos), `cad/fusion/BuildPrintedParts` (dibuja las piezas) y `analysis/run_fusion_script.py` |

## Pendiente de decisión del dueño

- Comprar los 4 servos que faltan para los 17.
- Comprar una Orange Pi Zero 3W de 4 GB y una cámara IMX219 para la prueba de paso ([materials.md](documentation/materials.md)), antes de diseñar la cabeza.

El amigo (`hgomezcoron` en GitHub) está invitado al repositorio con permiso de escritura desde el 6 de diciembre; tiene que aceptar la
invitación.

## Siguiente paso

Etapa 2.2, la pieza que falta: la cabeza, que espera a la prueba de la Orange Pi y la cámara. Mientras, en el tronco, el soporte de la Orange Pi (hace falta la placa en mano para sus agujeros), cómo se sujeta la
batería, dónde van la IMU, el regulador, el adaptador del bus y el interruptor, y las ventanas de los cables en todas las piezas. Cada
pieza nueva se añade a `analysis/printed_parts.py` con las dos formas de unión (brazo sobre bocina y placa de sujeción) y se comprueba
con `check_printed_parts.py`, que ya recorre la pierna y el brazo. Si cambia
una medida o una masa, se cambia en `analysis/robot_design.py` y se repiten los cálculos, y el modelo se regenera con
`export_robot_model.py`. Las salidas de cable de las tomas tienen hueco en las piezas, con la toma medida a lo largo (`SOCKET_U` en
`robot_design.py`, 7 de diciembre); el doblez del cable fuera de la caja sigue estimado (E). Lo siguiente: el recorrido de cada cable
entre servos y si llegan los de 8 y 15 cm.

En la etapa 3 falta la 3.3, el modelo de entrenamiento para mjlab, que hará el amigo al registrar `model/danny.xml`.

Riesgos abiertos: levantarse con brazos de 13 cm lo consiguen secuencias fijas, cada una en su condición y con poco margen (girarse y
levantarse seguidos, 2 de 4 caídas), y aguantarlo todo es de la política (M2, [robot-model.md](documentation/robot-model.md#levantarse-m2)); la masa, 815 g para un objetivo de 800; la batería, que da 21 minutos para los 20 pedidos (E); y el tobillo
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

Para exportar el modelo de MuJoCo y verlo de pie en el visor:

```bash
.venv/bin/python analysis/export_robot_model.py
```

```bash
.venv/bin/python -m mujoco.viewer --mjcf=model/danny.xml
```

Para volver a evaluar las secuencias de levantarse guardadas (M2), sin buscar: escribe `results/get_up_*.json` y acaba con error
porque boca arriba no se levanta y la cadena no llega a 4 de 4 caídas:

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
