# Arquitectura

**Estado:** aprobada por el dueño el 6 de diciembre de 2026, con brazos de 13 cm. El mismo día se colocaron los 17 servos con sus
medidas reales y sus soportes, sin choques (paso 4.1). `analysis/robot_design.py` es la fuente de todas las medidas: si
el CAD cambia algo, se cambia allí y se repiten los cálculos del final. Las piezas dibujadas están en [printed-parts.md](printed-parts.md).

Se calcula con un modelo de cajas: cada servo es su caja (34 × 20 × 23 mm, eje a 9,5 mm de un extremo según el plano oficial), cada
soporte es una U de 16 mm de ancho y 2,5 mm de pared sobre las dos bocinas, y cada pieza lleva su masa. Las cifras salen de `results/`.
**V** es medido o de fabricante; **E** es estimado.

## Criterios

| Criterio | Viene de | Resultado | Fuente |
|---|---|---|---|
| Masa de 0,9 kg o menos; objetivo 0,8 | Requisitos | **814 g (E)**: cumple el límite, 14 g por encima del objetivo | `results/mass_budget.json` |
| M1: ninguna articulación de pierna pasa del 66 % de la curva a 7,4 V ni del 90 % a 6 V, en las cuatro órdenes | Requisitos | **Cumple**: lo peor es el tobillo pitch hacia delante, con un 64 % y un 79 % | `results/walking_loads.json` |
| R1: 20 minutos caminando | Requisitos | **21 min (E)** con una LiPo 2S de 1000 mAh: justo | `results/mass_budget.json` |
| R2: 1 500 € o menos en total | Requisitos | Gastados unos 200 (dato del dueño, 6 de diciembre; se toman como euros): quedan unos 1 300 € | — |
| Nada choca en el rango de cada articulación, ni en las posturas que hacen falta, y lo del tronco cabe | Pautas de diseño | **Cumple** | `results/servo_layout.json` |

**Criterio retirado el 6 de diciembre:** «en la sentadilla más profunda, la mano llega a 10 mm del suelo». Con brazos de 17 cm cumplía,
pero el dueño no quiere manos que lleguen al suelo: serían brazos desproporcionados. **Riesgo para M2:** en el estudio del 6 de
diciembre, una búsqueda corta sin realimentación no encontró cómo levantarse con brazos de 11 o 14 cm. El Microduck se levanta sin
brazos, y una política puede hacerlo distinto. **Comprobado en el modelo del CAD** (paso 5.2): con 13 cm se levanta boca abajo y se
gira desde boca arriba, a 7,4 V y a 6 V, pero con poco margen sin realimentación: girarse y levantarse seguidos sale en las 4 caídas, al filo
([robot-model.md](robot-model.md#levantarse-m2)).

## Cómo va cada servo

Ejes REP-103, con el suelo en z = 0 y las piernas rectas; medidas del lado izquierdo, el derecho es simétrico. Altura total: 299,5 mm.

| Servo | Eje (x, y, z en mm) | Caja en | Mueve | Cómo |
|---|---|---|---|---|
| Cadera yaw | 0, 28, 184 | Tronco | Eslabón de cadera | Eje vertical, caja tumbada dentro del tronco, sobre el suelo y bajo la placa de caderas; placa bajo la bocina |
| Cadera roll | −39, 28, 149 | Bloque de cadera | Eslabón de cadera (padre) | Detrás de la cadera pitch, para que el muslo no lo toque al ir atrás |
| Cadera pitch | 0, 28, 133 | Bloque de cadera | Muslo | Caja hacia arriba; el muslo cuelga de una U |
| Rodilla | 0, 28, 90 | Muslo | Espinilla | Caja hacia arriba, dentro del muslo |
| Tobillo pitch | 0, 28, 35 | Bloque de tobillo | Espinilla (padre) | Caja hacia abajo |
| Tobillo roll | 34, 28, 19 | Bloque de tobillo | Pie | Delante del tobillo pitch, caja hacia arriba; el pie es la U |
| Hombro pitch | 0, 26,5, 248 | Tronco | Hombro | Cara contra la pared del tronco; placa sobre la bocina de fuera |
| Hombro roll | 0, 57,5, 240,5 | Hombro | Brazo | El brazo cuelga de una U; la mano a 118 mm del suelo. El eslabón de hombro va 3 mm más lejos del tronco que en las demás articulaciones: ahí se enrolla el cable del brazo |
| Cuello | 0, 0, 246,5 | Tronco | Cabeza | Eje vertical, bocina hacia arriba |

- **Bloques de dos servos.** La cadera roll y pitch van pegadas en un bloque, con 39 mm entre ejes en x; el tobillo pitch y roll,
  igual, con 34 mm. Así cada pareja ocupa la altura de un solo servo.
- **La espinilla** son dos placas laterales unidas por detrás (lomo) entre 50 y 63,5 mm de altura, sin travesaño delante: un
  travesaño entre rodilla y tobillo lo barre la caja de tobillo roll al doblar el tobillo más allá de −0,9 rad.
- **Pie** de 68 × 36 mm, con el centro 17 mm por delante del tobillo pitch, para cubrir el servo de tobillo roll. Medía 70 mm: con la
  pieza real, el talón quedaba a 0,13 mm de la caja de cadera roll en la sentadilla con el tobillo a +1 rad, y se recortó 2 mm. Los pies quedan a
  20 mm uno de otro.
- **Tronco** de 70 × 80 × 90 mm (z de 170 a 260 mm), con pared de 2 mm. Dentro van los dos servos de cadera yaw abajo, la batería
  encima, la Orange Pi delante, y los servos de hombro y de cuello arriba.
- **Cabeza** de 40 × 44 × 36 mm sobre el cuello, con la cámara, el micrófono y el altavoz.

## Rangos

Comprobados sin choques, cada articulación desde cero hasta su tope con las demás a cero (`results/servo_layout.json`):

| Articulación | Rango (rad) | Qué lo limita |
|---|---|---|
| Cadera yaw | −0,5 a 0,5 | — |
| Cadera roll | −0,6 a 0,6 | — |
| Cadera pitch | −1,8 a 0,8 (negativo, pierna adelante) | Atrás: con las piezas reales, la caja de rodilla llega a 0,5 mm de la placa que sujeta la caja de cadera roll a 0,82 (con cajas eran 0,93; el tope era 0,9) |
| Rodilla | 0 a 2,4 | Con la cadera a cero llega a 2,0: más, el bloque de tobillo toca la cadera roll. Los 2,4 se usan con el muslo adelantado |
| Tobillo pitch | −1,05 a 1,0 | — |
| Tobillo roll | −0,5 a 0,5 | — |
| Hombro pitch | −3,1 a 1,0 (negativo, brazo adelante y arriba) | — |
| Hombro roll | −0,1 a 1,6 | Hacia dentro, el tronco |
| Cuello | −1,4 a 1,4 | — |

Los rangos valen para los dos lados: en el derecho, roll y yaw giran con el eje al revés, de modo que el mismo ángulo es el mismo
movimiento en espejo (positivo en roll abre el brazo o la pierna hacia fuera; negativo en yaw gira la punta del pie hacia dentro).

Posturas compuestas sin choques: sentadilla para levantarse (cadera −1,5, rodilla 2,4, tobillo −0,9), sentadilla con el tobillo a 1,0,
de rodillas con el muslo vertical, pelvis sobre un pie (las dos caderas roll a 0,1), girar (las dos caderas yaw a ±0,15), pierna
abierta 0,3 con el brazo abierto 0,3, pierna adelante 1,8, señalar adelante y brazo arriba.

**Entre miembros sí hay choques, y los evita la política,** que entrena con colisiones: las dos caderas roll hacia dentro a la vez a 0,08
rad juntan los pies, y las dos caderas yaw hacia dentro a 0,25 los cruzan. Al caminar no hace falta ninguna de las dos.

## Piezas y masas

| Grupo | Masa | Fuente |
|---|---|---|
| 17 servos HD-1910 con cable | 408 g | V |
| Estructura impresa | 237 g | CAD todo menos la cabeza (222 g); E la cabeza |
| Electrónica, cables y tornillos | 109 g | E, salvo la Orange Pi |
| Batería LiPo 2S de 1000 mAh | 60 g | E |
| **Total** | **814 g** | E |

La estructura impresa, por pieza y lado. Del CAD ([printed-parts.md](printed-parts.md)): eslabón de cadera 6,4 g, bloque de cadera
8,8, muslo 6,0, espinilla 8,1, bloque de tobillo 8,5, pie con suela 14,4 y eslabón de hombro 5,8; carcasa del tronco 76,5 (tubo, dos tapas y placa de caderas, con la guía y los topes de la batería).
Brazo, 14,6 g por lado. Estimada: carcasa de la cabeza 15 g (E). **Para bajar a 0,8 kg** hay que quitar 14 g; lo más pesado que no es servo es la carcasa del tronco,
los cables y tornillos (60 g) y la batería. Las piezas de la pierna son macizas y sin aligerar.

## Electrónica

| Pieza | Dónde | Por qué |
|---|---|---|
| Batería 2S (70 × 35 × 15 mm, E) | Tronco, encima de los servos de cadera yaw, sobre la placa de caderas y bajo una guía en cada pared; sale por detrás | La pieza más pesada que no es servo: lo más baja posible |
| Conector XT30 de la batería | Detrás de la batería, por encima de su camino de salida: se desenchufa antes de sacarla | Batería a la vista al quitar la tapa trasera; ningún cable fijo queda en su camino |
| Orange Pi Zero 3W 4 GB con disipador | Tronco, delante, vertical | Fuera del paso de los servos de hombro y cuello; el cable de la cámara sube corto |
| IMU BNO085 (placa de 25,4 × 17,8 mm, E) | En el suelo del tronco, en el centro de la pelvis, pegada con 3 mm de cinta de espuma | Medir la pelvis, como en el entrenamiento |
| Placa del bus (20 × 30 mm, E): adaptador semidúplex y reparto de la batería, con cinco tomas | En el suelo, delante, entre las cajas de cadera yaw | Junto a las primeras tomas de las piernas; los cables de hombros y cuello suben por el hueco entre la batería y la Orange Pi |
| Regulador de 5 V y 3 A (22 × 17 mm, E) | En el suelo, delante a la derecha | Junto a la placa del bus, que lo alimenta, y debajo de la Orange Pi |
| Interruptor de balancín KCD1 (21 × 15 mm, hueco de 19 × 13 mm; 10 A a 125 V CA, E en continua) | Tapa delantera, encima de la Orange Pi | Delante del tronco no se mueve nada; en el techo chocaría con la cabeza al girar |
| Cámara IMX219, micrófono y altavoz | Cabeza | La cámara gira con el cuello; el audio va por USB si la placa no tiene I2S (sin comprobar) |

## Cableado

- Bus de servos semidúplex a 1 Mbps desde un UART de la Orange Pi, con un adaptador en la placa del bus, que reparte también la
  batería. Cinco ramas, una por toma de la placa: cada pierna, cada brazo y el cuello. Cada servo tiene dos tomas, así que una cadena
  acaba donde un servo usa las dos; brazos y cuello no caben en una sola rama.
- Los HD-1910 se encadenan: se hizo en el robot anterior (dato del dueño, 6 de diciembre). Cada pierna va en cadena: cadera yaw, roll,
  pitch, tobillo pitch, tobillo roll y rodilla. La rodilla va al final porque solo sirve su toma de delante: la de atrás la barre la
  espinilla con la rodilla doblada, y con la pierna atrás la parte de atrás del muslo pasa pegada al bloque de cadera.
- Cada servo tiene dos tomas, y los cables son sueltos, de 8 o de 15 cm, con conector AMP 2.0 en los dos extremos (dueño, 6 de
  diciembre; hay de sobra). Los 30 cables con conector 5264 que hay no encajan en el servo.
- **Recorrido de los cables** (`analysis/cable_routes.py`, comprobado con `check_cable_routes.py`, 7 de diciembre): cada cable cruza
  su articulación sobre el eje, por fuera de la U de la bocina libre, donde al girar solo se tuerce. Sube hasta ahí por el borde de la
  caja, del lado que la U no barre. La cadera yaw (±0,5 rad) la cruza un tramo libre a 20 mm del eje, por un agujero en el suelo del
  tronco. El hombro pitch (4,1 rad) no se puede cruzar sobre el eje: el cable sale del tronco por delante de la bocina y se enrolla
  alrededor de su resalte, en un hueco de 4 mm entre la pared del tronco y el eslabón de hombro. Las piezas llevan paso por donde las
  atraviesa un cable. Dentro del tronco, cada rama va de su toma en la placa del bus a la toma libre de la cadera yaw, el hombro
  pitch o el cuello (en la cadera y el hombro es la de contra la pared, y su cable cruza la cara del servo más allá de la bocina); los de hombros y cuello suben por el hueco
  de 6,5 mm entre la batería y la Orange Pi. Largos y sobras, en [printed-parts.md](printed-parts.md#cables) y
  `results/cable_routes.json`.
- **Bocina libre y tomas:** las dos tomas de cada servo están junto a la cara de la bocina libre, y la clavija entra paralela al eje.
  La bocina libre da hacia dentro del tronco en sus servos, y en la pierna y el brazo hacia fuera (pitch) o hacia atrás (cadera y hombro
  roll), salvo el tobillo roll, hacia delante (`free_side` en `robot_design.py`, provisional). La salida de cada cable tiene hueco en las piezas
  ([printed-parts.md](printed-parts.md)).
- La batería alimenta los servos directamente (de 6,4 a 8,4 V), y el ordenador por el regulador de 5 V. Va por el XT30 al
  interruptor y de ahí a la placa del bus, que reparte a las cinco ramas y al regulador; pares de 18 AWG hechos a medida.
- **Corriente por rama:** con el modelo del servo, uno bloqueado gasta 1,2 A a 7,4 V (1,4 a 8,4 V), y seis en cadena llegarían a 7 A
  por el primer conector de una pierna. Al girarse y levantarse, en simulación, la rama más cargada lleva como mucho 1,40 A en 1 s y
  2,4 A de pico, para un criterio de 2 A en 1 s (E); todos los servos juntos, 6,1 A de pico
  ([robot-model.md](robot-model.md#corriente-por-rama-del-bus)). No se ha medido en el robot.

## Energía (E)

| Consumo | Potencia |
|---|---|
| Servos caminando adelante, de la marcha generada | 6,2 W, × 1,5 de margen para la política e impactos |
| Ordenador con cámara y NPU | 6 W, con un regulador al 90 % |
| Audio y sensores | 1 W, con un regulador al 90 % |
| **Total** | **17,1 W** |

Para 20 minutos usando el 80 % de la batería hacen falta 7,1 Wh; la LiPo 2S de 1000 mAh tiene 7,4 Wh y da 21 minutos. **Es justo:** si
el consumo real sale mayor, hace falta una de 1300 mAh (unos 20 g más, E).

## Marcha: cargas por articulación

Marcha generada, no aprendida: paso de 0,35 s, pie levantado 12 mm, pelvis 18 mm más baja que con las piernas rectas y balanceo de
péndulo invertido. Con la masa nominal (uso de la curva del servo):

| Orden | Peor articulación | 7,4 V | 6 V | Margen del centro de presión |
|---|---|---|---|---|
| Adelante, 0,117 m/s | Tobillo pitch | 64 % | 79 % | 12,5 mm |
| Atrás, 0,078 m/s | Cadera roll | 46 % | 57 % | 12,6 mm |
| De lado, 0,03 m/s | Cadera roll | 46 % | 58 % | 8,9 mm |
| Girando, 0,5 rad/s | Cadera roll | 46 % | 57 % | 12,0 mm |

Con un 25 % más de masa, lo peor es el tobillo pitch hacia delante: un 78 % a 7,4 V y un 96 % a 6 V. Pasa del criterio, que se aplica a
la masa nominal.

**El tobillo hacia delante va justo (64 % para un 66 %).** Su pico cae al final del apoyo, con el tobillo casi parado: ahí cuenta el
rozamiento en reposo del servo, que es mayor que el de movimiento. Por eso, al adelantar 1 mm el centro del pie, el par sube un 3 %
(0,283 a 0,292 N·m) y el uso, del 57 al 64 %. La política puede apoyar más cerca del tobillo; si M1 falla en la simulación (fase 5), es lo primero
que se mira.

Con el pie levantado 15 mm y la pelvis 16 mm más baja, la rodilla hacia delante llegaba al 70 % y al 96 %: con estas piernas, de 43 mm
de muslo y 55 de espinilla, la marcha tiene que ir más agachada y con pasos más bajos. La política elegirá la suya.

## Qué no se ha comprobado

- Las masas impresas, la de la electrónica, el consumo y la capacidad de la batería son estimadas. Las da el CAD, y después la báscula.
- Las cajas son envolventes: el CAD de cada pieza puede chocar donde la caja no, en tornillos, cables o la salida del conector. Las
  piezas de la pierna, el tronco y el brazo ya están comprobadas con su forma ([printed-parts.md](printed-parts.md)); la cabeza, no.
- La marcha es generada, sin doble apoyo, y se excluye el instante del cambio de pie. La política aprendida será distinta; por eso el
  margen del 66 % / 90 %.
- Que se levante con brazos de 13 cm (M2) con una política, y en el robot: la simulación solo lo da con secuencias fijas, cada una para
  una condición.
- El precio de lo que falta por comprar (R2): 4 servos, Orange Pi, cámara, batería, IMU, audio, regulador y adaptador del bus.
- La Orange Pi y la cámara, sin probar en la placa ([materials.md](materials.md)).

## Cómo reproducirlo

```bash
.venv/bin/python analysis/check_servo_layout.py
```

```bash
.venv/bin/python analysis/estimate_walking_loads.py
```

```bash
.venv/bin/python analysis/estimate_mass_budget.py
```

Para verla en Fusion, con Fusion abierto y DannyBridge activado (abre un documento nuevo):

```bash
.venv/bin/python analysis/run_fusion_script.py BuildServoLayout
```
