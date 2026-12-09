# Guía de montaje

**Estado, 9 de diciembre de 2026:** orden de montaje comprobado en el CAD (paso 4.7), sin probar con piezas reales. Falta la cabeza, y
en el tronco la Orange Pi y la cámara (fase 8).

El orden sale de `analysis/plan_assembly.py` (`results/assembly_plan.json`): busca un orden en el que cada pieza o servo entra en su
sitio sin meterse en lo ya montado y cada tornillo se puede atornillar con un destornillador de Ø3,5 × 50 mm (E). Las direcciones son
las del robot de pie: delante, detrás, su izquierda y su derecha, arriba y abajo. **Cumple:** los 99 tornillos del kit del lado
izquierdo y del tronco (el derecho es su simétrico) y los 14 centrales tienen un orden, y cada servo entra con sus bocinas puestas. El
8 de diciembre no cumplía: la cadera yaw no entraba en el tubo con su bocina de arriba; desde el 9, la sujeta la placa de caderas,
que se atornilla en la mesa y entra con las piernas.

## Antes de empezar

1. **Pieza de prueba (paso 6.1):** imprimir un muslo y probarlo con dos servos: que la caja de rodilla entre deslizando, con sus
   bocinas por las ranuras de las placas; que la U de cadera pitch entre sobre las bocinas con 0,5 mm de holgura (E) y el resalte
   apoye en ellas; y que los M2 × 5 asienten sin tocar fondo.
2. **ID de cada servo (paso 6.4)**, con el servo **solo** en el bus y antes de atornillarlo
   (`.venv/bin/python analysis/set_servo_id.py --label A --new-id 13`). Los 12 de las piernas ya tienen ID 1 a 12 (`SERVO_IDS` en
   `analysis/robot_design.py`):

   | Articulación | Izquierda | Derecha |
   |---|---|---|
   | Cadera yaw | 1 | 7 |
   | Cadera roll | 2 | 8 |
   | Cadera pitch | 3 | 9 |
   | Rodilla | 4 | 10 |
   | Tobillo pitch | 5 | 11 |
   | Tobillo roll | 6 | 12 |
   | Hombro pitch | 13 | 15 |
   | Hombro roll | 14 | 16 |
   | Cuello | 17 | |

   Se marca el ID en la caja de cada servo. El servo que aún tiene el ID de fábrica (1) no puede estar en el bus con el de ID 1.
3. **Bocinas puestas:** los servos entran con sus bocinas, deslizando entre las dos placas de sujeción; cada placa lleva una ranura
   del ancho de la bocina hasta un borde. Por eso cada caja va con 4 tornillos (6 la cadera roll), todos en el extremo largo, como en
   el robot anterior, que usaba 4 por servo. La cadera yaw no lleva ranura: la sujetan el suelo del tubo, con una ranura para la
   bocina de abajo, y la placa de caderas, con 4 tornillos.
4. **Cero:** antes de atornillar una pieza a las bocinas, se gira la bocina a mano, con el servo sin par, hasta que lea cerca del
   centro (2048):

   ```bash
   .venv/bin/python analysis/read_servo.py --label rodilla --supply-volts 7.4 --watch 10
   ```

   La pieza va en la postura cero del modelo (pierna recta, pie plano, brazo colgando); sus 4 tornillos casan con la bocina cada 90°.
   Lo que quede se corrige al final con `analysis/set_servo_offset.py`, con el robot en la postura cero.

**Herramientas:** destornillador de precisión de caña de Ø3,5 mm o menos y 50 mm o más (PH0 o llave hexagonal de 1,3 mm, según los
tornillos), y cinta de doble cara de espuma para el interior del tronco.

**Tornillos**, todos M2 autorroscantes avellanados del kit ([printed-parts.md](printed-parts.md)): M2 × 5 en las bocinas, M2 × 8 en
la bocina del hombro pitch, M2 × 5 en las cajas, M2 × 6 en las cajas de cadera yaw (por la placa de caderas, de 2,9 mm) y en las
tapas, y M2 × 5 de la placa de caderas al tubo. Si uno toca fondo antes de asentar, el siguiente más corto. El tornillo central de cada bocina viene puesto
en el servo; el hueco del brazo deja apretarlo.

## Orden

Cada paso es una unión; el número es el de `results/assembly_plan.json`. «Llega» es de qué lado se acerca lo que se mueve respecto a
lo que está quieto. Los servos de la articulación que se acaba de montar se giran a mano para dejar paso al destornillador. «Centrales» son los
tornillos centrales de las bocinas, que ya vienen puestos: solo se comprueba que estén apretados.

### 1. Parte baja de las dos piernas, en el banco

Igual en las dos piernas (pasos 1 a 8 la izquierda y 18 a 25 la derecha):

| Paso | Qué se mueve | Adónde | Llega | Tornillos |
|---|---|---|---|---|
| 1 | Servo de cadera roll | Bloque de cadera | Desde fuera de la pierna | 6 a la caja |
| 2 | Servo de tobillo roll | Bloque de tobillo | De abajo | 4 a la caja |
| 3 | Eslabón de cadera | Bocinas de cadera roll | De la derecha del robot | 8 de bocina y 2 centrales |
| 4 | Servo de rodilla | Muslo | De abajo | 4 a la caja |
| 5 | Espinilla | Bocinas de rodilla | De detrás | 8 de bocina y 2 centrales |
| 6 | Pie | Bocinas de tobillo roll | De la derecha del robot | 8 de bocina y 2 centrales |
| 7 | Servo de tobillo pitch | Bloque de tobillo | De arriba | 4 a la caja |
| 8 | Muslo, rodilla y espinilla | Bocinas de tobillo pitch | De detrás | 8 de bocina y 2 centrales |

Los pasos 1 y 2 van antes que 7 y 12: con el servo de tobillo pitch o el de cadera pitch puesto, sus tornillos de caja quedan tapados.
Del 6 al 8, el pie se atornilla antes de meter el tobillo pitch por la misma razón; los tornillos de detrás del pie se alcanzan por la
ventana de la pared del bloque de tobillo.

### 2. Caderas y pierna izquierda, en el banco

| Paso | Qué se mueve | Adónde | Llega | Tornillos |
|---|---|---|---|---|
| 9 | Servo de cadera yaw izquierdo, con sus dos cables enchufados | Placa de caderas | De abajo | 4 M2 × 6 a la caja |
| 10 | Eslabón de cadera, con el bloque y la cadera roll | Bocina de abajo de cadera yaw | De detrás | 4 de bocina y 1 central |
| 11 | Servo de cadera pitch | Bloque de cadera | De abajo | 4 a la caja |
| 12 | Parte baja de la pierna (paso 8) | Bocinas de cadera pitch | De delante | 8 de bocina y 2 centrales |

Las tomas de la cadera yaw quedan bajo la placa de caderas: sus dos cables se enchufan antes del paso 9 y salen por los huecos de la
placa.

### 3. Tronco y brazo izquierdo

| Paso | Qué se mueve | Adónde | Llega | Tornillos |
|---|---|---|---|---|
| 13 | Tapa delantera, con el interruptor encajado | Tubo del tronco | De delante | 4 M2 × 6 |
| 14 | Servo de hombro pitch izquierdo | Tubo | De detrás, y los últimos 8 mm hacia fuera, contra la pared | 4 a la caja, desde dentro |
| 15 | Eslabón de hombro | Bocina de hombro pitch | Desde fuera (izquierda) | 4 M2 × 8 y 1 central |
| 16 | Servo de hombro roll | Eslabón de hombro | De abajo | 4 a la caja |
| 17 | Brazo | Bocinas de hombro roll | Desde fuera | 8 de bocina y 2 centrales |

El brazo se monta por partes porque cada pieza tapa los tornillos de la anterior: el servo de hombro roll los del eslabón a la bocina,
y el brazo los del servo de hombro roll.

### 4. Brazo derecho, cuello y pierna derecha

| Paso | Qué se mueve | Adónde | Llega | Tornillos |
|---|---|---|---|---|
| 26 | Servo de hombro pitch derecho | Tubo | De detrás, y los últimos 8 mm hacia fuera | 4 a la caja, desde dentro |
| 27 | Servo de cuello | Techo del tubo | De detrás, por dentro del tubo, y los últimos 4 mm de abajo arriba, contra el techo | 4 a la caja |
| 28 | Eslabón de hombro derecho | Bocina de hombro pitch | Desde fuera (derecha) | 4 M2 × 8 y 1 central |
| 29 | Servo de hombro roll derecho | Eslabón de hombro | De abajo | 4 a la caja |
| 30 | Brazo derecho | Bocinas de hombro roll | Desde fuera | 8 de bocina y 2 centrales |
| 31 | Servo de cadera yaw derecho, con sus dos cables enchufados | Eslabón de cadera derecho (paso 20) | De delante | 4 de bocina y 1 central |
| 32 | Servo de cadera pitch | Bloque de cadera | De abajo | 4 a la caja |
| 33 | Parte baja de la pierna | Bocinas de cadera pitch | De delante | 8 de bocina y 2 centrales |
| 34 | Pierna derecha entera | Placa de caderas, junto a la izquierda | De abajo | 4 M2 × 6 a la caja |

La pierna derecha se monta entera antes de unirla a la placa: los tornillos de dentro de la cadera pitch de cada pierna quedan tapados
por el servo de cadera pitch de la otra.

### 5. Caderas en el tronco, interior y tapa trasera

| Paso | Qué se mueve | Adónde | Llega | Tornillos |
|---|---|---|---|---|
| 35 | Placa de caderas con las dos piernas | Tubo | De detrás, por la boca de atrás: las bocinas de abajo por las ranuras del suelo y los bordes de la placa bajo los rebordes de las paredes, hasta los tacos de delante | 2 M2 × 5 a los tacos del tubo, desde la boca de atrás |
| — | Interior: IMU, placa del bus y regulador con cinta de espuma, por debajo de la placa; cables; batería sobre la placa | Tubo | De detrás | — |
| 36 | Tapa trasera | Tubo | De detrás | 4 M2 × 6 |

## Cables

Cada pierna es una rama del bus en cadena, y cada brazo y el cuello otra; cada rama sale de una toma de la placa del bus
([printed-parts.md](printed-parts.md#cables), `results/cable_routes.json`):

| Rama | Cables, en orden | Largo |
|---|---|---|
| Cada pierna | Placa → cadera yaw | 8 cm |
| | Cadera yaw → cadera roll → cadera pitch | 15 cm |
| | Cadera pitch → tobillo pitch | **16 cm o más: no hay** (paso 6.3) |
| | Tobillo pitch → tobillo roll → rodilla | 15 cm |
| Cada brazo | Placa → hombro pitch → hombro roll | 15 cm |
| Cuello | Placa → cuello | 15 cm |

Las tomas de cada servo están junto a la bocina libre, debajo del brazo de la pieza que gira (0,5 mm de holgura): conviene enchufar los
dos cables de cada servo antes de atornillar la pieza de sus bocinas, y dejarlos por el recorrido de `analysis/cable_routes.py`. En el
hombro, el cable se enrolla alrededor del resalte del eslabón antes del paso 15. Las ramas se enchufan a la placa del bus con el
interior, antes de la tapa trasera.

## Qué no se ha comprobado

- Todo con piezas reales: es el CAD con holguras de 0,5 mm (E).
- El destornillador (Ø3,5 × 50 mm, E) y la mano que sujeta las piezas.
- Que 4 tornillos por caja (6 en la cadera roll) basten. Era lo del robot anterior, que se movió bien, pero no se ha calculado.
- Que la placa de caderas entre a la primera bajo los rebordes con las dos piernas colgando (en el CAD, sin holgura con el reborde ni
  con el suelo), y que no baile.
- Que los brazos de una U se abran 1 mm (E) al meter el servo, donde hace falta.
- Los giros al meter una pieza: solo caminos rectos o de dos tramos.
- Cuándo enchufar cada cable: el plan no cuenta los cables, y que la clavija pase por el hueco de la placa está sin probar.
- El interior del tronco, que se monta como un solo bloque, y la cabeza, sin dibujar.

## Cómo reproducirlo

Unos dos minutos:

```bash
.venv/bin/python analysis/plan_assembly.py
```
