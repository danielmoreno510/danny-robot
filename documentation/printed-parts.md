# Piezas impresas

**Estado, 6 de diciembre de 2026:** dibujadas y comprobadas las piezas de la pierna, el tronco (tubo y dos tapas), el eslabón de hombro y el brazo.
Falta la cabeza, y en el tronco el soporte de la Orange Pi y las ventanas de los cables.

Cada pieza es una lista de cajas y cilindros que se suman y se restan, escrita en `analysis/printed_parts.py` con las medidas de
`analysis/robot_design.py`. Con esa lista se hacen tres cosas: la comprobación y las STL para imprimir (`analysis/check_printed_parts.py`),
y el dibujo en Fusion (`cad/fusion/BuildPrintedParts`). Fusion y Python dan el mismo volumen, con menos de un 0,1 % de diferencia (los
cilindros de Python son polígonos de 48 lados). Las cifras salen de `results/printed_parts.json`.

## Cómo se unen a los servos

- **Brazo sobre una bocina:** placa de 2,5 mm a 3 mm de la caja, con un resalte de Ø16 y 0,55 mm que baja hasta apoyar en la bocina
  (que sobresale 2,55), atornillado con cuatro M2 avellanados. Es lo que gira con la bocina. Los brazos de una U van sobre las dos
  bocinas. El resalte gira dentro del hueco de R8,6 de la placa de sujeción, con 0,6 mm de holgura.
- **Placa de sujeción:** placa de 2,5 mm pegada a una cara de bocina de la caja, con el mismo contorno que la caja, un hueco de R8,6 para
  la bocina y cuatro M2 avellanados en los agujeros de las esquinas. Queda entre la caja y el brazo que gira, a 0,5 mm de él. Como no
  sale del contorno de la caja, no choca con nada que no chocara ya con la caja.

Datos del servo: bocina de Ø16 con ocho agujeros de Ø1,6 cada 45° en un círculo de Ø12, y cuatro agujeros de fijación de Ø1,6 en las
esquinas de cada cara de bocina, a 30 × 16 y centrados en la caja (plano oficial; el dueño confirmó el 6 de diciembre los cuatro de cada
cara y que hay tornillos de cabeza plana de muchos largos). La bocina sobresale 2,55 mm de la caja (27,9 de bocina a bocina, medido
el 6 de diciembre), y la cabeza del tornillo central mide Ø5 y sobresale 0,6 o 1,1 mm más: cada brazo lleva un hueco de Ø6 para ella.

## Criterios

| Criterio | Resultado |
|---|---|
| Holgura de 0,5 mm o más (tolerancia de impresión, E) con todo lo de otro cuerpo de la misma pierna, del mismo brazo o del tronco: piezas, cajas de servo, bocinas y las cajas envolventes de lo que aún no está dibujado | **Cumple** en las 2 545 posturas |
| Salida del cable de las dos tomas de cada servo (posición estimada, E): 0,5 mm o más con todo, también con las piezas de su mismo cuerpo, la batería y la Orange Pi | **Cumple**, provisional |
| Dentro del tronco: ninguna pieza se mete en una caja de servo, y quedan 0,5 mm o más hasta la batería y la Orange Pi | **Cumple** |
| La batería sale hacia atrás quitando solo la tapa trasera | **Cumple** |
| La masa de `robot_design.py` es la del CAD, a 0,5 g o menos | **Cumple**: 55,6 g por pierna, 20,1 por brazo (hombro y brazo) y 70,1 el tronco |
| Paredes de 2,5 mm o más; 2 mm en la carcasa del tronco, la de la arquitectura | **Cumple**: todas las placas tienen 2,5 mm; el puente de la cadera, 5; el tronco y la barra del brazo, sin tornillos, 2; el tronco, 2,5 donde sujeta una caja |

Recorridos: cadera yaw por todo su rango; cadera roll y pitch en rejilla de 0,1 rad; cadera pitch y rodilla en rejilla, con la rodilla
hasta 1,6 rad con la pierna adelante o recta y hasta 1,0 con la pierna atrás; rodilla de 0 a 2,4 en la sentadilla (cadera −1,5);
tobillo pitch y roll en rejilla de 0,05 rad; tobillo pitch por todo su rango en la sentadilla; y hombro pitch y roll en rejilla de
0,1 rad, por todo su rango. Cada recorrido mira las parejas con algo del miembro que se mueve.

**Cambios que trajo la comprobación:**

- **Pie de 70 a 68 mm:** el talón quedaba a 0,13 mm de la caja de cadera roll en la sentadilla con el tobillo a +1 rad. Se recortó 2 mm,
  con la punta en su sitio.
- **Cadera pitch hacia atrás, de 0,9 a 0,8 rad:** a 0,82, la caja de rodilla llega a 0,5 mm de la placa que sujeta la caja de cadera roll
  por delante. Para caminar hacia atrás basta: la marcha generada no pasa los topes.
- **Resalte sobre la bocina:** la bocina sobresale 2,55 mm y no 3, así que el brazo quedaba a 0,45 mm de ella. Para no adelgazar las
  placas de sujeción por debajo de 2,5 mm, cada brazo lleva un resalte que apoya en la bocina. Las piezas con brazos ganan 0,2-0,4 g y
  los tornillos de bocina pasan de M2 × 6 a M2 × 7.
- **Criterio de masa:** hasta ahora era quedar por debajo de la estimada; con todas las piezas de la pierna dibujadas, `robot_design.py`
  usa la masa del CAD. La estructura pasa de 232 a 241 g, y el robot, de 809 a 818 g, con el resalte. Con el tronco (70,1 g, estimado
  en 75) y el hombro (5,9 g, estimado en 4), 240 y 817 g; con el brazo (14,6 g, estimado en 14), 241 y 818 g.
- **Barra del brazo a ras de fuera:** con 16 mm de ancho, a ras de la cara de dentro de la U, tocaba el tronco con el hombro roll a
  −0,1 rad y la pierna al apoyarse en un pie. Se dejó de 12 × 12 mm y a ras de la cara de fuera: se imprime tumbada sobre esa cara y
  queda 2 mm más lejos del cuerpo. La mano se movió con ella en el modelo (`ARM_BAR_Y`).
- **Salidas de cable:** las dos tomas de cada servo están junto a la bocina libre, y la clavija entra paralela al eje. La
  salida del cable (toma medida de 4,8 mm a partir del borde de la bocina; cable doblado hacia el borde hasta 2,5 mm fuera de la caja y
  bajando 6 mm por la cara ancha, E) chocaba con las placas de sujeción, que llevan ahora un hueco encima, a 0,5 mm. Por debajo del brazo que
  gira, a 3 mm de la caja, queda 0,5 mm. En la cadera yaw y el hombro pitch, una toma da contra la pared del tronco: los dos cables
  salen por el otro borde, y el de esa toma cruza la cara más allá de la bocina. La batería sube 2 mm para dejar sitio a los cables de
  cadera yaw. Con la toma medida, más corta que la estimada de 8 mm, el hueco es menor: el robot queda en 815 g.
- **Rejilla de cadera pitch y rodilla:** se añadió al dibujar el muslo y la cadera, con las posturas que hacen falta. Con la pierna atrás,
  la rodilla no puede doblarse del todo; queda como límite para el entrenamiento (tabla de abajo).

Los cálculos de la arquitectura se repitieron con estos cambios y siguen cumpliendo ([architecture.md](architecture.md)).

**Rodilla máxima sin choque según la cadera pitch** (el tobillo o la espinilla tocan el bloque o el eslabón de cadera; medido con 0,5 mm
de holgura, antes de bajar el tope a 0,8): cadera 0 → 1,95 rad; 0,2 → 1,8; 0,4 → 1,65; 0,6 → 1,4; 0,8 → 1,15. La política entrena con
colisiones, así que lo aprende; no hace falta en ninguna postura de los requisitos.

## Piezas

Masa por lado, salvo las del tronco, que son una sola pieza; en PETG macizo (las paredes de 2,5 mm salen macizas con boquilla de 0,4).

| Pieza | Masa | Qué es | Tornillos por lado |
|---|---|---|---|
| Pie | 11,4 g | Planta de 68 × 36 × 3 mm y la U de tobillo roll | 8 M2 × 7 a las bocinas |
| Suela | 3,0 g (TPU) | 1 mm bajo la planta, en la misma impresión (multimaterial) | — |
| Bloque de tobillo | 10,3 g | Placas de sujeción en las cuatro caras de las dos cajas, pared contra la cara delantera de la caja de pitch, cubierta hasta la de roll por encima de lo que barre el brazo del pie, y puente sobre la caja de roll | 16 a las cajas |
| Espinilla | 8,1 g | Dos placas de la bocina de rodilla a la de tobillo pitch, unidas por el lomo de atrás | 16 M2 × 7 a las bocinas |
| Muslo | 6,4 g | La U de cadera pitch con su travesaño, y las placas de sujeción de la caja de rodilla, que suben hasta él | 8 M2 × 7 a las bocinas y 8 a la caja |
| Bloque de cadera | 10,7 g | Placas de sujeción en las cuatro caras de las dos cajas, pared detrás de la caja de pitch, puente de 5 mm hasta la de roll y puente sobre la caja de roll | 16 a las cajas |
| Eslabón de cadera | 6,4 g | Placa bajo la bocina de cadera yaw, la U de cadera roll con su travesaño arriba y la unión entre las dos | 12 M2 × 7 a las bocinas |
| Brazo | 14,6 g | La U sobre las bocinas de hombro roll, con el travesaño bajo la caja, y una barra hueca de 12 × 12 mm y 2 mm de pared, cerrada abajo, hasta la mano a 118 mm del suelo | 8 M2 × 7 a las bocinas |
| Eslabón de hombro | 5,7 g | Placa sobre la bocina de fuera del hombro pitch y placas de sujeción en las dos caras de la caja de hombro roll, unidas a ella | 4 M2 × 7 a la bocina y 8 a la caja |
| Tubo del tronco | 55,0 g | Suelo, techo y paredes laterales de 2 mm, abierto por delante y por detrás; placas de sujeción para las cajas de cadera yaw (abajo), hombro pitch (a los lados) y cuello (arriba); tacos de 5 mm en las ocho esquinas | 20 a las cajas (pieza entera) |
| Tapa delantera y tapa trasera | 7,6 g cada una | Placas de 2 mm con una ventana de 60 × 70 mm | 4 M2 × 6 a los tacos cada una |

Tornillos de bocina: M2 × 7 de cabeza plana, para 3,05 mm de brazo y resalte y 3 mm de rosca (E). Los de la caja atraviesan 2,5 mm de placa; su
largo depende del fondo de los agujeros, que se mira al montar. En total, por pierna: 44 a las bocinas y 40 a las cajas.

Las STL, en mm y en su sitio del robot, están en `cad/parts/` (`muslo_izquierda.stl`, `bloque de cadera_derecha.stl`, `tubo del tronco.stl`...).

**El tronco** es un tubo que se imprime de pie sobre una de sus bocas, sin soportes, con dos tapas atornilladas. Las cajas de cadera
yaw se atornillan desde abajo, las de hombro pitch desde fuera y la del cuello desde arriba, cada una con su bocina asomando por un hueco
de R8,6. Donde sujeta una caja, la pared crece 0,5 mm hasta los 2,5 de una placa de sujeción, y el eslabón que gira queda a 0,5 mm. La
batería va sobre las cajas de cadera yaw y sale por detrás quitando la tapa trasera. La ventana de la delantera ventila la Orange Pi.

## Qué no se ha comprobado

- Choques entre las dos piernas con las piezas reales: los cubre `check_servo_layout.py` con cajas.
- La salida del cable fuera de la toma: cuánto sube el cable sobre la cara antes de doblarse, cuánto sale de la cara ancha y lo que
  baja por ella (E). La toma sí está medida a lo largo; su fondo hacia dentro de la caja (4,5 mm), no.
- El recorrido de cada cable entre servos y si llegan los de 8 y 15 cm.
- Resistencia y rigidez. Las placas de sujeción son finas junto al hueco de la bocina: entre el avellanado y el hueco quedan unos 0,5 mm.
- Cómo se imprime cada pieza y con qué soportes.
- El fondo de los agujeros de la caja y de la bocina, que decide el largo de los tornillos.
- En el tronco: cómo se sujeta la Orange Pi (hacen falta sus agujeros, con la placa en mano) y la batería (de momento, apoyada y cerrada
  por la tapa), y dónde van la IMU, el regulador, el adaptador del bus y el interruptor.
- Choques del brazo con la pierna con las piezas reales. `check_servo_layout.py` los busca con cajas: el brazo cabe en las suyas, pero
  las piezas de la pierna salen algo de las de la pierna. Tampoco la cabeza con el tronco: la cabeza no está dibujada.
- Resistencia del brazo: con medio robot apoyado en la mano (4 N a 122,5 mm del eje de hombro roll), la barra trabaja a 2,1 MPa (E,
  flexión; el PETG aguanta más de 10 entre capas). Sin comprobar la U ni los tornillos.
- Que los tacos de 5 mm aguanten los tornillos de las tapas, roscados en PETG con un agujero de Ø1,6 (E).

## Cómo reproducirlo

Tarda unos dos minutos y medio:

```bash
.venv/bin/python analysis/check_printed_parts.py
```

Para verlas en Fusion, con Fusion abierto y DannyBridge activado (abre un documento nuevo):

```bash
.venv/bin/python analysis/run_fusion_script.py BuildPrintedParts
```
