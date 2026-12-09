# Piezas impresas

**Estado, 9 de diciembre de 2026:** dibujadas y comprobadas las piezas de la pierna, el tronco (tubo, dos tapas y placa de caderas), el eslabón de hombro y el brazo,
el recorrido de los cables de la pierna, del brazo y de dentro del tronco ([Cables](#cables)), dónde va cada componente del tronco, y
un orden de montaje en el que cada servo entra y cada tornillo se alcanza ([assembly.md](assembly.md)).
Falta la cabeza, y en el tronco los soportes: de la Orange Pi (con la placa en mano), de la batería y de los demás componentes.

Cada pieza es una lista de cajas y cilindros que se suman y se restan, escrita en `analysis/printed_parts.py` con las medidas de
`analysis/robot_design.py`. Con esa lista se hacen tres cosas: la comprobación y las STL para imprimir (`analysis/check_printed_parts.py`),
y el dibujo en Fusion (`cad/fusion/BuildPrintedParts`). Fusion y Python dan el mismo volumen, con menos de un 0,1 % de diferencia (los
cilindros de Python son polígonos de 48 lados). Las cifras salen de `results/printed_parts.json`.

## Cómo se unen a los servos

- **Brazo sobre una bocina:** placa de 2,5 mm a 3 mm de la caja, con un resalte de Ø16 y 0,55 mm que baja hasta apoyar en la bocina
  (que sobresale 2,55), atornillado con cuatro M2 avellanados. Es lo que gira con la bocina. Los brazos de una U van sobre las dos
  bocinas. El resalte gira dentro del hueco de R8,6 de la placa de sujeción, con 0,6 mm de holgura.
- **Placa de sujeción:** placa de 2,5 mm pegada a una cara de bocina de la caja, con el mismo contorno que la caja, un hueco de R8,6 para
  la bocina y cuatro M2 avellanados en los agujeros de las esquinas (menos donde lleva ranura, abajo). Queda entre la caja y el brazo que gira, a 0,5 mm de él. Como no
  sale del contorno de la caja, no choca con nada que no chocara ya con la caja.

Datos del servo: bocina de Ø16 con ocho agujeros de Ø1,6 cada 45° en un círculo de Ø12, y cuatro agujeros de fijación de Ø1,6 en las
esquinas de cada cara de bocina, a 30 × 16 y centrados en la caja (plano oficial; el dueño confirmó el 6 de diciembre los cuatro de cada
cara y que hay tornillos de cabeza plana de muchos largos). La bocina sobresale 2,55 mm de la caja (27,9 de bocina a bocina, medido
el 6 de diciembre), y la cabeza del tornillo central mide Ø5 y sobresale 0,6 o 1,1 mm más: cada brazo lleva un hueco de Ø6 para ella.

## Criterios

| Criterio | Resultado |
|---|---|
| Holgura de 0,5 mm o más (tolerancia de impresión, E) con todo lo de otro cuerpo de la misma pierna, del mismo brazo o del tronco: piezas, cajas de servo, bocinas y las cajas envolventes de lo que aún no está dibujado | **Cumple** en las 2 545 posturas |
| Salida del cable de las dos tomas de cada servo (toma medida a lo largo; el doblez del cable, E): 0,5 mm o más con todo, también con las piezas de su mismo cuerpo, la batería y la Orange Pi | **Cumple** |
| Dentro del tronco: ninguna pieza se mete en una caja de servo; cada componente (batería y su conector, Orange Pi, IMU, placa del bus, regulador e interruptor, E) queda a 0,5 mm o más de las piezas, de las cajas de servo, de los demás componentes y de todo lo que se mueve, salvo de la pieza a la que va sujeto, que toca sin meterse en ella. La batería sale por detrás sin tocar nada fijo, cables incluidos (`check_cable_routes.py`) | **Cumple** |
| La batería sale hacia atrás quitando solo la tapa trasera | **Cumple** |
| La masa de `robot_design.py` es la del CAD, a 0,5 g o menos | **Cumple**: 52,2 g por pierna, 20,4 por brazo (hombro y brazo) y 76,5 el tronco |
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
  los tornillos de bocina, más largos ([Tornillos](#piezas)).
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
  cadera yaw. Con la toma medida, más corta que la estimada de 8 mm, el hueco es menor.
- **Hombro separado 3 mm del tronco** (7 de diciembre): el cable del brazo no podía cruzar el hombro pitch, que gira 4,1 rad, por
  ningún sitio (ver [Cables](#cables)). El eslabón de hombro, y con él el brazo, se separa 3 mm más de la pared, que queda a 4 mm del
  eslabón, y el cable se enrolla en ese hueco. El resalte crece 3 mm, el eslabón pasa de 5,7 a 6,3 g y sus tornillos de bocina, de M2 × 6 a M2 × 8 ([Tornillos](#piezas)).
- **Pasos de cable:** donde un cable atraviesa una pieza de su mismo cuerpo, la pieza lleva un hueco alrededor del tramo
  (`cable_routes.passages`): en el suelo y la pared del tronco, en el eslabón de hombro y en el bloque de tobillo. Los tramos libres (el que baja del tronco a la cadera yaw)
  tienen un paso 5 mm más ancho: con 4, el cable quedaba a 0,36 mm del borde del agujero del suelo con la cadera yaw a +0,5 rad. El
  tronco baja de 70,1 a 69,3 g y el eslabón, a 6,2. El robot queda en 816 g.
- **Montaje** (7 de diciembre, `analysis/plan_assembly.py`, [assembly.md](assembly.md)): cuatro tornillos de caja los tapaba su
  propia pieza, los servos no entraban en su sitio con las bocinas puestas y la segunda pierna no se podía unir al tronco. Cambios:
  - **Ranuras para la bocina:** los servos que van entre dos placas (tobillo roll y pitch, rodilla, cadera roll y pitch, hombro roll)
    entran deslizando con sus bocinas puestas: cada placa lleva una ranura del ancho del hueco de la bocina hasta un borde, hacia el
    extremo corto de la caja (hacia un lado, en la cadera roll). Los tornillos que caen en la ranura no se ponen: cada caja queda con
    4 (6 la cadera roll), en el extremo largo, como en el robot anterior, que usaba 4 por servo y se movió bien. Donde entre la
    ranura y el borde quedaría una tira más estrecha que una pared (1,4 mm a los lados; 0,9 en la cadera roll), la ranura llega al
    borde: esa tira no sujetaba nada y se imprimía en el aire (auditoría del 8 de diciembre). Sin comprobar: que 2 tornillos por
    placa, en una esquina, aguanten el par de bloqueo (la auditoría estima 27 N por tornillo, E); se ve en el paso 6.1.
  - **Cadera yaw con placa aparte** (9 de diciembre): hasta entonces su placa de arriba era del tubo y sus tornillos entraban desde
    dentro, pero la auditoría del 8 encontró que el servo no entraba con la bocina de arriba puesta: chocaba con esa placa y con las
    guías de la batería (el plan de montaje solo modelaba la bocina de abajo). El dueño no quiere quitar bocinas, y una ranura en esa
    placa dejaba la mitad de atrás de la caja sin nada encima: con un par de cabeceo de un signo, la caja giraría sobre los dos
    tornillos de delante. Ahora la sujeta por arriba la **placa de caderas**, una pieza aparte que se atornilla a los dos servos de
    cadera yaw en la mesa (4 tornillos cada uno) y entra con las dos piernas por la boca de atrás. El suelo conserva su ranura para la
    bocina de abajo; las de arriba quedan en los huecos de la placa. Por arriba, los bordes de la placa entran 1,5 mm bajo un reborde
    de cada pared, fuera de la bocina; por abajo, las cajas apoyan en el suelo; dos tornillos, desde la boca de atrás, la fijan hacia
    delante a dos tacos del tubo. Es también el suelo de la batería, y une las dos caderas: la placa del tubo, en voladizo desde la
    pared, ya no está. El tronco pasa de 71,6 a 76,5 g, con una ventana entre las cajas para aligerar la placa.
  - **Pared del bloque de cadera** más baja, hasta 9,5 mm por encima del eje de cadera pitch, y **pared del bloque de tobillo** 6 mm
    más baja, con una ventana frente a los tornillos de detrás del pie: tapaban tornillos de la propia pieza.
  - **Tacos de abajo de la tapa trasera** hacia dentro, a 15 mm del centro: chocaban con la caja de cadera yaw al meterla.
  Con esto y las ranuras, el bloque de cadera pasa de 10,7 a 9,1 g, el de tobillo de 10,3 a 8,8, el muslo de 6,4 a 6,2, el eslabón de hombro de 6,2 a 6,0 y el tronco de 72,7 a 71,6; el robot queda en 811 g. Sin las tiras junto a las ranuras (auditoría del 8 de diciembre), el bloque de cadera queda en 8,8 g, el de tobillo en 8,5, el muslo en 6,0 y el eslabón de hombro en 5,8.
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
| Pie | 11,4 g | Planta de 68 × 36 × 3 mm y la U de tobillo roll | 8 M2 × 5 a las bocinas |
| Suela | 3,0 g (TPU) | 1 mm bajo la planta, en la misma impresión (multimaterial) | — |
| Bloque de tobillo | 8,5 g | Placas de sujeción en las cuatro caras de las dos cajas, pared contra la cara delantera de la caja de pitch con una ventana para los tornillos del pie, cubierta hasta la de roll por encima de lo que barre el brazo del pie, y puente sobre la caja de roll | 8 M2 × 5 a las cajas |
| Espinilla | 8,1 g | Dos placas de la bocina de rodilla a la de tobillo pitch, unidas por el lomo de atrás | 16 M2 × 5 a las bocinas |
| Muslo | 6,0 g | La U de cadera pitch con su travesaño, y las placas de sujeción de la caja de rodilla, que suben hasta él | 8 M2 × 5 a las bocinas y 4 a la caja |
| Bloque de cadera | 8,8 g | Placas de sujeción en las cuatro caras de las dos cajas, pared detrás de la caja de pitch, puente de 5 mm hasta la de roll y puente sobre la caja de roll | 10 M2 × 5 a las cajas |
| Eslabón de cadera | 6,4 g | Placa bajo la bocina de cadera yaw, la U de cadera roll con su travesaño arriba y la unión entre las dos | 12 M2 × 5 a las bocinas |
| Brazo | 14,6 g | La U sobre las bocinas de hombro roll, con el travesaño bajo la caja, y una barra hueca de 12 × 12 mm y 2 mm de pared, cerrada abajo, hasta la mano a 118 mm del suelo | 8 M2 × 5 a las bocinas |
| Eslabón de hombro | 5,8 g | Placa sobre la bocina de fuera del hombro pitch, 3 mm más lejos de la bocina que en las demás articulaciones (el resalte llena ese hueco y alrededor de él se enrolla el cable del brazo), y placas de sujeción en las dos caras de la caja de hombro roll, unidas a ella | 4 M2 × 8 a la bocina y 4 M2 × 5 a la caja |
| Tubo del tronco | 53,5 g | Suelo, techo y paredes laterales de 2 mm, abierto por delante y por detrás; placas de sujeción para las cajas de cadera yaw (el suelo, sin tornillos), hombro pitch (a los lados) y cuello (arriba); ranuras del suelo para la bocina de cadera yaw; tacos de 5 mm en las ocho esquinas; rebordes para la placa de caderas, con sus dos tacos, y la guía de arriba de la batería | 12 M2 × 5 a las cajas (pieza entera) |
| Placa de caderas | 6,0 g | Placa de 2,9 mm sobre las dos cajas de cadera yaw, de pared a pared, con los huecos de sus bocinas de arriba y de sus cables, una ventana entre las cajas y dos tacos delante, que son el tope de la batería | 8 M2 × 6 a las cajas y 2 M2 × 5 a los tacos del tubo (pieza entera) |
| Tapa delantera | 8,8 g | Placa de 2 mm con una ventana de 60 × 58 mm y, encima, el hueco del interruptor (19 × 13 mm, E) | 4 M2 × 6 a los tacos |
| Tapa trasera | 8,2 g | Placa de 2 mm con una ventana de 60 × 70 mm y dos topes detrás de la batería | 4 M2 × 6 a los tacos |

**Tornillos:** M2 autorroscantes avellanados del kit del dueño (cabeza de Ø3,56 mm; largos de 4, 5, 6, 8, 10, 12, 16 y 20 mm, con
la cabeza). El fondo de los agujeros de la bocina y de la caja no se ha medido, así que la rosca que entra se toma del robot anterior
(diciembre de 2026), que se montó y se movió bien: M2 × 6 por placas de 2,8 mm a las bocinas, unos 2,3 mm de rosca, y quizá 3,1 con
M2 × 8 por 4 mm; M2 × 5 a las cajas; los M2 entraron en las bocinas «con poca presión». `screw_length` en `printed_parts.py` elige el
más largo del kit que deja 2,0 mm de rosca o más, con la cabeza hundida 0,12 mm en el avellanado de Ø3,8, y como mucho 2,25 mm en la
bocina, que sobresale 2,55 mm de la caja (0,3 mm de margen, E, para que la punta no llegue a la caja; auditoría del 8 de diciembre) o
3,3 mm en la caja (E):

| Unión | Placa | Tornillo | Rosca |
|---|---|---|---|
| Bocinas (brazo y resalte) | 3,05 mm | M2 × 5 | 2,1 mm |
| Bocina de hombro pitch (resalte 3 mm más largo) | 6,05 mm | M2 × 8 | 2,1 mm |
| Cajas de servo (placa de sujeción) | 2,5 mm | M2 × 5 | 2,6 mm |
| Cajas de cadera yaw (placa de caderas) | 2,9 mm | M2 × 6 | 3,2 mm |
| Placa de caderas a los tacos del tubo | 2,5 mm | M2 × 5 | 2,6 mm de los 5 del taco |
| Tapas a los tacos del tubo | 2 mm | M2 × 6 | 4,1 mm de los 5 del taco |

Si uno toca fondo antes de que la cabeza asiente, se cambia por el siguiente más corto, M2 × 4 (1,1 mm de rosca en la bocina: avisar si pasa).
En total, por pierna: 44 a las bocinas y 22 a las cajas (`case_screws` en `printed_parts.py` los cuenta de la geometría).

Las STL, en mm y en su sitio del robot, están en `cad/parts/` (`muslo_izquierda.stl`, `bloque de cadera_derecha.stl`, `tubo del tronco.stl`...).

**El tronco** es un tubo que se imprime de pie sobre su boca de delante, con dos tapas atornilladas y la placa de caderas. Las
cajas de cadera yaw apoyan en el suelo y las sujeta por arriba la placa de caderas; las de hombro pitch se atornillan desde fuera y la
del cuello desde arriba, cada una con su bocina asomando por un hueco de R8,6. Donde sujeta una caja, la pared crece 0,5 mm hasta los
2,5 de una placa de sujeción, y el eslabón que gira queda a 0,5 mm. La batería va sobre la placa de caderas, con los tacos de la placa
delante, una guía de 2 mm en cada pared por encima, y dos topes de la tapa trasera detrás. Sale por detrás deslizándose sobre la
placa, quitando la tapa y desenchufando su conector, que queda por encima de su camino. La placa lleva un hueco donde los cables de
cadera yaw cruzan la cara del servo, y sus tacos quedan fuera de los cables que suben delante de la batería. La
ventana de la delantera ventila la Orange Pi, y por encima asoma el interruptor. En el suelo van la IMU, en el centro de la pelvis, y
delante la placa del bus y el regulador (`TORSO_CONTENTS` en `robot_design.py`, medidas de tienda, E), pegados con cinta de doble cara
de espuma: así el tubo no depende de los agujeros de unas placas que aún no hay, y la espuma aísla la IMU de las vibraciones. La Orange
Pi irá en la tapa delantera, con tacos que se dibujan con la placa en mano: reimprimir la tapa es barato.

## Cómo imprimirlas

`analysis/choose_print_orientation.py` elige, para cada pieza, la cara de su caja que va sobre la cama: la que deja menos superficie
con voladizo de más de 45°, entre las que apoyan 100 mm² o más y 4 mm² por mm de alto (E; hasta el 8 de diciembre era 150 mm² para todas, y el muslo, sin las
tiras junto a la ranura, apoya 108 con 20 mm de alto y borde de adherencia); el pie va siempre con la suela abajo, que se imprime con él
(`results/print_orientation.json`). La cara se nombra en la postura del robot, para la pieza izquierda; la derecha es su simétrica
(si la izquierda va sobre su cara de la derecha, la derecha va sobre la de la izquierda). El soporte cuenta los techos de los
agujeros, que salen sin soporte, así que es un tope.

| Pieza | Cara sobre la cama | Voladizo | Apoyo | Alto |
|---|---|---|---|---|
| Pie | abajo | 66 mm² | 2448 mm² | 26,0 mm |
| Bloque de tobillo | arriba | 463 mm² | 560 mm² | 35,5 mm |
| Espinilla | detrás | 398 mm² | 449 mm² | 18,5 mm |
| Muslo | detrás | 315 mm² | 108 mm² | 20,0 mm |
| Bloque de cadera | derecha | 552 mm² | 450 mm² | 28,0 mm |
| Eslabón de cadera | detrás | 388 mm² | 312 mm² | 66,0 mm |
| Tubo del tronco | delante | 466 mm² | 756 mm² | 66,0 mm |
| Placa de caderas | abajo | 5 mm² | 1594 mm² | 8,9 mm |
| Tapa delantera del tronco | detrás | 0 mm² | 3458 mm² | 2,0 mm |
| Tapa trasera del tronco | detrás | 0 mm² | 2955 mm² | 13,0 mm |
| Eslabón de hombro | arriba | 149 mm² | 175 mm² | 34,0 mm |
| Brazo | izquierda | 916 mm² | 1418 mm² | 16,0 mm |

**Ajustes en ElegooSlicer** (Centauri Carbon 2, boquilla de 0,4): proceso «0.20mm Strength» con 6 paredes y relleno al 100 %, para
que salgan macizas como se calculó la masa; filamento «Elegoo PETG» (250 °C, cama a 70 °C); soporte normal automático solo desde la
cama, para que no entre en los agujeros de los tornillos. Los soportes de árbol fallan al cortar por línea de comandos. La pieza de
prueba (paso 6.1) está preparada así en `~/Downloads/danny_impresion/muslo_prueba_petg.3mf`, fuera del repositorio: el muslo izquierdo
apoyado por detrás, 27 min y 6,7 g con soporte y borde (ElegooSlicer, 8 de diciembre). El perfil de proceso se guarda con el
nombre «Danny PETG macizo 0.20 @CC2».

Se imprimen en PETG macizo (paredes de 2,5 mm con boquilla de 0,4), y el pie con su suela de TPU en la misma impresión. Las dos
piernas son 12 piezas (6 por lado, más la suela con cada pie) y el tronco, 4. Para comprobarlas:

```bash
.venv/bin/python analysis/choose_print_orientation.py
```

Tornillos, todos M2 de cabeza plana, sumados de las piezas de `analysis/printed_parts.py` (los dos lados):

| Dónde | Piernas | Tronco | Brazos | Total |
|---|---|---|---|---|
| Bocinas, M2 × 5 | 88 | — | 16 | 104 |
| Bocina de hombro pitch, M2 × 8 | — | — | 8 | 8 |
| Tapas a los tacos del tubo, M2 × 6 | — | 8 | — | 8 |
| Cajas de servo, M2 × 5 | 44 | 12 | 8 | 64 |
| Cajas de cadera yaw, M2 × 6 | — | 8 | — | 8 |
| Placa de caderas al tubo, M2 × 5 | — | 2 | — | 2 |

Del kit (3 × 100 de cada largo) se usan 170 M2 × 5, 16 M2 × 6 y 8 M2 × 8: alcanza.

## Cables

Recorrido de cada cable del bus en `analysis/cable_routes.py`, comprobado con `analysis/check_cable_routes.py` en las mismas posturas
que las piezas (`results/cable_routes.json`, lado izquierdo; el derecho es simétrico, salvo dentro del tronco, donde se comprueban
los dos). Criterios, fijados antes de trazar: en la peor postura sobran 10 mm o más del cable de 8 o 15 cm que se asigna; 0,5 mm o más
entre el cable y todo lo que se mueve respecto a él; con lo de su mismo cuerpo, no se mete en nada; en el hombro, el cable enrollado
cabe en el hueco; y dentro del tronco, dos cables no se meten uno en otro (pueden tocarse).

**Cómo cruza cada articulación:** el cable sale de la toma hacia el borde de la caja, sube por ese borde hasta la altura de la cara de
fuera de la U de la bocina libre y la cruza sobre el eje, donde al girar solo se tuerce. En la cadera pitch y la rodilla la U barre una
de las dos tomas por fuera; por esa toma entra, por debajo de la U, el cable que no cruza la articulación. En la rodilla no sirve ninguna
de las dos maneras para la toma de atrás, así que la rodilla va al final de la cadena: cadera yaw, roll, pitch, tobillo pitch, tobillo
roll y rodilla. La cadera yaw la cruza un tramo libre que baja del tronco a 20 mm del eje, por un agujero del suelo. El hombro pitch
gira 4,1 rad y no hay sitio sobre su eje: el cable sale del tronco por delante de la bocina y se enrolla alrededor del resalte del
eslabón, en un hueco de 4 mm entre la pared y el eslabón.

| Cable (por lado) | Largo en la peor postura | Cable | Sobra |
|---|---|---|---|
| Cadera yaw → cadera roll | 136,9 mm | 15 cm | 13,1 mm |
| Cadera roll → cadera pitch | 100,8 mm | 15 cm | 49,2 mm |
| Cadera pitch → tobillo pitch | 145,7 mm | **No llega**: hace falta uno de 16 cm o más | — |
| Tobillo pitch → tobillo roll | 72,2 mm | 15 cm (el de 8 queda corto) | 77,8 mm |
| Tobillo roll → rodilla | 133,6 mm | 15 cm | 16,4 mm |
| Hombro pitch → hombro roll | 127,0 mm, 54,9 de ellos enrollados | 15 cm | 23,0 mm |

Ningún cable se pellizca en ninguna postura: el más cerca, a 0,5 mm. En el hombro, el cable da de 0,26 a 4,36 rad alrededor del eje a 11,9 mm, y guarda 48,8
mm cuando está más recogido: 146 mm² de cable en un anillo de 408. **No cumple** por el cable de cadera pitch a tobillo pitch, que
recorre el muslo y la espinilla y sube por el borde en las dos puntas: con uno de 15 cm sobrarían 4,3 mm. El dueño decidirá si se
compran cables de 20 cm o se fabrican (7 de diciembre).

**Dentro del tronco** salen cinco ramas de la placa del bus. Las de las piernas van por el suelo hasta la toma de fuera de la cadera
yaw, que cruza la cara del servo; las de los hombros y la del cuello suben por el hueco de 6,5 mm entre la batería y la Orange Pi y
vuelven hacia atrás por encima de la batería. La alimentación va en pares de 18 AWG hechos a medida (Ø4 el par, E): del conector de la
batería, detrás de ella, al interruptor, y de ahí a la placa y al regulador.

| Cable | Largo | Cable | Sobra |
|---|---|---|---|
| Placa del bus → cadera yaw (por lado) | 64,8 mm | 8 cm | 15,2 mm |
| Placa del bus → hombro pitch (por lado) | 135,0 mm | 15 cm | 15,0 mm |
| Placa del bus → cuello | 92,9 mm | 15 cm | 57,1 mm |
| Batería → interruptor | 72,0 mm | A medida | — |
| Interruptor → placa del bus | 84,6 mm | A medida | — |
| Placa del bus → regulador | 29,0 mm | A medida | — |

En total, 13 cables de 15 cm, 2 de 8 y los 2 que faltan de 16 cm o más.

## Qué no se ha comprobado

- Choques entre las dos piernas con las piezas reales: los cubre `check_servo_layout.py` con cajas.
- La salida del cable fuera de la toma: cuánto sube el cable sobre la cara antes de doblarse, cuánto sale de la cara ancha y lo que
  baja por ella (E). La toma sí está medida a lo largo; su fondo hacia dentro de la caja (4,5 mm), no.
- Dónde se recoge el cable que sobra (hasta 78 mm en el de tobillo pitch a tobillo roll) sin que lo pellizque nada.
- Los cables de la Orange Pi: 5 V del regulador, UART a la placa del bus e I2C a la IMU. Hace falta la placa en mano para saber dónde
  quedan sus pines.
- La corriente por rama del bus, en el robot: en simulación, 1,40 A en 1 s como mucho para un criterio de 2 A (E,
  [robot-model.md](robot-model.md#corriente-por-rama-del-bus)), pero no se sabe cuánto aguantan el conector AMP 2.0 ni las pistas que
  unen las dos tomas de cada servo.
- Las medidas de la IMU, la placa del bus, el regulador, el interruptor y el conector, que son de tienda (E): no hay ninguno comprado.
- El cable real: su grosor (se supone de 1,2 × 3 mm, como un cilindro de Ø1,6, E), cómo se dobla y se tuerce sobre los ejes, y el
  enrollado del hombro: solo se compara el área del cable con la del anillo, sin ver si se sale por el borde (un aro en la pared del
  tronco lo sujetaría) ni si lo pellizcan la bocina o el eslabón al girar.
- La pared del tronco entre el hueco de la bocina de hombro pitch y el paso del cable: queda un alma de unos 0,5 mm (E), que quizá no
  se imprima bien.
- Las piezas en Fusion: `BuildPrintedParts` no se ha vuelto a ejecutar desde los pasos de cable y el hombro separado, así que no se ha
  comparado su volumen con el de Python.
- Resistencia y rigidez. Las placas de sujeción son finas junto al hueco de la bocina: entre el avellanado y el hueco quedan unos 0,5 mm.
- Si las holguras de 0,5 mm (E) salen bien con esta impresora: el muslo sirve de pieza de prueba (paso 6.1), porque lleva una U
  y una placa de sujeción con ranura.
- El fondo de los agujeros de la caja y de la bocina: los largos salen de lo que funcionó en el robot anterior, no de una medida.
- Que los brazos de una U se abran 1 mm (E) al meter el servo, como supone el plan de montaje
  ([assembly.md](assembly.md#qué-no-se-ha-comprobado)), y que 4 tornillos por caja basten: no se ha calculado.
- En el tronco: cómo se sujeta la Orange Pi (hacen falta sus agujeros, con la placa en mano). La IMU queda en parte sobre el agujero
  del suelo por el que baja el cable de cadera yaw: la cinta va fuera de él. Que la batería real mida 70 × 35 × 15 mm (E): la placa de
  caderas, la guía y los topes están hechos a esa medida.
- La placa de caderas: que los rebordes de 1,5 mm de las paredes aguanten lo que empuja la pierna hacia arriba, y el juego entre las
  cajas, el suelo y la placa (las cajas miden 22,8 mm y el CAD usa 23: unos 0,2 mm). Ni resistencia ni rigidez calculadas; la
  placa del tubo a la que sustituye, en voladizo, tampoco lo estaba.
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

Los cables, en unos 40 s (las piezas llevan ya sus pasos, así que si cambia un recorrido hay que repetir las dos):

```bash
.venv/bin/python analysis/check_cable_routes.py
```

Para verlas en Fusion, con Fusion abierto y DannyBridge activado (abre un documento nuevo):

```bash
.venv/bin/python analysis/run_fusion_script.py BuildPrintedParts
```
