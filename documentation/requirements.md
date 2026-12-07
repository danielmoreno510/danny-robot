# Requisitos y criterios

Aprobados por el dueño el 6 de diciembre de 2026; masa, voz, caras, largo de brazo y altura actualizados el mismo día. Se comprueban primero en simulación y después en el robot real. Pueden cambiar con
justificación escrita, y cada cambio se anota aquí con su fecha.

**Etiquetas:** **V**, dato del fabricante o medido. **E**, estimación. **?**, desconocido.

## Qué robot es

Un humanoide pequeño y ligero, impreso en 3D, con servos HD-1910 de bus sin engranajes. Hace lo que hace el
[Microduck](https://pollen-robotics.com/microduck/) de Pollen (25 cm, menos de 800 g, 15 motores, sin brazos), y además tiene
brazos para señalar, cámara para reconocer objetos y caras, y voz para hablar con una IA local o por internet. Sin movimientos
complejos ni aspecto humano. Según su web, el Microduck camina siguiendo una
velocidad, se sienta y se levanta, se agacha, da una patada, recupera empujones y se levanta solo «de muchas caídas comunes».

## Cuerpo

| Tema | Criterio |
|---|---|
| Altura | Unos 30 cm: 299,5 mm con los servos colocados (6 de diciembre) |
| Masa | Lo menos posible: objetivo 0,8 kg, límite 0,9 kg, medida |
| Piernas | 6 servos por pierna (cadera yaw, roll y pitch, rodilla, tobillo pitch y roll), sin engranajes |
| Brazos | 2 servos por brazo (hombro pitch y roll), unos 13 cm de largo: la mano no llega al suelo (dueño, 6 de diciembre) |
| Cabeza | Cámara en la cabeza, sobre un servo de cuello (yaw); micrófono y altavoz |
| Servos | 17 HD-1910. Hay 13 ([materials.md](materials.md)): faltan 4, que **no se compran sin aprobación** |

## Movimiento

| Id | Requisito | Criterio | Nivel |
|---|---|---|---|
| M1 | Caminar en todas direcciones | En simulación, con el servo medido: adelante a 0,117 m/s, atrás a 0,078 m/s, de lado a 0,03 m/s y girando a 0,5 rad/s, sin que ninguna articulación de pierna pase del 66 % de la curva del servo a 7,4 V ni del 90 % a 6 V. En el robot: las cuatro, 5 minutos sin caer | Obligatorio |
| M2 | Levantarse solo | Desde boca abajo y boca arriba. En simulación, con política, aguantando 6 V, ±10 % de masa y rozamiento del suelo de 0,5 a 1,2. En el robot, 8 de 10 intentos | Obligatorio |
| M3 | Lo demás del Microduck | Sentarse y levantarse, agacharse, patada, recuperar un empujón. Lo da el entrenamiento; el diseño solo debe permitirlo (rangos y pares) | Obligatorio |
| M4 | Señalar | Apuntar con cualquiera de los dos brazos a un punto delante del robot, de pie y sin caer | Obligatorio |
| M5 | Mirar | Girar la cabeza a los lados sin mover el cuerpo | Obligatorio |
| R1 | Autonomía | 20 minutos caminando | Obligatorio |
| R2 | Coste | 1 500 € o menos en total, contando lo ya comprado | Obligatorio |
| R3 | Visión | Con la cámara de la cabeza y a bordo, en 9 de 10 pruebas: detecta a una persona de frente entre 0,5 y 3 m, reconoce caras ya registradas a 0,5-1,5 m y reconoce cada objeto de una lista fija (por elegir) sobre una mesa, a 5 imágenes por segundo o más, sin que el bucle de 50 Hz pierda ciclos. Criterio provisional | Obligatorio |
| R4 | Conversación | Entiende lo que se le dice y responde por voz, con una IA local en el robot o por internet. Criterio provisional: respuesta en 3 s o menos con internet; sin internet, al menos frases cortas | Obligatorio |
| R5 | Manipular | Coger con visión un objeto de 50 g de una mesa | Deseable |

**Por qué estas cifras.** El 66 % / 90 % de la curva deja margen para que la política corrija, y vale para todo el robot. Las
velocidades de M1 son 0,15 y 0,10 m/s para una pierna de 0,165 m, escaladas por Froude a una pierna de 0,100 m: la velocidad crece
con la raíz de la longitud de pierna.

## Punto de partida estimado (E)

Antes de diseñar, el 6 de diciembre se probó un modelo de cajas con estas medidas, masas estimadas y el servo medido. Sirve de guía
para la arquitectura, que lo rehace con la masa de cada pieza ([architecture.md](architecture.md)); las cifras que cuentan saldrán del
modelo del CAD.

- **Medidas:** cadera pitch a 125 mm del suelo, rodilla a 75 y tobillo a 25. Caderas a ±22 mm. Pie de 65 × 36 mm. Tronco de 170 a
  260 mm. Hombros a 240 mm de altura y ±50 mm. Cabeza de 40 × 44 × 36 mm. Masa de 0,859 kg, dentro del límite de 0,9 y 59 g por encima
  del objetivo; contaba los servos a 21 g, y pesan 24 con cable.
- **M1 cumple** con la pelvis 16 mm más baja que con las piernas rectas. La peor articulación es la rodilla hacia delante, con un 52 %
  a 7,4 V y un 79 % a 6 V; con un 25 % más de masa, esa rodilla llega al 98 % a 6 V. Con 5 servos por pierna, sin tobillo roll, al ir
  de lado no llega.
- **M2 es posible boca abajo.** Una búsqueda sin realimentación lo levanta, y aguanta 6 V, rozamiento 1,2 y +10 % de masa. Cae con
  rozamiento 0,5 y con −10 % de masa. Con brazos de 11 o 14 cm no se levantaba: en la sentadilla más profunda (rodilla 2,4 rad,
  tobillo −0,9) las manos tenían que llegar cerca del suelo; el dueño prefirió brazos de 13 cm, y M2 se comprueba con la política.
  Boca arriba no se encontró. La prueba que cuenta es la política. Era el modelo de cajas: el del CAD lo rehace abajo, y no confirma
  que esa secuencia aguante 6 V.

## En el modelo del CAD

- **M2 es posible** con brazos de 13 cm ([robot-model.md](robot-model.md#levantarse-m2)): secuencias fijas lo levantan boca abajo y lo
  giran de boca arriba a boca abajo desde cuatro caídas, a 7,4 V y, buscadas aparte, a 6 V. El margen sin realimentación es pequeño:
  levantarse boca abajo cumple en 16 de 20 intentos con error al azar en los servos (17 de 20 a 6 V), y girarse y levantarse seguidos, en
  las 4 caídas a las dos tensiones, aunque cada cambio del modelo obliga a buscar de nuevo la de levantarse. Incorporarse boca arriba sin girarse no se encontró. Aguantarlo todo a la vez es
  de la política.
- **M3 a M5 son posibles** ([robot-model.md](robot-model.md#sentarse-agacharse-patada-empujón-señalar-y-mirar-m3-a-m5)): agacharse,
  sentarse en cuclillas, la patada, señalar con cada brazo y mirar cumplen a 7,4 V y a 6 V. En las posturas que se mantienen ningún
  servo pasa del 31 % a 7,4 V ni del 39 % a 6 V (la cadera roll con el peso sobre un pie); en el golpe de la patada, esa cadera llega
  al 60 % y al 74 %. De pie
  y sin realimentación aguanta un empujón de 0,11 N·s hacia atrás y 0,22 hacia delante; recuperarse dando un paso es de la política.
