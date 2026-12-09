# Pautas de diseño

Reglas para diseñar, simular y entrenar este robot. Cada una se apoya en una medida o en algo que ya falló.

## Mecánica

- **El tamaño se elige por el servo.** Se diseña con la curva medida del HD-1910: 0,749 N·m a 7,4 V y 0,607 a 6 V
  ([servo-hd1910.md](servo-hd1910.md)). Con el criterio del 66 % / 90 % de la curva, se decide cada articulación con números antes de
  dibujarla.
- **Sin engranajes.** Añaden piezas, juego y masa, y chocan con lo que se mueve cerca.
- **Nada debe chocar en todo el recorrido** de cada articulación, contando los brazos colgando junto a las caderas. Primero con cajas
  (`check_servo_layout.py`), después con la forma real de cada pieza (`check_printed_parts.py`), con 0,5 mm de holgura. Las cajas
  dejan pasar roces: con la forma real, el talón quedaba a 0,13 mm de la caja de cadera roll en la sentadilla.
- **Cada pieza se escribe una sola vez,** como primitivas en `printed_parts.py`: de ahí salen la comprobación, las STL y el dibujo en
  Fusion. Así no pueden separarse.
- **La caja se sujeta con placas de su mismo contorno** en las caras de bocina, entre la caja y el brazo que gira: no añaden choques.
  Lo que sale del contorno (paredes, puentes) se pasa por donde no barre nada: por encima del brazo del pie, por debajo de la U de cadera
  roll. Aun así, una placa de 2,5 mm de más le quitó 0,1 rad a la cadera pitch.
- **La placa de sujeción y el brazo comparten los 2,55 mm que sobresale la bocina:** no caben 2,5 de placa y 0,5 de holgura, así que el
  brazo baja a la bocina con un resalte que gira dentro del hueco de la placa. Antes de dibujar, medir lo que sobresale cada pieza del
  servo, no tomarlo de un robot anterior.
- **El tronco es un tubo con tapas:** se imprime sin soportes, se monta por delante y por detrás, y la batería sale quitando una tapa.
  Las piezas que sujetan servos de los dos lados son una sola pieza centrada (`per_side=False`).
- **Los cilindros son polígonos:** un hueco de R8,5 sobre una bocina de R8 deja 0,48 mm, no 0,5. Se da 0,1 mm más.
- **Un travesaño de una U barre por la cara de la caja que gira, no solo por su esquina:** en la espinilla, el travesaño iba delante y
  lo tocaba la caja de tobillo roll. Allí la U se une por detrás (lomo).
- **Masa:** cada gramo cuenta (objetivo 0,8 kg). Se suman las piezas del CAD, los servos (24 g cada uno con cable), la electrónica, los
  tornillos y los cables.
- **Cargas sostenidas bajas:** con 0,5 N·m sostenidos, el servo llega a 70 °C en dos o tres minutos.
- **Brazos proporcionados:** 13 cm, con la mano entre cadera y rodilla; el dueño no quiere manos que lleguen al suelo. Con ellos se
  levanta en el modelo del CAD, con poco margen sin realimentación ([robot-model.md](robot-model.md#levantarse-m2)); alargarlos solo
  cuesta reimprimir. La cabeza va en el modelo desde el principio, porque cambia
  el apoyo al voltearse.

## Simulación

- El modelo sale del CAD, con colisiones entre eslabones: si faltan, la política aprende a atravesar piezas.
- Con `MjSpec`, los rangos van en grados salvo que se ponga `spec.compiler.degree = False`.
- `mj_inverse` cuenta la fuerza de un tope de articulación como si fuera par: para cargas, el modelo va sin topes, y se comprueba aparte
  que la trayectoria no los pase.
- `mj_inverse` con los pies algo hundidos en el suelo da fuerzas de contacto muchas veces mayores que el peso. El reparto del peso
  entre apoyos se calcula aparte.
- En una marcha generada, el pie tiene que despegar y apoyar con velocidad cero: con una altura en seno, la aceleración salta y las
  cargas de la rodilla salen ocho veces mayores.
- Una secuencia fija para levantarse, sin realimentación, es frágil: falla al cambiar un 10 % la tensión, el rozamiento o la masa.
  Solo demuestra que la mecánica lo permite.
- La velocidad se compara entre tamaños con Froude: escala con la raíz de la longitud de pierna.
- Un pico de carga con la articulación casi parada cuenta el rozamiento en reposo del servo, que es mayor que en movimiento: un cambio
  pequeño de par o de velocidad allí mueve mucho el uso (el tobillo pasó del 57 al 64 % al adelantar 1 mm el centro del pie).

## Entrenamiento

- Se entrena con el servo medido y la ganancia real del firmware (P = 32). Con otra, la política no sirve en el robot.
- Primero se mide y después se entrena: masas e inercias de piezas pesadas, y se afina con el robot montado.

## Montaje

- Cada servo nuevo cambia de ID con el servo solo en el bus, antes de atornillarlo.
- Cables y conectores se comprueban con números antes de imprimir: hay cables de 8 y 15 cm con conector AMP 2.0 a 2 mm en los dos extremos.
  Cada recorrido está en `analysis/cable_routes.py` y lo comprueba `check_cable_routes.py`: 10 mm de sobra en la peor postura y 0,5 mm
  de holgura con lo que se mueve. Un cable cruza una articulación sobre su eje, por fuera de la U de la bocina libre, donde solo se
  tuerce; si la articulación gira tanto que no cabe (hombro pitch), se enrolla alrededor del eje en un hueco hecho para eso. Por donde
  atraviesa una pieza de su mismo cuerpo, la pieza lleva un paso.
- La salida del cable de cada servo es un sólido más en la comprobación: la clavija entra paralela al eje junto a la bocina libre, y el
  cable se dobla enseguida hacia el borde para caber bajo el brazo, que pasa a 3 mm de la caja. Si un borde da contra una pared, los dos
  cables salen por el otro, cruzando la cara más allá de la bocina.
