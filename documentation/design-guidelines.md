# Pautas de diseño

Reglas para diseñar, simular y entrenar este robot. Cada una se apoya en una medida o en algo que ya falló.

## Mecánica

- **El tamaño se elige por el servo.** Se diseña con la curva medida del HD-1910: 0,749 N·m a 7,4 V y 0,607 a 6 V
  ([servo-hd1910.md](servo-hd1910.md)). Con el criterio del 66 % / 90 % de la curva, se decide cada articulación con números antes de
  dibujarla.
- **Sin engranajes.** Añaden piezas, juego y masa, y chocan con lo que se mueve cerca.
- **Nada debe chocar en todo el recorrido** de cada articulación, contando los brazos colgando junto a las caderas. Se comprueba con un
  barrido de rangos en Fusion.
- **Masa:** cada gramo cuenta (objetivo 0,8 kg). Se suman las piezas del CAD, los servos (24 g cada uno con cable), la electrónica, los
  tornillos y los cables.
- **Cargas sostenidas bajas:** con 0,5 N·m sostenidos, el servo llega a 70 °C en dos o tres minutos.
- **Brazos para levantarse:** en la sentadilla más profunda, las manos tienen que llegar cerca del suelo (17 cm de brazo en el modelo
  de cajas). La cabeza va en el modelo desde el principio, porque cambia el apoyo al voltearse.

## Simulación

- El modelo sale del CAD, con colisiones entre eslabones: si faltan, la política aprende a atravesar piezas.
- Con `MjSpec`, los rangos van en grados salvo que se ponga `spec.compiler.degree = False`.
- `mj_inverse` con los pies algo hundidos en el suelo da fuerzas de contacto muchas veces mayores que el peso. El reparto del peso
  entre apoyos se calcula aparte.
- Una secuencia fija para levantarse, sin realimentación, es frágil: falla al cambiar un 10 % la tensión, el rozamiento o la masa.
  Solo demuestra que la mecánica lo permite.
- La velocidad se compara entre tamaños con Froude: escala con la raíz de la longitud de pierna.

## Entrenamiento

- Se entrena con el servo medido y la ganancia real del firmware (P = 32). Con otra, la política no sirve en el robot.
- Primero se mide y después se entrena: masas e inercias de piezas pesadas, y se afina con el robot montado.

## Montaje

- Cada servo nuevo cambia de ID con el servo solo en el bus, antes de atornillarlo.
- Cables y conectores se comprueban con números antes de imprimir: el cable del servo mide 8 cm, y su conector es un AMP 2.0 a 2 mm.
- La salida del cable de cada servo no puede chocar con una bocina.
