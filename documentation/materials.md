# Material disponible

Lo que ya hay en casa, a 6 de diciembre de 2026. **No se compra nada sin aprobación del dueño.**

## Material

| Qué | Cantidad | Nota |
|---|---|---|
| Servo HD-1910-C001 | 13 | Faltan 4 para los 17 del robot. IDs en [servo-hd1910.md](servo-hd1910.md) |
| Placa FE-URT-2 | 1 | Bus TTL por USB; los servos se alimentan por el borne G/V1 |
| Fuente de 3-12 V y 5 A | 1 | Con adaptador de jack DC hembra (5,5 × 2,1 mm) a bornes de tornillo |
| Impresora 3D Elegoo Centauri Carbon 2 | 1 | Cerrada, multimaterial (CANVAS) |
| Filamento | Suficiente para imprimir el robot | PLA, PETG, PETG-CF y TPU |
| Calibrador digital (0,1 mm) y báscula (1 g) | 1 y 1 | Ojo: la báscula tiene un modo «ml» que da un 3 % menos (E) |
| Multímetro | 1 | — |
| Rodamientos 16 × 22 × 4 | ? | Cantidad sin anotar |
| Tornillos M2 autorroscantes de cabeza plana | 3 kits | — |
| Cables con conector 5264 (paso 2,5 mm) | 30 | **No encajan en el servo**, que lleva AMP 2.0 a 2 mm |
| Cables de servo de 8 y 15 cm, AMP 2.0 en los dos extremos | Suficientes (dueño, 7 de diciembre) | Faltan dos de 16 cm o más, de cadera pitch a tobillo pitch ([printed-parts.md](printed-parts.md#cables)): comprarlos o fabricarlos, sin decidir |

**Sin decidir ni comprar:** el ordenador de a bordo, la cámara (IMX219 prevista), el micrófono, el altavoz, la IMU, la batería 2S y
su electrónica. El tronco está dibujado con medidas de tienda (E, [architecture.md](architecture.md#electrónica)) para: IMU BNO085 en
placa de 25,4 × 17,8 mm (tipo Adafruit 4754), regulador de 5 V y 3 A de 22 × 17 mm, interruptor de balancín de 10 A con hueco de 19 × 13
mm (tipo KCD11), conector XT30, cable de silicona de 18 AWG y una placa del bus de 20 × 30 mm con cinco tomas AMP 2.0 de 3 pines.
Si se compra otra cosa, se cambian sus medidas en `robot_design.TORSO_CONTENTS` y se repiten las comprobaciones.

## Ordenador de a bordo: Orange Pi Zero 3W (propuesta del dueño, 6 de diciembre)

Datos de reseñas, sin comprobar en la placa ([CNX Software](https://www.cnx-software.com/2026/04/15/orange-pi-zero-3w-an-allwinner-a733-sbc-in-raspberry-pi-zero-form-factor/),
[LinuxGizmos](https://linuxgizmos.com/orange-pi-zero-3w-expands-lineup-with-a733-based-compact-sbc/),
[AndroidPimp](https://www.androidpimp.com/embedded/orange-pi-zero-3w-review/), [Armbian](https://github.com/armbian/build/pull/10103)):

| Tema | Dato |
|---|---|
| Chip | Allwinner A733: 2 × A76 a 2,0 GHz, 6 × A55, NPU de 3 TOPS (VIP9000) |
| Memoria | De 1 a 12 GB LPDDR5; la prevista es la de 4 GB, de 50 $ de lista y de unos 56 a 84 $ en AliExpress |
| Tamaño y masa | 65 × 32 mm, 14 g |
| Alimentación | 5 V / 3 A por USB-C; unos 7 W de pico con la CPU al máximo |
| Conexiones | 2 MIPI CSI de 4 vías, UART, I2C, SPI y PWM en el conector de 40 pines, USB-C 3.1, Wi-Fi 6 y BT 5.4 |
| Sistema | Debian 12 con núcleo 6.6 del fabricante; Armbian de la comunidad, con el mismo núcleo; sin soporte en Linux principal |
| NPU | En el mismo chip (Radxa Cubie A5E), YOLOv8n a 640 × 640 a 79 imágenes/s, solo la inferencia |

**Sin confirmar, y es lo que decide:** qué cámaras MIPI funcionan (en el mismo chip, Radxa documenta la IMX219), si hay audio I2S o
hace falta audio USB, si la UART aguanta el bus de servos a 1 Mbit/s, el reconocimiento de caras en la NPU y la velocidad real de un
modelo de lenguaje local (estimada en unos 5-10 tokens/s con un modelo de 1B en 4 bits).

**Prueba de paso al llegar, antes de diseñar la cabeza:** cámara a 15 imágenes/s o más a 640 × 480; detector de personas y objetos a
5 imágenes/s o más; voz de entrada y salida (USB o I2S); y bus de servos a 1 Mbit/s moviendo un HD-1910. Si la cámara MIPI no
funciona, se prueba una cámara USB. Si no pasa, la alternativa es la Radxa Zero 3W de 2 GB (RK3566, NPU de 1 TOPS con herramientas
maduras, IMX219 documentada), más lenta para la voz y el modelo de lenguaje local.

## Antes de imprimir o montar

- Comprobar con números cada tornillo (largo y métrica: plástico atravesado más rosca útil) y cada cable (largo de cada tramo y
  conector en los dos extremos), con holgura para todo el recorrido de la articulación.
- Hacer la lista completa de conexiones de cada prueba, incluidos adaptadores y herramientas.
- Cambiar el ID de cada servo nuevo antes de atornillarlo.
