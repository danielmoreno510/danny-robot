# Entrenamiento de levantarse (M2)

Solo en simulación; nada se ha probado en el robot real. Tarea `Mjlab-GetUp-Danny`, portada de la v1 (fase 4) al modelo de v2.

## Dónde está el código

- `training/src/danny_training/getup.py`: la tarea. El robot empieza tumbado (tronco girado 1,5 rad, boca abajo o boca arriba, guiñada al azar, articulaciones en cero más ruido), sin empujones ni terminación por caída. Recompensas: altura de la pelvis por inclinación del tronco, tronco vertical, pies apoyados con la pelvis arriba, quieto, pose de pie, rango de la acción y par de los servos. Con `DANNY_GETUP_ASSIST=1` hay una fuerza vertical en el tronco (0,8 del peso, constante hasta la iteración 500 y a 0 en la 2 500). `DANNY_PRONE_FRACTION` fija la fracción boca abajo.
- Adaptado al modelo de v2: sitio `pelvis` a la altura de las caderas (`robot.py`), pelvis de pie a 0,169 m (en la v1, 0,228 m), umbrales de altura de la v1 reescalados con ese cociente (de pie 0,148 m, avance 0,111 m, levantado 0,074 m), alturas de partida tumbado calculadas con las cajas de choque, masa 0,811 kg. Se quitó la penalización de pares de eslabones (en v2 el modelo no los define): **no hay choque entre brazos, piernas y tronco en la simulación**, así que la política puede apoyarse atravesando piezas; no se ha comprobado.
- `training/scripts/measure_getup.py` (mide), `record_getup_video.py` (vídeos), `export_policy_onnx.py` y `verify_policy_onnx.py` con `--task Mjlab-GetUp-Danny`.

## Candidata de M2: `levantarse_g` (26 dic 2026)

`training/policies/levantarse_g_model_4998.pt`, ONNX en `policies/levantarse_g.onnx` (60 observaciones, 17 acciones; error máximo frente a PyTorch 3.3e-06,
`results/training_onnx_levantarse_g.json`), vídeos en `results/videos/levantarse_g_boca_{abajo,arriba}.mp4`. **Cumple todo el criterio en simulación**, con el choque
completo del cuerpo, la aleatorización de la etapa 3 y 256 robots por caso (`results/training_getup_levantarse_g_*.json`), pasando a la marcha
`marcha_nueva_relevo_postura`:

| Tensión | Se levantan, boca abajo / arriba | No caen en los 5 s tras el relevo |
|---|---|---|
| 6,0 V | 98,0 % / 98,4 % | 99,2 % / 100 % |
| 6,6 V | 100 % / 100 % | 100 % / 99,6 % |
| 7,4 V | 100 % / 100 % | 100 % / 100 % |

- **Postura** (mediana de 32 robots, 7,4 V): rodillas a 1,16 y 1,19 rad (de pie, 1,15), todas las articulaciones de las piernas a 0,1 rad o menos de la postura de pie
  y par de 0,16 N·m como mucho.
- **Atravesar piezas:** más de 5 mm en el 0,3 % de los pasos, ninguno de pie (`training_getup_interference_levantarse_g_7.4V.json`, 16 robots, 5 s).

Lo que hay que saber antes de probarla en el robot:

- **La cadera y el tobillo de una misma pierna se tocan al subir.** La primera medida no hacía chocar entre sí las piezas de una pierna, y el servo de la cadera
  atravesaba 13 mm el del tobillo. Las cajas de choque de los servos tienen su medida real, así que es un choque de verdad. Pasa con la cadera hacia atrás y la rodilla a
  más de unos 1,9 rad (con la cadera a 0,8, desde 1,3), dentro de los topes de las articulaciones. Desde el 26 dic `DANNY_SELF_COLLISION=1` también lo hace chocar, y
  **la política sigue cumpliendo** (`training_getup_levantarse_g_choque_pierna_*.json`; el máximo que se atraviesa cualquier par baja a 7 mm):

  | Tensión | Se levantan, boca abajo / arriba | No caen tras el relevo |
  |---|---|---|
  | 6,0 V | 98,4 % / 98,8 % | 99,6 % / 100 % |
  | 6,6 V | 100 % / 100 % | 99,6 % / 99,6 % |
  | 7,4 V | 100 % / 100 % | 100 % / 100 % |

  Queda por mirar si ese golpe daña los servos o los cables. Las posturas de referencia de agacharse y de la patada no lo tienen: les sobran 7,7 mm o más.
- **Sigue siendo rápida:** está de pie en unos 0,9 s (mediana) y casi todas las articulaciones llegan a 10–12 rad/s, la velocidad máxima del servo sin carga (11,5 a
  7,4 V). No venía de atravesarse. La primera prueba real, sujeta y con protección.
- **La acción es relativa a la postura de pie:** ángulo = postura de pie + 0,3 × acción. Los ONNX anteriores al 26 dic son relativos a cero.
- Aguante medido solo 5 s y nada probado en el robot real, donde M2 pide 8 de 10 intentos.

Cómo se entrenó: `levantarse_f` y `levantarse_g` en la tabla de corridas y los comandos al final.

## `levantarse_b` queda retirada: atraviesa sus propias piezas (26 dic 2026)

La simulación solo hacía chocar al robot con el suelo. `scripts/measure_getup_interference.py` calcula después la distancia entre todas las cajas de choque de
eslabones no vecinos, y sale que `levantarse_b` (16 robots, 7,4 V, 5 s; `results/training_getup_interference_levantarse_b_7.4V.json`):

- **De pie**, tiene el brazo izquierdo metido de 5 a 10 mm en el muslo: algún par pasa de 5 mm en el 89 % de los pasos.
- **Al subir**, las piernas se atraviesan hasta 23 mm (22 % de los pasos con más de 5 mm).
- Ningún par se solapa por diseño (articulaciones a cero ni de pie), así que lo hace la política. Los servos van a su velocidad máxima (unos 11 rad/s).

Con el choque completo del cuerpo (`DANNY_SELF_COLLISION=1`, brazos, piernas, tronco y cabeza; 128 robots, 7,4 V;
`results/training_getup_levantarse_b_con_choque_*.json`) **solo se levanta el 46 % boca abajo y el 12 % boca arriba**, no el 100 %. Todas las cifras de
`levantarse_a`, `_b` y `_c` de este documento son sin ese choque y **no valen para el robot real**, y los estados finales con que se entrenó la marcha `relevo`
salen de `levantarse_b`: hay que repetirlos con la política nueva. La marcha no depende de esto: con el choque completo, `relevo` va a 0,1117 m/s adelante y `y`
a 0,1102 (`results/training_movements_marcha_nueva_{relevo,y}_con_choque_7.4V.json`). Desde ahora levantarse se entrena y se mide siempre con el choque completo.

Además, `nconmax` se fija en 120: con el valor automático las medidas con pocos robots avisaban de «narrowphase overflow» y perdían contactos. Los
entrenamientos no daban ese aviso. **No se han repetido las medidas de aguante anteriores**, que podrían cambiar.

## `levantarse_d` no atraviesa piezas, pero acaba en mala postura (26 dic 2026)

Con el choque completo, a 6, 6,6 y 7,4 V, 256 robots por caso (`results/training_getup_levantarse_d_*.json`):

| Tensión | Se levantan, boca abajo / arriba | No caen tras el relevo a `relevo` |
|---|---|---|
| 6,0 V | 99,2 % / 99,2 % | **94,1 % / 93,3 %** (no llega al 95 %) |
| 6,6 V | 100 % / 100 % | 96,1 % / 98,0 % |
| 7,4 V | 100 % / 100 % | 98,4 % / 98,0 % |

- **Atravesar piezas:** más de 5 mm en el 0,15 % de los pasos, 6 mm como máximo (`training_getup_interference_levantarse_d_7.4V.json`). Sigue subiendo en
  cerca de 1 s, así que la rapidez no venía solo de atravesarse.
- **El fallo a 6 V es del relevo:** sin cambiar a la marcha no cae ninguno (`training_getup_levantarse_d_sin_relevo_*`).
- **Postura:** acaba con las rodillas casi rectas (0,1 rad), las caderas roll a 0,5–0,6 rad (tope 0,6) y la cadera yaw izquierda empujando 0,55 N·m sin parar
  (mediana de 32 robots a 7,4 V). En el robot real calentaría ese servo. **Por eso y por el relevo no es candidata.**

**Causa, y afecta a todas las políticas de la v2:** la postura de pie nunca se aplicaba. `robot.py` pedía rodillas a 1,15 rad, pero mjlab usa el primer patrón que encaja y el general (`.*`: 0) iba
delante: la postura de partida, el centro de las acciones y la postura premiada eran con las **piernas rectas**.
Corregido el 26 dic. Además, el castigo `action_out_of_range` no aplicaba la escala de acción (0,3) y también se ha corregido. Las políticas anteriores se
convierten con `training/scripts/convert_policy_stand_pose.py`, que solo desplaza las posiciones observadas y las acciones: dan lo mismo dentro del ruido. **Los
puntos de control y ONNX anteriores sin convertir (los de nombre sin `_postura`) no valen con el código actual.**

**Criterio añadido el 26 dic, antes de medir ninguna política con la postura corregida:** además de lo anterior, de pie a 7,4 V la mediana de cada articulación de las piernas queda a 0,3 rad o
menos de la postura de pie y su par a 0,40 N·m o menos (el límite que ya usa la marcha).

## Criterio cambiado después de medir (23 dic 2026)

El criterio de abajo incluía el relevo a la marcha `y`. Con él, `levantarse_a`, `_b` y `_c` no cumplen (a 6 V solo el 73–84 % no cae). Con `--no-switch` (la propia política de levantarse sola 5 s) las tres aguantan el 100 % de pie, así que lo que cae es el relevo a `y`. **Criterio sin relevo, fijado después de ver esas cifras** (puede estar sesgado a favor de `levantarse_b`): al menos el 95 % se levantan y al menos el 95 % aguantan de pie 5 s solas, a 6, 6,6 y 7,4 V y en ambos inicios. `levantarse_b` cumple (tabla de abajo). El relevo a la marcha queda como problema abierto.

## Criterio original (mío, fijado después de ver las primeras cifras de 7,4 V, así que puede estar sesgado)

Con la aleatorización completa y sin ayuda: al menos el 95 % de los robots se levantan (de pie 3 s seguidos, pelvis ≥ 0,148 m, tronco ≤ 15°, dos pies, nada más tocando el suelo, ≤ 0,05 m/s) y al menos el 95 % no caen en los 5 s siguientes con la política de marcha `y` y orden cero, a 6, 6,6 y 7,4 V, desde boca abajo y boca arriba. M2 pide además ±10 % de masa y rozamiento de 0,5 a 1,2 (la aleatorización los incluye), y 8 de 10 intentos en el robot real.

## Corridas

| Corrida | Qué es | Resultado |
|---|---|---|
| `levantarse_a` | Desde cero, solo boca abajo, con ayuda vertical, etapa 1 de aleatorización, 3 000 its (`training/policies/levantarse_a_model_2999.pt`, `levantarse_a.onnx` verificado, error 5,7e-6) | **Cumple a 6,6 y 7,4 V, no a 6 V.** Ver abajo. |
| `levantarse_b` (ficheros solo en el historial de Git, como los de `_a` y `_c`) | Desde `levantarse_a`, sin ayuda, mitad y mitad, etapa 3 (fuerza del servo del 70 al 100 %), 3 000 its (`training/policies/levantarse_b_model_5998.pt`) | **Retirada el 26 dic (atraviesa piezas, ver arriba).** Fue candidata de M2 (23 dic 2026) con el criterio sin relevo: se levanta el 100 % y aguanta de pie el 100 % en las seis condiciones. Con el relevo a la marcha `y` solo el 82–94 % no cae (ver abajo). `training/policies/levantarse_b_model_5998.pt`, `policies/levantarse_b.onnx` (60 observaciones, 17 acciones; error frente a PyTorch 3,3e-6), vídeos `results/videos/levantarse_b_boca_{abajo,arriba}.mp4`. |
| `levantarse_c` | Desde `levantarse_b`, pose de pie con peso 6 en vez de 2 (`DANNY_GETUP_POSE_WEIGHT=6`), 2 000 its (`training/policies/levantarse_c_model_7997.pt`) | **Peor que `b` tras el relevo** (73–96 % sin caer; se levanta el 98–100 %). No es candidata. Ver abajo. |
| `levantarse_d` | Desde `levantarse_b`, con el choque completo del cuerpo (`DANNY_SELF_COLLISION=1`), etapa 3, mitad y mitad, 3 000 its | No cumple: relevo a 6 V y mala postura (ver arriba) |
| `levantarse_e` | `levantarse_d` convertida, con la postura de pie corregida y su peso a 4 (`DANNY_GETUP_POSE_WEIGHT=4`), 2 000 its | Parada en la 1 300: seguía en la mala postura (rodillas a 0,11 rad, cadera yaw a 0,54 N·m). Partir de la política vieja la deja atascada |
| `levantarse_f` | Desde cero con la postura corregida: ayuda vertical (cae a 0 en 2 500 its), mitad y mitad, etapa 1, 3 000 its; premio de postura más fino y castigo del par de las piernas de pie sobre 0,35 N·m | Acaba en la postura de pie (rodillas a 1,11 y 1,14 rad). No se midió con el criterio |
| `levantarse_g` | `levantarse_f` sin ayuda, etapa 3, 2 000 its | **Candidata de M2: cumple todo** (ver arriba) |

### `levantarse_a` (23 dic 2026, 256 robots, etapa 3 al medir; `results/training_getup_levantarse_a_*.json`)

| Tensión | Inicio | Se levantan | No caen tras 5 s | Mediana hasta estar de pie |
|---|---|---|---|---|
| 7,4 V | boca abajo | 100 % | 99,2 % | 4,2 s |
| 7,4 V | boca arriba | 100 % | 100 % | 4,9 s |
| 6,6 V | boca abajo | 98,8 % | 99,6 % | 4,4 s |
| 6,6 V | boca arriba | 97,7 % | 100 % | 5,4 s |
| 6,0 V | boca abajo | **82,0 %** | 98,1 % | 5,0 s |
| 6,0 V | boca arriba | **86,3 %** | 99,6 % | 5,8 s |
| 6 a 8,4 V al azar | boca abajo | 97,3 % | 98,8 % | 4,2 s |

- Sorprende que se levante también boca arriba (100 % a 7,4 V) sin haberse entrenado así (solo boca abajo). Lo vi en vídeo (`results/videos/levantarse_a_boca_arriba.mp4`: pasa de tumbado a de pie en unos 2 s), pero no he descartado que use atravesar piezas, porque el modelo no hace chocar los brazos con las piernas y el tronco.
- El par en la subida: sin saturación larga en las piernas (mayor racha saturada 0,28 s, en el hombro roll derecho).
- Vídeos: `results/videos/levantarse_a_boca_abajo.mp4` y `levantarse_a_boca_arriba.mp4` (12 s, 7,4 V).
- Pendiente: ver los vídeos enteros (solo miré 4 fotogramas de cada uno), medir con la masa ±10 % y rozamiento 0,5–1,2 por separado, y comprobar que no atraviesa piezas.

### `levantarse_b` (23 dic 2026, 256 robots; `results/training_getup_levantarse_b_*.json`)

| Tensión | Inicio | Se levantan | No caen tras el relevo | Mediana hasta estar de pie | Pelvis los últimos 3 s |
|---|---|---|---|---|---|
| 6,0 V | boca abajo | 100 % | **84,4 %** | 3,9 s | 0,136 m |
| 6,0 V | boca arriba | 100 % | **82,0 %** | 4,4 s | 0,134 m |
| 6,6 V | boca abajo | 100 % | **91,0 %** | 3,9 s | 0,142 m |
| 6,6 V | boca arriba | 100 % | **91,4 %** | 4,4 s | 0,142 m |
| 7,4 V | boca abajo | 100 % | **91,4 %** | 3,8 s | 0,144 m |
| 7,4 V | boca arriba | 100 % | **93,8 %** | 4,3 s | 0,146 m |

`levantarse_b` arregla el 6 V (de 82–86 % a 100 % que se levantan) pero acaba más agachado que `levantarse_a` (pelvis a 0,13–0,15 m; de pie 0,169 y `levantarse_a` 0,155) y la política de marcha `y` se cae más al tomar el relevo con orden cero. No he mirado por qué se cae: es una hipótesis que la postura más baja sea la causa. `levantarse_c` sube el peso de la pose de pie para probarlo.

### `levantarse_c` (23 dic 2026, 256 robots; `results/training_getup_levantarse_c_*.json`)

| Tensión | Inicio | Se levantan | No caen tras el relevo |
|---|---|---|---|
| 6,0 V | boca abajo | 98,4 % | **73,4 %** |
| 6,0 V | boca arriba | 99,6 % | **74,1 %** |
| 6,6 V | boca abajo | 100 % | **85,5 %** |
| 6,6 V | boca arriba | 100 % | **85,9 %** |
| 7,4 V | boca abajo | 100 % | 95,7 % |
| 7,4 V | boca arriba | 100 % | **92,2 %** |

Subir el peso de la pose de pie **no arregla las caídas tras el relevo y las empeora a 6 y 6,6 V**. La altura de la pelvis de los últimos 3 s (0,125–0,147 m) la da ya la política de marcha `y` después del relevo, no la de levantarse, así que mi hipótesis de que la postura baja era la causa **no se sostiene**. Falta saber si cae el relevo (la marcha `y`, que a 6 V ya es frágil) o la política de levantarse: `measure_getup.py --no-switch` deja a la de levantarse sola los 5 s y lo separa.

### `levantarse_b` sin relevo (`--no-switch`; `results/training_getup_levantarse_b_*_sin_relevo.json`)

| Tensión | Boca abajo: se levantan / aguantan 5 s | Boca arriba: se levantan / aguantan 5 s | Pelvis |
|---|---|---|---|
| 6,0 V | 100 % / 100 % | 100 % / 100 % | 0,163 m |
| 6,6 V | 100 % / 100 % | 100 % / 100 % | 0,164 m |
| 7,4 V | 100 % / 100 % | 100 % / 100 % | 0,164 m |

Salvedades de la candidata:
- **Es muy rápida y poco creíble sin más comprobación:** en el vídeo boca abajo está de pie a los 0,8 s (la mediana medida hasta cumplir 3 s de pie es 3,9 s). Sospecho un impulso brusco; el modelo de servo BAM limita el par, pero **la simulación no hace chocar brazos, piernas y tronco** y puede haber apoyos que atraviesan piezas. No lo he comprobado.
- Acaba con las piernas muy abiertas y flexionadas (se ve en los vídeos); no sé si el robot real aguanta esa postura.
- **(Arreglado el 24 dic con la marcha `relevo`, ver abajo.) El relevo a la marcha `y` falla** (6–18 % de caídas a 7,4 V; hasta el 18 % a 6 V y 6,6 V para `b`, y más para `c`).
- Aguante medido solo 5 s.
- Nada probado en el robot real; M2 pide 8 de 10 intentos allí.

### `levantarse_b` con la marcha `relevo` (24 dic 2026, 256 robots; `results/training_getup_levantarse_b_relevo_*.json`, `..._relevo2_*.json`)

El relevo fallaba por la marcha `y`, no por `levantarse_b`. Con la marcha entrenada desde los estados finales de `levantarse_b` (`marcha_nueva_relevo`, ver [walking-training.md](walking-training.md)), **el criterio original (con relevo) sí se cumple**:

| Tensión | Inicio | Se levantan | No caen tras el relevo con `relevo` | con `relevo2` |
|---|---|---|---|---|
| 6,0 V | boca abajo / arriba | 99,6 % / 99,2 % | 96,1 % / 95,7 % | 99,2 % / 99,2 % |
| 6,6 V | boca abajo / arriba | 100 % / 100 % | 97,3 % / 96,5 % | 100 % / 100 % |
| 7,4 V | boca abajo / arriba | 100 % / 100 % | 98,1 % / 99,2 % | 100 % / 100 % |

Comando: `scripts/measure_getup.py --checkpoint policies/levantarse_b_model_5998.pt --walk-checkpoint policies/marcha_nueva_relevo_model_27987.pt --name <nombre> --vin 6.0 [--prone-fraction 0.0]`. Los estados de partida se obtienen con `scripts/export_getup_end_states.py --checkpoint policies/levantarse_b_model_5998.pt --output policies/estados_finales_levantarse_b.pt`. El 95,7 % de `relevo` a 6 V es el mínimo y queda cerca del límite (95 %). La marcha `relevo` tiene salvedades de M1 (par y aguante a 6 V): ver walking-training.md. Siguen sin comprobarse: la subida muy rápida (0,8 s), el choque brazos–piernas y todo en el robot real.

## Cómo repetirlo (desde `training/`)

```
export PYTHONUTF8=1 DANNY_SELF_COLLISION=1
DANNY_DR_STAGE=1 DANNY_PRONE_FRACTION=0.5 DANNY_GETUP_POSE_WEIGHT=4 DANNY_GETUP_ASSIST=1 .venv/Scripts/train.exe Mjlab-GetUp-Danny --env.scene.num-envs 4096 --agent.max-iterations 3000 --agent.run-name levantarse_f
DANNY_DR_STAGE=3 DANNY_PRONE_FRACTION=0.5 DANNY_GETUP_POSE_WEIGHT=4 .venv/Scripts/train.exe Mjlab-GetUp-Danny --env.scene.num-envs 4096 --agent.max-iterations 2000 --agent.resume True --agent.load-run <carpeta de levantarse_f> --agent.load-checkpoint model_2999.pt --agent.run-name levantarse_g
.venv/Scripts/python.exe scripts/measure_getup.py --checkpoint policies/levantarse_g_model_4998.pt --walk-checkpoint policies/marcha_nueva_relevo_postura.pt --name levantarse_g_boca_abajo_7.4V --vin 7.4 [--prone-fraction 0]
.venv/Scripts/python.exe scripts/measure_getup_interference.py --checkpoint policies/levantarse_g_model_4998.pt --name levantarse_g --vin 7.4 --num-envs 16 --seconds 5
.venv/Scripts/python.exe scripts/record_getup_video.py --checkpoint policies/levantarse_g_model_4998.pt --name levantarse_g --vin 7.4
```
