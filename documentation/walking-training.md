# Entrenamiento de la marcha (M1)

Estado del paso 7.2 del [ROADMAP](../ROADMAP.md), a 28 de diciembre de 2026. Todo se entrenó y se midió en simulación, en una RTX 3080 Ti con
mjlab y RSL-RL (PPO), con el modelo `model/danny.xml` y el servo con el modelo BAM. **Nada se ha probado en el robot real y M1 no está cerrado.**

## Candidata vigente: `marcha_brazos_b` (28 dic 2026)

`training/policies/marcha_brazos_b_model_19889.pt` y `policies/marcha_brazos_b.onnx`. Sustituye a `marcha_ciclo_c`, que al parar se quedaba con los brazos levantados y a 6 V no aguantaba tres de los golpes andando.
En simulación cumple **todos los movimientos de M1 y todos los empujones, a 7,4 y a 6 V**, con aleatorización completa y choque de todo el cuerpo. Órdenes: 0,117 / 0,078 / 0,03 m/s y 0,5 rad/s; 256 robots, 20 s.

| Movimiento | 7,4 V | 6 V | Cumple desde |
|---|---|---|---|
| Adelante | 0,1257 m/s | 0,1137 m/s | 0,1053 |
| Atrás | 0,0824 m/s | 0,0770 m/s | 0,0702 |
| Lateral izquierda / derecha | 0,0363 / 0,0350 m/s | 0,0331 / 0,0320 m/s | 0,027 |
| Giro izquierda / derecha | 0,564 / 0,553 rad/s | 0,527 / 0,516 rad/s | 0,45 |
| Quieto, sin caer | 99,6 % | 100 % | 95 % |

| Comprobación | 7,4 V | 6 V | Límite |
|---|---|---|---|
| Par de pierna, p99 del peor servo (adelante, rodilla) | **64,7 % del bloqueo, con poco margen** | 67,5 % | 66 % / 90 % |
| Empujones de 0,22 N·s (0,15 atrás), el peor de pie / andando | 100 / 99,6 % | 96,9 / 96,9 % | 95 % |
| Brazos y cuello al parar después de andar, percentil 95 | 0,07 rad | 0,08 rad | 0,3 rad |
| Piernas que se atraviesan más de 5 mm | 0 % de los pasos; en la lateral izquierda se rozan en el 1,5 %, 1,5 mm como mucho | sin medir | 1 % |
| 60 s con empujones de 0,20 m/s, peor movimiento | 100 % sin caer | 99,2 % | 95 % |
| 300 s con empujones de 0,12 m/s, peor movimiento | 100 % sin caer en los cinco | 100 % sin caer en los cinco | 95 % |
| Se levanta con `levantarse_g` / no cae al pasar a la marcha | 100 / 100 % | 97,3 / 100 % | 95 % |

Detalle de los empujones en [push-recovery.md](push-recovery.md); señalar y mirar, en [point-and-look.md](point-and-look.md); encadenar con cuclillas y patada, en [transitions.md](transitions.md).

**Lo que tiene que hacer el robot:** la política necesita la **orden corregida**: avance por 1,05, lateral por 1,3 y giro por 1,15 en la entrada `command` (`COMMAND_GAIN` en `env_cfgs.py`; el ONNX no la
aplica), y el reloj de marcha con un **ciclo de 0,40 s**. Ángulo de cada servo = postura de pie + 0,3 × acción. La corrección compensa que anda más despacio de lo que se le pide; está ajustada en
simulación y habrá que volver a ajustarla con el robot real. A 7,4 V anda más rápido de la orden (7 % adelante, hasta 21 % de lado) a cambio de llegar con la batería baja. Con el avance por 1,1 la rodilla subía al 65,5 %.

Resultados: `results/training_{movements,torque,stop,endurance,leg_interference,onnx}_marcha_brazos_b*.json` y `results/training_getup_relevo_marcha_brazos_b_{7.4,6.0}V.json`. Para repetirlos, desde `training/`:

```
.venv/Scripts/python.exe scripts/measure_movements.py --checkpoint policies/marcha_brazos_b_model_19889.pt --name marcha_brazos_b_7.4V --vin 7.4
.venv/Scripts/python.exe scripts/measure_stop.py --checkpoint policies/marcha_brazos_b_model_19889.pt --name marcha_brazos_b --vin 7.4
```

Para verla: `results/videos/marcha_brazos_b_{adelante,atras,lateral_izquierda,giro_izquierda,quieto}.mp4`.

**Lo que hizo falta para llegar aquí** (cada paso, en la tabla de la cadena): premiar la velocidad media de un ciclo de paso y no la instantánea; entrenar con simetría izquierda-derecha; empujones más frecuentes
y más fuertes de lado; un ciclo de paso de 0,40 s en vez de 0,60, que es lo que más ayudó con los golpes laterales; corregir la orden; castigar los brazos levantados estando parado; y entrenar con
la batería baja, que es lo que arregló los golpes a 6 V.

**Las políticas anteriores al 26 dic** se entrenaron con las piernas rectas por un error en `robot.py` (corregido; detalle en [getup-training.md](getup-training.md)). Para medir las marchas anteriores a `marcha_ciclo_a` hay que poner
`DANNY_GAIT_PERIOD_S=0.6 DANNY_COMMAND_GAIN=1,1,1`; `marcha_ciclo_a` lleva 0,5 y `marcha_ciclo_b`, 0,4, las dos sin corrección. `marcha_ciclo_c` se mide con `DANNY_COMMAND_GAIN=1.1,1.3,1.15`. Las marchas intermedias, de `marcha_postura_a` a `marcha_ciclo_b`, `marcha_ciclo_d` y `marcha_brazos_a`, no están versionadas: solo están en la
computadora de entrenamiento.

## Dónde está el código

Todo en `training/`. Los puntos de control de `training/logs/` no se versionan; las políticas que importan, `h` (modelo 5997), `k` (modelo 8995, mejor velocidad y aguante pero **cruza los pies**) y `p` (modelo 14992), `r` (modelo 16991) y `s` (modelo 18990, el candidato sin cruce), están en `training/policies/` (5 MB cada una).

| Qué | Dónde |
|---|---|
| Tarea registrada: `Mjlab-Velocity-Flat-Danny` | `src/danny_training/tasks.py` |
| Robot, actuador BAM con rozamiento aleatorizado, reloj de marcha | `robot.py`, `actuator.py`, `gait_clock.py` |
| Entorno, recompensas y aleatorización (etapas 1 a 3); lo que se cambia de un entrenamiento a otro son variables `DANNY_*` | `env_cfgs.py` |
| Órdenes con sesgo hacia los extremos (lateral, giro) | `commands.py` |
| Recompensas propias (exceso de par, rodilla recta, separación de pies `feet_lateral_clearance`) | `mdp.py` |
| Espejo izquierda-derecha para la pérdida de simetría (`DANNY_MIRROR_LOSS`) | `symmetry.py` |
| Cargar una política y medirla | `evaluation.py` |
| Medidas | `scripts/measure_movements.py`, `measure_actuator_torque.py`, `diagnose_joint_limits.py`, `measure_endurance.py`, `measure_stand_zero_action.py`, `diagnose_lateral_gait.py` (pies cruzados y topes de cadera en lateral) |

Resultados en `results/training_*.json` y `results/diagnostico_limites_*.json`.

## Criterio (mío, provisional, fijado antes de medir)

No sale de los requisitos, que fijan las velocidades y los límites de par pero no el método de medida.

- **Velocidad (`measure_movements.py`):** 128 a 256 robots, 20 s, aleatorización completa (etapa 3), sin empujones. Un movimiento cumple si al menos el
  95 % no cae y la velocidad lograda es al menos el 90 % de la orden. Órdenes: adelante 0,117 m/s, atrás 0,078, lateral 0,03, giro 0,5 rad/s. Quieto: velocidad
  media de 0,01 m/s o menos y giro de 0,05 rad/s o menos.
- **Par (`measure_actuator_torque.py`):** p99 del peor par de pierna por debajo del 66 % del bloqueo a 7,4 V y del 90 % a 6 V. Aproximo la curva del servo con el
  par de bloqueo (0,7487 N·m a 7,4 V; 0,607 a 6 V); no es la curva real. `actuator_force` es el par ordenado por el muelle, no el medido: apoyar contra un tope
  lo infla.
- **Aguante (`measure_endurance.py`):** al menos el 95 % de 128 robots sin caer durante 300 s con empujones de 0,12 m/s, y durante 60 s con 0,20 m/s,
  cada 3 a 6 s. Los valores de los empujones son los de la guía y de la etapa 3, no un requisito de M1.

## Cadena de entrenamientos

Cada uno continúa del anterior (`--agent.resume True --agent.load-run <carpeta> --agent.load-checkpoint model_N.pt`; la numeración sigue, así que 1 500
iteraciones desde la 5997 terminan en la 7496). 4 096 entornos, semilla 7, etapa 1 salvo `j` y `k`.

| Run | Cambio respecto al anterior |
|---|---|
| `c` | Desviación de la recompensa de velocidad 0,125, pie a 10 mm, castigo de par con límite 0,45 N·m y peso 20 |
| `e2` | Desviación 0,05 (`DANNY_TRACK_LINEAR_STD`) |
| `f` | `e2` + órdenes sesgadas a los extremos con probabilidad 0,6 y castigo de par con peso 40 |
| `g` | `f` + 1 500 its con sesgo 0,8 y límite de par 0,40 |
| `h` | `g` + 1 500 its con castigo de rodilla recta (flexión mínima 0,5 rad, peso 5) y castigo de topes ×5 |
| `i` | `h` + 1 500 its con desviación 0,03. **Descartado:** no mejora a `h` |
| `j` | `h` + 1 500 its con la etapa 2 de aleatorización (`DANNY_DR_STAGE=2`) |
| `k` | `j` + 1 500 its con la etapa 3 (`DANNY_DR_STAGE=3`). Mejor velocidad y aguante, pero cruza los pies |
| `l2` | `k` + castigo de pies cruzados con peso 2 (1 024 robots). **Descartado:** no camina |
| `m` | `k` + castigo con peso 0,2 (`DANNY_FEET_CLEARANCE_WEIGHT=0.2`, 2 048 robots, 2 000 its). No cruza |
| `n` | `m` + 2 000 its (4 096 robots) |
| `o` | `n` + 2 000 its con altura de pie 0,02 m. **Descartado:** no mejora |
| `p` | `n` + 2 000 its con desviación de velocidad 0,03 |
| `q` | `p` + 2 000 its con desviación 0,02. Igual que `p`; se deja de variar |
| `r` | `p` + 2 000 its con empujones de entrenamiento de 0,25 m/s (`DANNY_PUSH_M_S=0.25`) y desviación 0,03 |
| `s` | `r` + 2 000 its, mismos ajustes. **Candidata sin cruce** |
| `t` | `s` + 2 000 its, mismos ajustes. Igual que `s` (adelante 0,1079, atrás 0,0667, lateral 0,0085 y 0,0154, giro 0,40 y −0,44 rad/s, cruce 0 %): no se guarda |
| `u` | `s` + 2 000 its con el peso de pies cruzados en 0,1 (`DANNY_FEET_CLEARANCE_WEIGHT=0.1`). Cruce 0 % pero no mejora: adelante 0,110, atrás 0,0621, lateral 0,0104 y 0,0142, giro 0,405 y −0,406; las suelas se solapan de lado el 10–30 % del tiempo. No se guarda |
| `v` | `s` + 2 000 its con el 90 % de órdenes extremas (`DANNY_CMD_EXTREME_PROB=0.9`). Cruce 0 %, no mejora: adelante 0,1093, atrás 0,0629, lateral 0,0128 y 0,0137, giro 0,413 y −0,422. No se guarda. **Con `p`, `q`, `t`, `u` y `v` son cinco tandas en el mismo techo: se deja de variar la recompensa** |
| `w` | `s` + 2 000 its con otra semilla (11) y los mismos ajustes que `s`, para medir el ruido. Cruce 0 %, sin caídas: adelante 0,1085, atrás 0,0664, lateral 0,0099 y 0,012, giro 0,414 y −0,427; dentro del ruido de `s` y `t`. No se guarda |
| `x` | `s` + 3 000 its con el choque entre las dos piernas activo en la simulación (`DANNY_LEG_COLLISION=1`, `robot.py`) y la penalización `mdp.leg_leg_penetration` (`DANNY_LEG_CONTACT_WEIGHT=1`); `training/policies/marcha_nueva_x_model_21989.pt`. **Realizable pero casi no se mueve de lado:** las piernas se atraviesan más de 5 mm el 0 % de los pasos en los cinco movimientos, sin cruce (0 %) y sin caídas; a 7,4 V adelante 0,1123 m/s (mejor que `s`), atrás 0,0572 (`s` 0,0661), **lateral 0,0016 y 0,0009 (`s` 0,0122 y 0,0144)**, giro 0,253 y −0,262 rad/s (`s` 0,4365 y −0,4297); quieto cumple. Con el choque, las piernas ya no pueden pasar una junto a la otra y la lateral y el giro se hunden. La recompensa media bajó de 53,3 a 47,5 y el choque seguía en el 12 % de los robots durante el entrenamiento (cualquier roce). |
| `y` | `x` + 3 000 its con los mismos ajustes (`training/policies/marcha_nueva_y_model_24989.pt`). **No recupera la lateral ni el giro:** choque entre piernas >5 mm el 0 % de los pasos, cruce 0 %, sin caídas; a 7,4 V adelante 0,1101 m/s, atrás 0,0568, lateral 0,0023 y 0,0024, giro 0,192 y −0,193 rad/s; quieto cumple. La recompensa media bajó a 46 y se recuperó a 52,6, pero las velocidades no mejoran respecto a `x`. **Con 6 000 its de entrenamiento con choque, adelante se mantiene (0,110–0,112) y atrás baja al 82 %, pero la lateral (0,002) y el giro (0,19–0,26) quedan muy por debajo de M1.** Se deja de variar la recompensa. **Cerrada como candidata de M1 el 23 dic (decisión del usuario de aceptar la lateral y el giro bajos).** Medidas completas de `y` (128 robots, aleatorización completa; `results/training_endurance_marcha_nueva_y_*`, `training_torque_marcha_nueva_y_final_*`, `training_movements_marcha_nueva_y_final_6.0V.json`): **7,4 V:** aguante de 300 s con empujones de 0,12 m/s **cumple** (adelante 100 %, atrás 95,3 %, giro 100 %, quieto 97,7 %); 60 s con 0,20 m/s no cumple (adelante 93,8 %, atrás 83,6 %, lateral 94,5 %, giro 93,8 %, quieto 80,5 %); par de las piernas p99 de 0,46 a 0,63 del bloqueo (límite 0,66, cumple por poco en rodilla derecha, 0,631 adelante), máximo 0,998–1,022 en rodilla (toca el bloqueo, como las demás). **6 V:** aguante de 300 s **no cumple** (adelante 98,4 %, atrás 92,2 %, giro 99,2 %, quieto 94,5 %); 60 s con 0,20 m/s tampoco (atrás 79,7 %, quieto 85,9 %); par p99 de 0,50 a 0,70 del bloqueo (límite 0,90, cumple); velocidades a 6 V: adelante 0,1034 m/s (88 %, no cumple), atrás 0,0525 (67 %), lateral 0,0013 y 0,0011, giro 0,143 y −0,133, quieto cumple. Resumen: a 7,4 V cumple quieto, adelante, el par y el aguante de la guía; atrás al 73 %, y lateral y giro lejos de M1; a 6 V pierde aguante y velocidad. Sin probar en el robot real. |
| `z` | `y` + 3 000 its con las cajas de choque de las piernas encogidas 2,5 mm por lado (`DANNY_LEG_BOX_SHRINK_M=0.0025`, la altura de la planta no cambia; en la simulación dos cajas se solapan hasta 5 mm antes de chocar), semilla 7 (`training/policies/marcha_nueva_z_model_27987.pt`, 23 dic 2026, 7,4 V, 256 robots). **Casi igual que `y`: no libera la lateral ni el giro.** Adelante 0,1143 m/s (98 %, cumple), atrás 0,0631 (81 %), lateral 0,0023 y 0,0017 (de 0,03), giro 0,161 y −0,130 rad/s (de 0,5), quieto cumple; sin cruce de pies (0 %); 0,4 % de caídas en lateral derecha y en giro derecha (1 de 256 robots). Con las cajas completas (medido sin el margen) las piernas se atraviesan más de 5 mm el 0 % de los pasos en los cinco movimientos, distancia mínima −0,4 a −4,2 mm. Conclusión: encoger las cajas 2,5 mm por lado no basta; atrás sube un poco (0,057 a 0,063) y el giro baja (0,19 a 0,13–0,16), dentro del ruido entre semillas. No he probado márgenes mayores. |
| `z2` | `z` + 3 000 its con las cajas de las piernas encogidas 5 mm por lado (`DANNY_LEG_BOX_SHRINK_M=0.005`: dos cajas se solapan hasta 10 mm antes de chocar en la simulación), semilla 7 (`training/policies/marcha_nueva_z2_model_30986.pt`, 23 dic 2026, 7,4 V, 256 robots). **Sin mejora: el margen mayor tampoco libera la lateral ni el giro.** Adelante 0,1142 m/s (98 %, cumple), atrás 0,0534 (68 %, peor que `y` y `z`), lateral 0,0018 y 0,0020 (de 0,03), giro 0,230 y −0,138 rad/s (de 0,5), quieto cumple; sin caídas ni cruce de pies (0 %). Con las cajas completas, las piernas se atraviesan más de 5 mm el 0 % de los pasos en los cinco movimientos, distancia mínima −1,3 a −4,1 mm: las cajas no eran el límite. Conclusión: `x`, `y`, `z` y `z2` dan el mismo techo (lateral ≈0,002 m/s, giro 0,13–0,26 rad/s) aunque el margen pase de 0 a 5 mm por lado; el límite de la lateral y el giro no está en el tamaño de las cajas. No es candidata y no se subió ONNX ni vídeos. |
| `relevo` | `y` + 3 000 its con el 50 % de los reinicios en los estados con que acaba `levantarse_b` (`DANNY_GETUP_END_STATES`, `DANNY_GETUP_END_FRACTION=0.5`; `scripts/export_getup_end_states.py`), semilla 11 (`training/policies/marcha_nueva_relevo_model_27987.pt`). **Arregla el relevo desde levantarse** (ver [getup-training.md](getup-training.md)) y mantiene casi todo M1; **candidata del relevo, no cumple el par**: ver abajo. |
| `marcha_postura_a` | Desde cero con la postura de pie corregida y el choque completo, etapa 1, 3 000 its (`training/policies/marcha_postura_a_model_2999.pt`, 27 dic 2026, 7,4 V, 256 robots, `results/training_movements_marcha_postura_a_7.4V.json`). **Recupera el giro sin atravesar las piernas: 0,383 y −0,393 rad/s** (`y`: 0,19), sin llegar a 0,45. Adelante 0,1053 m/s (cumple justo; no cae el 96,5 %), atrás 0,0672 (no cumple), lateral 0,0024 y 0,0033 (no cumple), quieto cumple. Entrenó casi sin `leg_leg_penetration` por un fallo ya corregido; falta medir cuánto se atraviesan las piernas |
| `marcha_lateral_a` | `marcha_postura_a` + 1 500 its con el premio de la velocidad media de un ciclo (`DANNY_TRACK_WINDOW_S=0.6`) y `leg_leg_penetration` arreglada, etapa 1 (`training/policies/marcha_lateral_a_model_4498.pt`, 27 dic 2026, 7,4 V, 256 robots, `results/training_movements_marcha_lateral_a_7.4V.json`). **Anda de lado: 0,0236 y 0,0268 m/s**, el 79 y el 89 % (no cumple por poco). Adelante 0,1106 pero no cae solo el 94,9 % (no cumple por poco), atrás 0,0774 (cumple), giro 0,346 y −0,341 rad/s (no cumple), quieto cumple. Se balancea de lado más del doble; ver `marcha_lateral_b` y `marcha_lateral_c` |
| `marcha_lateral_b` | `marcha_lateral_a` con el 10 % del balanceo como error (`DANNY_TRACK_SWAY_FACTOR=0.1`) y el giro con la media (`DANNY_TRACK_MEAN_YAW=1`). **Parada en la it 5150 de 5 998 y no guardada: dejó de andar hacia delante** (0,023 m/s; 128 robots, 10 s, 7,4 V), aunque el giro cumplía (0,456 y −0,477 rad/s). Con el andar balanceado de `marcha_lateral_a`, avanzar da menos premio total (4,61) que quedarse casi en el sitio (4,90); con el de `marcha_postura_a` da 6,64 |
| `marcha_lateral_c` | Los mismos premios que `marcha_lateral_b`, pero desde `marcha_postura_a`, etapa 1. **Parada hacia la it 3 850 de 4 999, estancada, y no guardada.** En la it 3750 (128 robots, 10 s, 7,4 V): giro 0,503 y −0,435 rad/s, adelante 0,0945, atrás 0,0654, lateral 0,0089 y 0,0178 m/s. El castigo al balanceo era demasiado fuerte: andar de lado como `marcha_lateral_a` solo subía el premio total de 6,58 a 6,69; con 0,03, y contando igual el rebote vertical, de 6,66 a 7,24 |
| `marcha_lateral_d` | `marcha_lateral_c` con `DANNY_TRACK_SWAY_FACTOR=0.03`, 2 000 its, etapa 1 (`training/policies/marcha_lateral_d_model_5799.pt`, 27 dic 2026, 7,4 V, 256 robots, `results/training_movements_marcha_lateral_d_7.4V.json`). **Cumple todo menos la lateral:** adelante 0,1078 m/s, atrás 0,0725, giro 0,489 y −0,466 rad/s, quieto; lateral 0,025 y 0,0196 m/s (83 y 65 %, no cumple). No cae el 96,9 % o más. Las piernas se atraviesan 1 mm como mucho (0 % de los pasos pasa de 5 mm; 32 robots, 6 s, `training_leg_interference_marcha_lateral_d.json`). Par p99 de la peor articulación: 65 % del bloqueo a 7,4 V, adelante (límite 66 %, justo), y 70 % a 6 V (límite 90 %). Sigue en `marcha_simetrica_a` |
| `marcha_empujones_a` y `marcha_simetrica_a` | `marcha_lateral_d` en etapa 3, con el 30 % de los reinicios en los estados finales de `levantarse_g`. La `a`, con empujones de ±0,30 m/s por eje, se paró hacia la it 6 900 sin mejorar los empujones ([push-recovery.md](push-recovery.md)). `marcha_simetrica_a`, con ±0,27 y pérdida de simetría (`DANNY_MIRROR_LOSS=0.5`), 2 500 its (`training/policies/marcha_simetrica_a_model_8298.pt`, 27 dic 2026, 256 robots, `results/training_movements_marcha_simetrica_a_{7.4,6.0}V.json`). **Iguala los dos lados, pero no cumple.** A 7,4 V: adelante 0,1079, atrás 0,0781 y quieto cumplen; giro 0,430 y −0,415 rad/s y lateral 0,0167 y 0,0168 m/s no. A 6 V: atrás 0,0706 y quieto cumplen; adelante 0,0963, giro 0,362 y −0,365 y lateral 0,0092 y 0,0113 no. No cae el 97,7 % o más. Empujones en [push-recovery.md](push-recovery.md) |
| `marcha_cero_a` | Desde cero con los premios corregidos (`DANNY_TRACK_WINDOW_S=0.6 DANNY_TRACK_SWAY_FACTOR=0.03 DANNY_TRACK_MEAN_YAW=1`) y simetría 1, etapa 1. **Parada hacia la it 1 300 de 3 000, no guardada: no aprendía a andar hacia delante.** En la it 1250 (128 robots, 10 s, 7,4 V): giro 0,452 y −0,460 rad/s, atrás 0,0731, lateral 0,0162 y 0,0175, adelante 0,0194 m/s. Con la tolerancia de 0,03 m/s, casi parado con orden de 0,117 el premio de velocidad es 0 y no guía |
| `marcha_ancha_a` | Desde `marcha_cero_a`, con la mitad del premio de velocidad a una tolerancia de 0,1 m/s (`DANNY_TRACK_WIDE_STD=0.1`), etapa 1, 2 000 its (`training/policies/marcha_ancha_a_model_3299.pt`, 27 dic 2026, 7,4 V, 256 robots, `results/training_movements_marcha_ancha_a_7.4V.json`). **Cumple todo menos la lateral, y con orden de moverse no cae ninguno:** adelante 0,109 m/s, atrás 0,0713, giro 0,457 y −0,451 rad/s, quieto (no cae el 97,7 %); lateral 0,0204 y 0,0227 m/s (68 y 76 %, no cumple) |
| `marcha_ancha_b` | `marcha_ancha_a` en etapa 3, con empujones de ±0,27 m/s y el 30 % de los reinicios en los estados finales de `levantarse_g`. Con 4 096 robots hasta la it 4 500; desde ahí **con 2 048** y hasta la 6 299: otro programa del equipo carga 6,8 GB en la tarjeta gráfica cada 15 min y, sin sitio para los dos, el entrenamiento se bloqueó cinco veces el 27 dic. (`training/policies/marcha_ancha_b_model_6298.pt`, 256 robots, `results/training_movements_marcha_ancha_b_{7.4,6.0}V.json`). **No cumple: se queda corta de velocidad.** A 7,4 V: giro 0,538 y −0,490 rad/s y quieto (no cae el 95,3 %) cumplen; adelante 0,1016, atrás 0,0531 y lateral 0,0171 y 0,0220 m/s no. A 6 V: adelante 0,0915, atrás 0,0449, lateral 0,0114 y 0,0134, giro 0,465 (cumple) y −0,437 rad/s. Empujones en [push-recovery.md](push-recovery.md) |
| `marcha_ordenes_a` | Desde `marcha_ancha_b`, mismas condiciones, con órdenes de entrenamiento mayores que las de M1: ×1,25 en avance y retroceso y ×1,7 en lateral (opción retirada después); la medida no cambia. Motivo, medido con `marcha_ancha_b` a 7,4 V: con orden lateral de 0,03 va a 0,016, pero con 0,045 va a 0,027 y con 0,06 a 0,030; con 0,14 adelante va a 0,118. Puede ir más rápido, y quedarse en 0,018 con orden de 0,03 apenas le quita un 8 % del premio. 2 048 robots. **Parada hacia la it 7 600 de 8 798, no guardada: no mejoraba.** En la it 7 500 (7,4 V, 128 robots, 10 s): adelante 0,1006, atrás 0,0529, lateral 0,0177 y 0,0233 m/s, giro 0,507 y −0,478 rad/s, como al empezar. La etapa 3 es la que quita velocidad: `marcha_ancha_a` (etapa 1) hace 0,072 m/s hacia atrás donde esta hace 0,053, y el ruido de exploración sube de 0,24 a 0,37. Se separan las causas con pruebas cortas |
| `prueba_empujones`, `prueba_motores` y `prueba_ruido` | 400 its cada una desde `marcha_ancha_a`, 2 048 robots, para separar qué quita velocidad en la etapa 3. No se guardan. 7,4 V, 128 robots, 10 s; adelante / atrás / lateral izquierda / derecha en m/s y ruido de exploración. **Etapa 1 con empujones de ±0,27:** 0,1058 / 0,0661 / 0,0119 / 0,0164, ruido 0,32. **Etapa 3 con ±0,12 y sin estados finales:** 0,1174 / 0,0738 / 0,0210 / 0,0217, ruido 0,24. **Etapa 3 completa con ±0,27 y `DANNY_ENTROPY_COEF=0.002`:** 0,1151 / 0,0698 / 0,0217 / 0,0239, ruido 0,20. Referencia, `marcha_ancha_b` en la it 3 700, con 4 096 robots: 0,1109 / 0,0621 / 0,0134 / 0,0190. Los empujones hacen que explore con más ruido, y eso quita velocidad; con menos premio a explorar se recupera. Empujones andando de 0,22 N·s parecidos en las cuatro, con los laterales entre 66 y 84 % |
| `marcha_precisa_a` | Desde `prueba_ruido`: etapa 3, ±0,27 m/s, estados finales de `levantarse_g`, simetría 1 y `DANNY_ENTROPY_COEF=0.002`. 2 048 robots, 2 500 its. (`training/policies/marcha_precisa_a_model_6197.pt`, 27 dic 2026, 256 robots, `results/training_movements_marcha_precisa_a_{7.4,6.0}V.json`). **La mejor en etapa 3, pero no cumple.** A 7,4 V: adelante 0,1124, atrás 0,0723, giro 0,476 y −0,459 rad/s y quieto cumplen; lateral 0,0224 y 0,0173 m/s no. A 6 V solo cumple quieto: adelante 0,1005, atrás 0,0669, giro 0,429 y −0,398, lateral 0,0201 y 0,0140. No cae el 98,1 % o más. Empujones en [push-recovery.md](push-recovery.md) |
| `marcha_lados_a` | Desde `marcha_precisa_a`, igual salvo dos cosas: empujones laterales de hasta ±0,36 m/s (`DANNY_PUSH_LATERAL_M_S`) y tolerancia estrecha de velocidad de 0,02 m/s en vez de 0,03. 2 048 robots, 2 500 its. (`training/policies/marcha_lados_a_model_8696.pt`, 27 dic 2026, 256 robots, `results/training_movements_marcha_lados_a_{7.4,6.0}V.json`). **No cumple; mejora e iguala la lateral.** A 7,4 V: adelante 0,1111 y quieto cumplen; atrás 0,0689, giro 0,500 y −0,423 rad/s y lateral 0,0235 y 0,0234 m/s. A 6 V solo cumple quieto: adelante 0,1014, atrás 0,0620, giro 0,440 y −0,376, lateral 0,0192 y 0,0178. No cae el 98,4 % o más. Empujones en [push-recovery.md](push-recovery.md) |
| `marcha_apoyo_a` | Desde `marcha_lados_a`, igual salvo que el reloj de marcha pide cada pie en el aire el 30 % del ciclo en vez del 50 % (`DANNY_SWING_FRACTION=0.3`), con ratos de doble apoyo. Motivo en [push-recovery.md](push-recovery.md). 2 048 robots, 3 000 its. (`training/policies/marcha_apoyo_a_model_11695.pt`, 28 dic 2026, 256 robots, `results/training_movements_marcha_apoyo_a_{7.4,6.0}V.json`). **No cumple: pierde velocidad.** A 7,4 V: giro 0,465 y −0,452 rad/s y quieto cumplen; adelante 0,0998, atrás 0,0553 y lateral 0,0190 y 0,0196 m/s no. A 6 V solo cumple quieto: adelante 0,0930, atrás 0,0501, giro 0,431 y −0,386, lateral 0,0162 y 0,0170. No cae el 98,4 % o más |
| `prueba_frecuentes`, `prueba_explora`, `prueba_balanceo` y `prueba_sin_apoyo` | 600 its cada una, 2 048 robots, para que aguante los golpes laterales andando. No se guardan. 7,4 V, 128 robots, 10 s; golpe de 0,22 N·s a la izquierda / derecha y adelante / atrás / lateral izquierda / derecha en m/s. **Desde `marcha_apoyo_a`, empujones cada 1,5 a 3 s en vez de 3 a 6:** 85 / 90 %, 0,1028 / 0,0550 / 0,0200 / 0,0185. **Lo mismo con entropía 0,005:** 88 / 91 %, 0,0832 / 0,0400 / 0,0098 / 0,0152. **Desde `marcha_apoyo_a`, castigo al balanceo de 0,1 en vez de 0,03:** 82 / 80 %, 0,0965 / 0,0390 / 0,0169 / 0,0143. **Desde `marcha_lados_a`, sin doble apoyo y con empujones cada 1,5 a 3 s:** 81 / 82 %, 0,1071 / 0,0664 / 0,0234 / 0,0180. Los empujones frecuentes ayudan con doble apoyo; sin él hay más velocidad y menos aguante. Más exploración y más castigo al balanceo, descartados |
| `prueba_vuelo40` y `prueba_ciclo50` | 800 its cada una desde `prueba_sin_apoyo`, con empujones frecuentes y cada pie en el aire el 40 % del ciclo. La primera con el ciclo de 0,6 s; la segunda con 0,5 s (`DANNY_GAIT_PERIOD_S`). No se guardan. 7,4 V, 128 robots, 10 s; golpe de 0,22 N·s andando a la izquierda / derecha, adelante / atrás / lateral izquierda / derecha en m/s y giro en rad/s. **Ciclo de 0,6 s:** 86 / 83 %, 0,0879 / 0,0631 / 0,0181 / 0,0197, giro 0,492 y −0,458. **Ciclo de 0,5 s:** 89 / 89 %, 0,1059 / 0,0667 / 0,0199 / 0,0215, giro 0,472 y −0,464, con los pies a 56 mm. Gana el ciclo corto: menos tiempo para volcar antes del siguiente apoyo, sin perder velocidad |
| `marcha_ciclo_a` | Desde `prueba_ciclo50`, con lo mismo: etapa 3, ciclo de 0,5 s, vuelo del 40 %, empujones de ±0,27 m/s y ±0,36 de lado cada 1,5 a 3 s, estados finales de `levantarse_g`, simetría 1 y entropía 0,002. 2 048 robots, 3 000 its. Se mide con `DANNY_GAIT_PERIOD_S=0.5`. (`training/policies/marcha_ciclo_a_model_13093.pt`, 28 dic 2026, 256 robots, `results/training_movements_marcha_ciclo_a_{7.4,6.0}V.json`). **La mejor hasta ahora: no cae ninguno de los 256 en ningún movimiento. No cumple del todo.** A 7,4 V: adelante 0,1112, lateral izquierda 0,0282, giro izquierda 0,494 y quieto cumplen; atrás 0,0676, lateral derecha 0,0258 m/s y giro derecha −0,435 rad/s no, por poco. A 6 V solo cumple quieto: adelante 0,1021, atrás 0,0601, lateral 0,0229 y 0,0216, giro 0,442 y −0,386. Empujones en [push-recovery.md](push-recovery.md) |
| `prueba_ciclo44` y `prueba_ciclo40` | 800 its cada una desde `marcha_ciclo_a`, con lo mismo salvo el ciclo de paso, de 0,44 y 0,40 s. 7,4 V, 128 robots, 10 s, ninguna caída; golpe de 0,22 N·s andando a la izquierda / derecha, adelante / atrás / lateral izquierda / derecha en m/s y giro en rad/s. **0,44 s:** 95 / 98 %, 0,1069 / 0,0721 / 0,0212 / 0,0218, giro 0,515 y −0,484. **0,40 s:** 98 / 100 %, 0,1091 / 0,0719 / 0,0283 / 0,0270, giro 0,502 y −0,491. La de 0,40 s cumple en esta medida corta todo lo medido; se guarda como `marcha_ciclo_b` (`training/policies/marcha_ciclo_b_model_13892.pt`), medida completa en la fila siguiente |
| `marcha_ciclo_b` | Es `prueba_ciclo40` (28 dic 2026, 256 robots, `results/training_movements_marcha_ciclo_b_{7.4,6.0}V.json`). **La mejor hasta ahora: a 7,4 V solo falla la lateral derecha, por poco, y cumple todos los empujones.** Ningún robot cae al moverse. A 7,4 V: adelante 0,1085, atrás 0,0724, lateral izquierda 0,0279, giro 0,501 y −0,494 y quieto cumplen; lateral derecha 0,0262 no. A 6 V: adelante 0,0971, atrás 0,0645, lateral 0,0225 y 0,0214 y giro derecha −0,440 no; giro izquierda 0,451 y quieto sí. Se mide con `DANNY_GAIT_PERIOD_S=0.4`. Empujones en [push-recovery.md](push-recovery.md) |
| `marcha_ciclo_c` | Desde `marcha_ciclo_b`, con lo mismo, 3 000 its más. (`training/policies/marcha_ciclo_c_model_16891.pt`, 28 dic 2026, 256 robots, `results/training_movements_marcha_ciclo_c_{7.4,6.0}V.json`.) Sin corregir la orden, a 7,4 V solo falla la lateral derecha: adelante 0,1099, atrás 0,0739, lateral 0,0292 / 0,0250, giro 0,4541 / −0,4778. A 6 V solo cumple quieto: adelante 0,1012, atrás 0,0673, lateral 0,0228 / 0,0203, giro 0,4000 / −0,4385. Con la media de la política y su reflejo la lateral se reparte (0,0272 / 0,0268), así que falta velocidad de lado en conjunto, no solo a la derecha |
| `marcha_ciclo_c_corregida` y `marcha_ciclo_b_corregida` | Las mismas políticas, sin entrenar más, con la orden corregida (`DANNY_COMMAND_GAIN=1.1,1.3,1.15`): la política ve la orden de avance por 1,1, la lateral por 1,3 y el giro por 1,15, y **se mide contra la orden sin corregir**. Se eligió tras ver que `marcha_ciclo_c`, pidiéndole un 20 % más, llega a las seis velocidades a 7,4 V y a cinco a 6 V. **`marcha_ciclo_c` corregida cumple todos los movimientos a 7,4 y 6 V, sin caídas.** 7,4 V: adelante 0,1188, atrás 0,0797, lateral 0,0372 / 0,0330, giro 0,5379 / −0,5600. 6 V: adelante 0,1086, atrás 0,0742, lateral 0,0298 / 0,0277, giro 0,4847 / −0,5109. `marcha_ciclo_b` corregida cumple a 7,4 V y a 6 V falla atrás (adelante 0,1063, atrás 0,0681, lateral 0,0305 / 0,0285, giro 0,5267 / −0,5174). El robot tiene que aplicar la misma corrección a la entrada `command`; con el robot real habrá que volver a ajustarla. A 7,4 V la lateral se pasa de la orden (0,03 m/s) |
| `marcha_ciclo_d` | Desde `marcha_ciclo_c`, 1 500 its, empujones de avance hasta ±0,33 m/s y la orden corregida puesta al entrenar | **Descartada.** La lateral no cumple a 7,4 V (0,026 y 0,025 m/s) y a 6 V no cumple ningún movimiento (adelante 0,097, atrás 0,069, giro 0,43). Explicación probable: al ver la orden ya corregida mientras entrena, la política aprende a deshacerla; **la corrección se pone después de entrenar, no al entrenar**. Tampoco arregla el golpe a 6 V |
| `marcha_brazos_a` | Desde `marcha_ciclo_c`, 1 500 its, sin corregir la orden al entrenar y con castigo por quedarse parado con los brazos fuera de sitio (`DANNY_STILL_ARMS_WEIGHT=0.5`) | **Arregla los brazos: 0,06 rad al parar** (`marcha_ciclo_c`, 2,4), y mirar cumple al 100 %. Cumple todas las velocidades a 7,4 y 6 V y el par (63 % a 7,4 V). **No es candidata:** a 6 V de pie baja el golpe hacia delante a 91,4 %; andando es mejor que `marcha_ciclo_c` ([push-recovery.md](push-recovery.md)) |
| `marcha_brazos_b` | Desde `marcha_brazos_a`, 1 500 its, entrenando entre 6 y 7 V (`DANNY_VIN_MAX=7.0`) en vez de hasta 8,4 V. (`training/policies/marcha_brazos_b_model_19889.pt`) | **Candidata: cumple todo**, incluidos los ocho golpes a 6 V |
| `relevo2` | `relevo` + 2 000 its con la penalización de par de las piernas doble (`DANNY_LEG_TORQUE_WEIGHT=80`) y el 35 % de reinicios en estados finales (`training/policies/marcha_nueva_relevo2_model_29986.pt`). Par cumple, pero adelante cae a 0,0875 m/s. No candidata |
| `relevo3` | `relevo2` + 2 000 its con peso de par 55: no queda a medio camino, sino peor en las dos cosas (adelante 0,0845, par atrás 0,714). Descartada, sin vídeos ni aguante |

**Ruido entre semillas.** `s`, `t` y `w` tienen los mismos ajustes y distinta semilla (`t` y `s` con la 7, `w` con la 11): dan adelante 0,108–0,109 m/s, atrás 0,066–0,067, lateral de 0,0085 a 0,0154 y giro de 0,40 a 0,44 rad/s. **Las diferencias entre `n`, `o`, `p`, `q`, `u` y `v` caen dentro de ese ruido (salvo el salto de `r` por los empujones de 0,25 m/s, que sí se vio en el aguante), así que no hay mejora real entre ellas.** Solo `s`, `t` y `w` se midieron en las mismas condiciones; la mejora de `s` sobre `r` en velocidad es del mismo orden que el ruido y no se debe tomar como concluyente. Una sola semilla del aguante (`r`, `s`) tampoco es concluyente.

Para repetir `h` (desde `g`, modelo 4498) y de ahí `j` y `k`, desde `training/` y con el `.venv`:

```bash
export PYTHONUTF8=1 DANNY_FOOT_TARGET_HEIGHT_M=0.01 DANNY_CMD_EXTREME_PROB=0.8 DANNY_LEG_TORQUE_LIMIT_NM=0.40 DANNY_LEG_TORQUE_WEIGHT=40
export DANNY_KNEE_MIN_BEND_RAD=0.5 DANNY_KNEE_STRAIGHT_WEIGHT=5 DANNY_JOINT_LIMITS_WEIGHT=5
```

```bash
DANNY_DR_STAGE=1 DANNY_PUSH_M_S=0.12 .venv/Scripts/train.exe Mjlab-Velocity-Flat-Danny --env.scene.num-envs 4096 --agent.max-iterations 1500 --agent.resume True --agent.load-run <carpeta de g> --agent.load-checkpoint model_4498.pt --agent.run-name marcha_nueva_h --agent.seed 7 --agent.logger tensorboard
```

Desde `l2` en adelante, `export DANNY_FEET_CLEARANCE_WEIGHT=<peso>` además de lo anterior (etapa 3, `--agent.max-iterations` 2 000 salvo `l2`), con `--agent.load-run` y `--agent.load-checkpoint` del run anterior de la tabla. Para `j` y `k`, el mismo comando con `DANNY_DR_STAGE=2` y `3`, sin `DANNY_PUSH_M_S` (así valen los empujones de la etapa: 0,16 y 0,20 m/s), `--agent.load-run` de `h`
(modelo 5997) y de `j` (modelo 7496) y `--agent.run-name marcha_nueva_j` y `marcha_nueva_k`. Las perillas y sus valores por defecto están en `env_cfgs.py`. Las
carpetas de `g`, `h`, `j` y `k` están en `training/logs/rsl_rl/danny_walk/` (solo en la computadora de entrenamiento); la política con mejores velocidades es `k`, modelo 8995, y la candidata sin cruce es `p`, modelo 14992.

## Resultados

A 7,4 V, 256 robots, 20 s, etapa 3 y sin empujones. Velocidad lograda; entre paréntesis, si cumple.

| Movimiento (orden) | `h` | `k` |
|---|---|---|
| Adelante (0,117 m/s) | 0,111 (sí) | 0,107 (sí) |
| Atrás (0,078 m/s) | 0,073 (sí) | 0,075 (sí) |
| Lateral izquierda y derecha (0,03 m/s) | 0,013 y 0,012 (no) | 0,008 y 0,011 (no) |
| Giro izquierda y derecha (0,5 rad/s) | 0,466 y −0,474 (sí) | 0,415 y −0,411 (no, 83 %) |
| Quieto | sí | sí |

A 6 V ningún movimiento cumple salvo quieto: `h` adelante 0,104 y atrás 0,061 (3 % de caídas); `k` adelante 0,101 y atrás 0,066, sin caídas.

Par de las piernas, p99 del peor: pasa en todos los movimientos de `h` y `k`, a las dos tensiones (`k`: de 0,48 a 0,54 a 7,4 V y de 0,50 a 0,57 a 6 V). **Pero el máximo
puntual del tobillo pitch o de la rodilla llega a 1,00, es decir, toca el bloqueo, en adelante y atrás.**

Aguante con empujones, fracción sin caer:

| | `h` 7,4 V | `h` 6 V | `k` 7,4 V | `k` 6 V |
|---|---|---|---|---|
| 300 s, 0,12 m/s, peor movimiento | 0,938 | 0,789 | 1,000 | 0,961 |
| 60 s, 0,20 m/s, peor movimiento | 0,750 | 0,609 | 0,953 | 0,781 |

Con 0,12 m/s, `k` cumple los cuatro movimientos medidos (adelante, atrás, giro izquierda, quieto) a las dos tensiones. Con 0,20 m/s cumple todos a 7,4 V, y a 6 V
falla adelante, atrás y por poco quieto.

### `p` y `r`, las candidatas sin cruce (21 dic 2026)

Cruce de pies 0 % en los cinco movimientos, sin caídas sin empujones. Velocidad lograda (entre paréntesis, porcentaje de la orden; ninguna llega al 90 %):

| Movimiento (orden) | `k` 7,4 V | `p` 7,4 V | `p` 6 V |
|---|---|---|---|
| Adelante (0,117 m/s) | 0,107 (92 %) | 0,104 (89 %) | 0,0995 (85 %) |
| Atrás (0,078 m/s) | 0,075 (96 %) | 0,0668 (86 %) | 0,0613 (79 %) |
| Lateral izquierda y derecha (0,03 m/s) | 0,008 y 0,011 | 0,0104 y 0,0126 | 0,0081 y 0,0095 |
| Giro izquierda y derecha (0,5 rad/s) | 0,415 y −0,411 | 0,38 y −0,40 | 0,343 y −0,374 |

Par de las piernas, p99 del peor (límite 0,66 a 7,4 V y 0,90 a 6 V): **cumple** en los cuatro movimientos, de 0,48 a 0,56 a 7,4 V y de 0,55 a 0,63 a 6 V; el máximo puntual vuelve a tocar 1,00 en adelante, atrás y giro.

Aguante con empujones, fracción sin caer, por movimiento (criterio 95 %):

| | `p` 7,4 V | `p` 6 V | `k` 7,4 V | `k` 6 V |
|---|---|---|---|---|
| 300 s, 0,12 m/s: adelante / atrás / giro / quieto | 1,000 / **0,938** / 1,000 / **0,906** | 0,984 / **0,914** / 0,992 / **0,797** | todo 1,000 | 0,969 / 0,961 / 1,000 / 1,000 |
| 60 s, 0,20 m/s: adelante / atrás / lateral / giro / quieto | 0,992 / **0,812** / 1,000 / 1,000 / **0,711** | **0,852** / **0,789** / 0,969 / 0,992 / **0,641** | todo ≥ 0,953 | 0,781 / 0,859 / 0,984 / 0,969 / 0,945 |

### `r` (`training/policies/marcha_nueva_r_model_16991.pt`)

Igual que `p` pero entrenada con empujones de 0,25 m/s. A 7,4 V, 0 % de pies cruzados (0,01 % hacia atrás), sin caídas sin empujones: adelante 0,1064 m/s (91 %, **cumple**), atrás 0,064 (82 %), lateral 0,0069 y 0,0136 (23 % y 45 %), giro 0,416 y −0,414 rad/s (83 %), quieto cumple. Par p99 a 7,4 V: adelante 0,57, atrás 0,61, lateral 0,52, giro 0,48 (límite 0,66, cumple), con máximos de 1,00 y 1,03 en la rodilla y 0,72 en el hip roll. Aguante a 7,4 V, fracción sin caer: 300 s con 0,12 m/s, adelante 1,000, atrás 1,000, giro 1,000, quieto 0,953 (**los cuatro cumplen**; `p`: 1,000, 0,938, 1,000, 0,906); 60 s con 0,20 m/s, adelante 0,984, atrás 0,969, lateral 0,992, giro 1,000 (cumplen) y quieto 0,797 (no cumple; `p`: 0,992, 0,812, 1,000, 1,000, 0,711). **No medido en `r`:** 6 V, movimientos y aguante, y aguante con otra semilla. Es el mejor modelo sin cruce: aguanta como `k` salvo quieto con empujones de 0,20 m/s, pero atrás, lateral y giro siguen por debajo del 90 %. Resultados en `results/training_*marcha_nueva_r*`.

### `s` (`training/policies/marcha_nueva_s_model_18990.pt`)

`r` con 2 000 its más. 0 % de pies cruzados (0,03 % hacia atrás) y sin caídas sin empujones. Velocidad lograda, entre paréntesis el porcentaje de la orden:

| Movimiento (orden) | `r` 7,4 V | `s` 7,4 V | `s` 6 V |
|---|---|---|---|
| Adelante (0,117 m/s) | 0,1064 (91 %) | 0,1094 (94 %, **cumple**) | 0,1025 (88 %) |
| Atrás (0,078 m/s) | 0,064 (82 %) | 0,0661 (85 %) | 0,0604 (77 %) |
| Lateral izquierda y derecha (0,03 m/s) | 0,0069 y 0,0136 | 0,0122 y 0,0144 (41 % y 48 %) | 0,0078 y 0,0115 |
| Giro izquierda y derecha (0,5 rad/s) | 0,416 y −0,414 | 0,4365 y −0,4297 (87 % y 86 %) | 0,387 y −0,393 |

Par de las piernas, p99 del peor: a 7,4 V adelante 0,58, atrás 0,63, lateral 0,49, giro 0,45 (límite 0,66, **cumple**); a 6 V 0,59, 0,72, 0,57, 0,54 (límite 0,90, **cumple**). Los máximos puntuales llegan a 1,03 en rodilla o cadera pitch en adelante y atrás a 7,4 V, y a 1,00 a 6 V.

Aguante con empujones, fracción sin caer (criterio 95 %):

| | `s` 7,4 V | `s` 6 V | `r` 7,4 V |
|---|---|---|---|
| 300 s, 0,12 m/s: adelante / atrás / giro / quieto | 1,000 / 1,000 / 1,000 / 0,953 (**cumple**) | 0,977 / 0,961 / 0,992 / 0,984 (**cumple**) | 1,000 / 1,000 / 1,000 / 0,953 |
| 60 s, 0,20 m/s: adelante / atrás / lateral / giro / quieto | 0,984 / 0,992 / 1,000 / 1,000 / **0,891** | **0,875** / **0,914** / 1,000 / 1,000 / **0,867** | 0,984 / 0,969 / 0,992 / 1,000 / 0,797 |

**Conclusión sobre `s`:** es la mejor sin cruzar los pies. Cumple adelante a 7,4 V, quieto, el par a las dos tensiones y los 300 s con empujones de 0,12 m/s a las dos tensiones (mejor que `k` a 6 V en quieto). **No cumple M1:** atrás (85 % a 7,4 V, 77 % a 6 V), giro (86–87 %) y lateral (41–48 %) quedan por debajo del 90 %, y a 6 V adelante queda al 88 %. Con empujones de 0,20 m/s falla quieto a las dos tensiones y, a 6 V, adelante y atrás; ese valor es de la etapa 3, no un requisito de M1. Resultados en `results/training_*marcha_nueva_s*`. Sin medir: otra semilla, las tibias (si el cruce de `k` fuera posible, `k` seguiría siendo mejor en atrás y 6 V) y el robot real.

**Conclusión sobre `p`:** no cruza los pies, cumple el par y quieto, y aguanta adelante y giro, pero **no cumple M1 en velocidad (todo por debajo del 90 %, lateral al 35–42 %) y recupera peor los empujones que `k`**, sobre todo hacia atrás y parado. Mi hipótesis, sin probar, es que sin poder cruzar los pies el recurso de equilibrio más eficaz de `k` desaparece. Cuánto de la ventaja de `k` es real y cuánto viene de cruzar los pies no se puede saber sin comprobar si el cruce es posible en el robot (tibias, no solo suelas). Los logs de aguante de `p` traen muchos avisos `narrowphase overflow` (desbordamiento de contactos del motor de física, `nconmax`); **no he analizado si afectan a los resultados**.

### `relevo`, `relevo2` y `relevo3`: arreglo del relevo desde levantarse (24 dic 2026)

La marcha `y` se caía el 6–27 % de las veces al recibir el relevo de `levantarse_b` (la propia política de levantarse aguanta de pie sola el 100 %, ver [getup-training.md](getup-training.md)). Arreglo: se guardan 2 047 estados finales reales de `levantarse_b` (articulaciones, velocidades de articulación, altura de la raíz y orientación sin guiñada, a 6, 6,6, 7,4 y 8,4 V; `training/policies/estados_finales_levantarse_b.pt`) y la marcha se entrena con una fracción de los reinicios en esos estados. No se guardan la acción previa ni la velocidad de la raíz: el estado de partida es una aproximación del real.

| | Relevo con `levantarse_b`: se levantan / no caen | Adelante 7,4 V / 6 V (m/s) | Atrás 7,4 V | Par p99 máx. de piernas, 7,4 V (límite 0,66) | 6 V (límite 0,90) |
|---|---|---|---|---|---|
| `y` | 82–94 % sin caer según tensión (ver getup-training.md) | 0,1101 / 0,1034 | 0,0568 | 0,631 | 0,704 |
| `relevo` | 99,2–100 % / **95,7–99,2 %** | 0,1112 / 0,1069 | 0,0634 | **0,708 (atrás, no cumple)**; adelante 0,624, lateral 0,567, giro 0,547 | 0,729 |
| `relevo2` | 100 % / 99,2–100 % | **0,0875 / 0,080 (no cumple)** | 0,0609 | 0,642 (cumple) | 0,674 |
| `relevo3` | 6,0 V: 95,7–96,5 % | 0,0845 / 0,0767 | 0,0546 | 0,714 | 0,715 |

`relevo` (resultados en `results/training_*_marcha_nueva_relevo_*`): sin caídas sin empujones en todos los movimientos; lateral 0,003 y 0,0008 m/s y giro 0,15 y −0,12 rad/s a 7,4 V (como `y`, aceptados bajos); piernas: 0 % de pasos atravesadas más de 5 mm, 0,25 % algo atravesadas en adelante. Aguante de 300 s con empujones de 0,12 m/s a **7,4 V: cumple** (adelante 100 %, atrás 96,1 %, giro 100 %, quieto 98,4 %; `y`: 100/95,3/100/97,7). A **6 V no cumple y es peor que `y`** (adelante 98,4 %, atrás 87,5 %, giro 99,2 %, quieto 89,8 %; `y`: 98,4/92,2/99,2/94,5). Pierde el par en rodilla derecha yendo atrás (0,708, límite 0,66). Sin probar el aguante a 6 V ni el de 60 s con 0,20 m/s. Todo en simulación.

**Decisión (24 dic 2026, mía, sin esperar al usuario):** se da `relevo` como candidata del relevo porque es la que mejor combina las dos cosas, y se documenta que **pierde el límite de par en atrás a 7,4 V** y el aguante a 6 V. `relevo2` cumple el par y el relevo pero camina a 75 % de la velocidad pedida adelante; `relevo3` muestra que el peso de par no da una curva suave (ruido entre corridas). No se ha buscado más: queda por probar otra semilla de `relevo` o más iteraciones con peso 40–55, y la acción previa en el estado de partida. Hay que confirmarlo con Daniel.

## Lo que falla o no se sabe

0. **Causa de la lateral, confirmada en `marcha_lateral_a` (27 dic 2026).** El premio comparaba con la orden la velocidad instantánea del cuerpo, que al andar se balancea de lado
   0,018–0,030 m/s (`marcha_postura_a` en la it 2600, 64 robots, 7,4 V). Con ese balanceo y orden a la izquierda, avanzar a 0,03 m/s de media en vez de quedarse en el sitio subía
   el premio solo de 0,49 a 0,59 (a la derecha, de 0,39 a 0,76); con la velocidad media de un ciclo de paso (0,6 s) subiría de 0,37 a 0,99. Se prueba en `marcha_lateral_a`
   con `DANNY_TRACK_WINDOW_S=0.6` (`mdp.track_mean_linear_velocity`). Además los pies van a 43 mm entre centros, contra 56 de pie.
   **Resultado a mitad** (its 3850 y 3900, 128 robots, 10 s, 7,4 V): lateral 0,0238 y 0,0277 m/s, diez veces más, y atrás 0,0789; pero el balanceo lateral sube de 0,018–0,030 a
   0,067 m/s y yendo adelante se cae el 8,6 %. **El giro se frena por otra causa:** su premio también castiga el cabeceo y el balanceo del tronco (0,13–0,21 rad/s), que lo recortan
   al andar. De `marcha_lateral_b` a `marcha_lateral_d` cambian las dos cosas: una parte del balanceo al cuadrado cuenta como error (`DANNY_TRACK_SWAY_FACTOR`, 0,1 y luego 0,03) y el giro se mide con la media
   (`DANNY_TRACK_MEAN_YAW=1`, `mdp.track_mean_yaw_rate`).
   **Fallo corregido:** al hacer chocar la cadera con el tobillo (26 dic), `leg_leg_penetration` dejó de reconocer casi toda la pierna; `marcha_postura_a` entrenó sin
   esa penalización, aunque con el choque físico activo.
1. **La marcha lateral se queda en 0,008 a 0,014 m/s (27 a 45 % de la orden).** Descartados como causa: las rodillas estiradas (`h` las dobla y sigue igual), el rango de
   cadera roll, el par, la desviación de la recompensa (`i`, 0,03) y los topes. Sin explicar del todo, pero hay un hallazgo nuevo (21 dic 2026,
   `scripts/diagnose_lateral_gait.py`, `results/training_lateral_diagnosis_k*.json`): **con `k` los pies se cruzan en todos los movimientos.** De pie la
   separación lateral entre los centros de las suelas es 0,0616 m; andando, su media es −0,008 m (lateral, adelante, giro) y −0,018 m (atrás), con mínimos
   de −0,017 a −0,025 m, y está por debajo de 2 mm el 95 a 100 % del tiempo. Es decir, el pie izquierdo pasa a la derecha del derecho. En la simulación eso no
   frena nada: las cajas de choque no chocan entre sí (`conaffinity=0`), el modelo no tiene `<pair>`, y `mdp.feet_lateral_clearance` y `mdp.link_pair_contacts`
   existen pero **no están conectadas** en `env_cfgs.py`. En el robot real las piernas chocarían, así que **la marcha de `h` y `k` probablemente no es
   realizable tal cual**, y las cifras de velocidad (también las de adelante) pueden estar infladas. Además, en la lateral la cadera roll está a menos del 5 %
   de su tope blando el 63 % del tiempo (derecha, a la izquierda) y el 42 % (izquierda, a la derecha).
   **Comprobado el 22 dic 2026 con las cajas de choque de las dos piernas** (`scripts/measure_leg_interference.py`, `results/training_leg_interference_{k,s,p}.json`;
   criterio fijado antes: una política es realizable si las cajas de las dos piernas se atraviesan más de 5 mm en menos del 1 % de los pasos; 32 robots, 6 s tras 2 s de arranque, 7,4 V, sin empujones):
   `k` **no es realizable**: las piernas se atraviesan más de 10 mm el 100 % de los pasos en los cinco movimientos, hasta 28 mm (rodilla con rodilla: sus centros quedan a 0,024 m con servos de 0,023 m de ancho, y pie con pie). Queda descartada.
   `s` (sin cruce): atraviesa más de 5 mm el 0,1 % de los pasos en adelante y en giro (cumple), pero **no en atrás (11,6 %), lateral izquierda (3,9 %) ni lateral derecha (32,5 %)**, siempre suela con suela (hasta 23 mm atrás).
   `p`: adelante 0,6 % y atrás 0 % (cumplen), lateral 8,3 % y 20,1 %, giro 13,5 % (no cumplen). Es decir, **ninguna política sin cruce es del todo realizable**: prohibir el cruce de centros no impide que las suelas se rocen o se monten.
   Limitación: las cajas de la planta (0,068 × 0,036 m) son una envolvente conservadora y no se han comparado con la suela impresa real; la cifra real de roce puede ser menor.
   **Intentos de prohibir el cruce** (`DANNY_FEET_CLEARANCE_WEIGHT`, desde `k`, etapa 3, 7,4 V, 21 dic 2026; criterio fijado antes: pies cruzados menos del 5 % del tiempo
   en todos los movimientos, más los criterios de velocidad de M1): `l2` (peso 2, 1024 robots, `results/training_lateral_diagnosis_l2.json`) no cruza los pies (0 %), pero **no camina**:
   0,0004 m/s en todos los movimientos, solo cumple quieto. `m` (peso 0,2, 2048 robots, 2000 its, `results/training_lateral_diagnosis_m.json` y los de `n` a `s`, reconstruidos desde sus logs: los scripts de `n` a `s` guardaban todos con `--name m` y se pisaban, `training_movements_marcha_nueva_m_final_7.4V.json`):
   cruce 0 % en los cinco movimientos, sin caídas, y camina: adelante 0,1025 m/s (88 %, no cumple por poco), atrás 0,0639 (82 %), lateral 0,0115 y 0,0097 (igual que `k`: **el techo de
   la lateral no era el cruce**), giro 0,39 y −0,30 rad/s (78 % y 60 %). Las suelas se solapan de lado (sin cruzarse) entre el 1 % y el 17 % del tiempo (atrás). `n` (continuación de `m`, 2000 its más, 4096 robots, `results/training_movements_marcha_nueva_n_final_7.4V.json`): casi igual, cruce 0 %, sin caídas, adelante 0,1036 m/s (89 %), atrás 0,0634 (81 %), lateral 0,0109 y 0,0095, giro 0,38 y −0,40 rad/s (77 % y 80 %): se estanca. `o` (desde `n`, altura objetivo del pie 0,02 m en vez de 0,01, la suela sube hasta 0,012 m): cruce 0 %, sin caídas, **no mejora**: adelante 0,1013 m/s, atrás 0,0587, lateral 0,0082 y 0,0102, giro 0,39 y −0,43 rad/s; queda descartado que el paso corto limite la velocidad. `p` (desde `n`, desviación de la recompensa de velocidad lineal 0,03 en vez de 0,05; `training/policies/marcha_nueva_p_model_14992.pt`): cruce 0 %, sin caídas, mejora poco: adelante 0,104 m/s (89 %), atrás 0,0668 (86 %), lateral 0,0104 y 0,0126, giro 0,38 y −0,40 rad/s; es el mejor modelo sin cruce hasta ahora y sigue sin cumplir M1 (todos por debajo del 90 %, lateral 35–42 %). Las suelas se solapan de lado (sin cruzarse) entre el 7 % y el 15 % del tiempo. `q` (continúa `p`, desviación 0,02, 2000 its más): cruce 0 %, sin caídas, igual que `p`: adelante 0,1024 m/s, atrás 0,0686, lateral 0,0078 y 0,0104, giro 0,44 y −0,41 rad/s. **Se deja de variar:** `n`, `o`, `p` y `q` se quedan en el mismo techo (adelante 88–89 %, lateral 0,01 m/s). Se toma `p` como candidato sin cruce y se le miden 6 V, par y aguante con empujones (`results/training_*marcha_nueva_p*`, tabla de arriba).
2. **Tobillo pitch en el tope:** al caminar hacia delante pasa del 41 % (`h`) al 45 % (`k`) del tiempo pegado a su tope blando (hasta −1,057 rad, el blando es −0,947). Es el
   rango del CAD; no lo he tocado. Habría que preguntarle al dueño o a Daniel.
3. **La política manda objetivos muy fuera de rango.** La acción no se recorta (`clip_actions` es `None`) y su p99 llega a 4,4 en rodilla y tobillo (con escala 0,3, un objetivo a
   más de 1 rad de la pose por defecto), así que el servo trabaja empujando al par máximo. El modelo BAM lo reproduce; **el servo físico no se ha probado así**. El campo
   `tiempo_accion_saturada` de `diagnose_joint_limits.py` mide |acción| > 0,95 y no es una saturación: solo dice que la acción es mayor que 1.
4. **Giros de `k` al 83 % a 7,4 V, y velocidad por debajo del 90 % a 6 V.** Es el precio de las etapas 2 y 3.
5. **Sin medir:** la marcha lateral con empujones a 300 s, los 5 minutos de la política en el robot real, el periodo del reloj de marcha (0,6 s, estimado) y la escala de acción (0,3)
   para este robot, y el paso a ONNX (hecho solo para `y`, ver «Entrega de cada etapa»).
6. **Sin repetir con otra semilla:** las diferencias de unos pocos puntos entre `h`, `i`, `j` y `k` en velocidad no son concluyentes.

## Entrenar la marcha vigente

Los valores adoptados son los que trae el código. `marcha_brazos_b` se entrenó desde `marcha_brazos_a` con esto (desde `training/`; 1 500 its con 2 048 robots, una hora y unos 3,3 GB de tarjeta). `marcha_brazos_a`, igual pero sin `DANNY_VIN_MAX`:

```
export PYTHONUTF8=1 DANNY_MIRROR_LOSS=1 DANNY_ENTROPY_COEF=0.002 DANNY_PUSH_M_S=0.27 DANNY_PUSH_LATERAL_M_S=0.36 DANNY_PUSH_INTERVAL_S=1.5
export DANNY_GETUP_END_STATES=policies/estados_finales_levantarse_g.pt DANNY_GETUP_END_FRACTION=0.3 DANNY_COMMAND_GAIN=1,1,1 DANNY_VIN_MAX=7.0
```

La corrección de la orden se pone después de entrenar: si está puesta al entrenar, la política aprende a deshacerla (`marcha_ciclo_d`).

## Entrega de cada etapa (igual que en la v1)

Cada política que se da por candidata de una etapa se entrega con lo mismo que en la v1: punto de control en `training/policies/`, ONNX verificado, vídeos, medidas en `results/` y esta documentación. Comandos desde `training/`:

```
.venv/Scripts/python.exe scripts/export_policy_onnx.py --checkpoint policies/<modelo>.pt --output ../policies/<nombre>.onnx
.venv/Scripts/python.exe scripts/verify_policy_onnx.py --checkpoint policies/<modelo>.pt --onnx ../policies/<nombre>.onnx --name <nombre>
.venv/Scripts/python.exe scripts/record_walk_video.py --checkpoint policies/<modelo>.pt --name <nombre> --vin 7.4
```

- **`marcha_brazos_b` (28 dic 2026), la vigente:** `policies/marcha_brazos_b.onnx` (62 observaciones, 17 acciones), error máximo frente a PyTorch 1,7e-6 (`results/training_onnx_marcha_brazos_b.json`); cinco vídeos de 8 s a 7,4 V y el de la secuencia, mirados por fotogramas.
- **`marcha_ciclo_c` (28 dic 2026):** `policies/marcha_ciclo_c.onnx` (62 observaciones, 17 acciones), error máximo frente a PyTorch 5,7e-6 (`results/training_onnx_marcha_ciclo_c.json`); cinco vídeos de 8 s a 7,4 V, mirados por fotogramas (cuatro de los cinco).
- `marcha_nueva_y` (24 dic 2026): `policies/marcha_nueva_y.onnx` (62 observaciones, 17 acciones; el ONNX saca la acción cruda y hay que multiplicarla por la escala 0,3), error máximo frente a PyTorch 5,7e-6 (`results/training_onnx_marcha_nueva_y.json`, cumple 1e-4); vídeos de 8 s a 7,4 V, sin empujones, en `results/videos/marcha_nueva_y_{adelante,atras,lateral_izquierda,giro_izquierda,quieto}.mp4` (0,07 a 0,17 MB cada uno). No se ha mirado el vídeo entero, solo un fotograma de `adelante` (el robot se ve de pie y en marcha). La política `y` no es la candidata final: lateral y giro no cumplen M1.
- **`marcha_nueva_relevo`, ONNX rehecho el 26 dic** desde `training/policies/marcha_nueva_relevo_postura.pt`, la misma política convertida a la postura de pie corregida (error 5.2e-06). Ángulo = postura de pie + 0,3 × acción. Los demás ONNX de marcha siguen siendo relativos a cero.
- `marcha_nueva_relevo` (24 dic 2026): `policies/marcha_nueva_relevo.onnx` (62 observaciones, 17 acciones; sale la acción cruda, multiplicar por 0,3), error máximo frente a PyTorch 4,3e-6 (`results/training_onnx_marcha_nueva_relevo.json`); vídeos de 8 s a 7,4 V en `results/videos/marcha_nueva_relevo_{adelante,atras,lateral_izquierda,giro_izquierda,quieto}.mp4`, sin mirar el vídeo entero. Comandos con las mismas variables `DANNY_*` que `y` más `DANNY_GETUP_END_STATES=D:/.../training/policies/estados_finales_levantarse_b.pt DANNY_GETUP_END_FRACTION=0.5` al entrenar (script `D:\Claude\marcha_nueva_r.sh`, fuera del repo).
- Los scripts son los de la v1 portados, con las órdenes de M1 en el vídeo (0,117; −0,078; 0,03 m/s; 0,5 rad/s). Falta portar los de las demás etapas (agacharse, levantarse, sentarse, gestos) cuando se entrenen (pasos 7.3 y 7.4).

## Qué sigue

- **28 dic 2026: `marcha_brazos_b` es la candidata y sustituye a `marcha_ciclo_c`.** Cumple todo en simulación. Falta dar más margen al par de la rodilla y probarla en el robot real.
- **Decisión del 23 dic 2026 (del usuario): se aceptan la lateral (0,002 m/s) y el giro (0,19 rad/s) bajos, no se rediseña la marcha por ahora y se sigue con levantarse (M2).** La candidata de M1 es `y` (sin caídas, 0 % de piernas atravesadas, ONNX y vídeos hechos); `z` y `z2` (cajas más pequeñas) no mejoran. Queda por confirmar con Daniel (dueño del diseño) que M1 se quede sin lateral ni giro, y la opción de ensanchar el robot o rediseñar la marcha sigue abierta. Medidas de `y` hechas (ver su fila): a 6 V pierde aguante y velocidad.
- Hecho (22 dic; con choque entrenado en `x` e `y`, 23 dic, la lateral y el giro quedan en 0,002 m/s y 0,19–0,26 rad/s, ver sus filas): el cruce de `h` y `k` es imposible en el robot (las piernas se atraviesan hasta 28 mm), así que `k` queda descartada. La candidata es `s`, pero sus cajas de planta se atraviesan más de 5 mm en atrás, lateral izquierda y derecha (3,9–32,5 % de los pasos). Para que sea realizable hay que entrenar con el choque entre piernas incluido (conectar `mdp.link_pair_contacts` con `<pair>` en el modelo, o activar el choque entre las cajas de las dos piernas) y volver a medir; decisión pendiente de aprobar el cambio de recompensa/modelo con el dueño.
- Probar `p` (o `k`) en el robot real, con el robot sujeto, cuando las piernas estén montadas (fase 6). Antes, exportar a ONNX.
- Entrenar M2 (levantarse) y M3 a M5 desde el mismo código (pasos 7.3 y 7.4).
