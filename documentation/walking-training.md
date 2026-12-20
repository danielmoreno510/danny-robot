# Entrenamiento de la marcha (M1)

Estado del paso 7.2 del [ROADMAP](../ROADMAP.md), a 20 de diciembre de 2026. Todo se entrenó y se midió en simulación, en una RTX 3080 Ti con
mjlab y RSL-RL (PPO), con el modelo `model/danny.xml` y el servo con el modelo BAM. **Nada se ha probado en el robot real y M1 no está cerrado.**

## Dónde está el código

Todo en `training/`. Los puntos de control de `training/logs/` no se versionan; las dos políticas que importan, `h` (modelo 5997) y `k` (modelo 8995, la candidata), están en `training/policies/` (5 MB cada una). No hay vídeos: no se ha grabado ninguno.

| Qué | Dónde |
|---|---|
| Tarea registrada: `Mjlab-Velocity-Flat-Danny` | `src/danny_training/tasks.py` |
| Robot, actuador BAM con rozamiento aleatorizado, reloj de marcha | `robot.py`, `actuator.py`, `gait_clock.py` |
| Entorno, recompensas y aleatorización (etapas 1 a 3); las perillas son variables de entorno | `env_cfgs.py` |
| Órdenes con sesgo hacia los extremos (lateral, giro) | `commands.py` |
| Recompensas propias (exceso de par, rodilla recta) | `mdp.py` |
| Cargar una política y medirla | `evaluation.py` |
| Medidas | `scripts/measure_movements.py`, `measure_actuator_torque.py`, `diagnose_joint_limits.py`, `measure_endurance.py`, `measure_stand_zero_action.py` |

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
| `k` | `j` + 1 500 its con la etapa 3 (`DANNY_DR_STAGE=3`). **Candidata** |

Para repetir `h` (desde `g`, modelo 4498) y de ahí `j` y `k`, desde `training/` y con el `.venv`:

```bash
export PYTHONUTF8=1 DANNY_FOOT_TARGET_HEIGHT_M=0.01 DANNY_CMD_EXTREME_PROB=0.8 DANNY_LEG_TORQUE_LIMIT_NM=0.40 DANNY_LEG_TORQUE_WEIGHT=40
export DANNY_KNEE_MIN_BEND_RAD=0.5 DANNY_KNEE_STRAIGHT_WEIGHT=5 DANNY_JOINT_LIMITS_WEIGHT=5
```

```bash
DANNY_DR_STAGE=1 DANNY_PUSH_M_S=0.12 .venv/Scripts/train.exe Mjlab-Velocity-Flat-Danny --env.scene.num-envs 4096 --agent.max-iterations 1500 --agent.resume True --agent.load-run <carpeta de g> --agent.load-checkpoint model_4498.pt --agent.run-name marcha_nueva_h --agent.seed 7 --agent.logger tensorboard
```

Para `j` y `k`, el mismo comando con `DANNY_DR_STAGE=2` y `3`, sin `DANNY_PUSH_M_S` (así valen los empujones de la etapa: 0,16 y 0,20 m/s), `--agent.load-run` de `h`
(modelo 5997) y de `j` (modelo 7496) y `--agent.run-name marcha_nueva_j` y `marcha_nueva_k`. Las perillas y sus valores por defecto están en `env_cfgs.py`. Las
carpetas de `g`, `h`, `j` y `k` están en `training/logs/rsl_rl/danny_walk/` (solo en la computadora de entrenamiento); la política candidata es `k`, modelo 8995.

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

## Lo que falla o no se sabe

1. **La marcha lateral se queda en 0,008 a 0,014 m/s (27 a 45 % de la orden).** Descartados como causa: las rodillas estiradas (`h` las dobla y sigue igual), el rango de
   cadera roll, el par, la desviación de la recompensa (`i`, 0,03) y los topes. Sin explicar.
2. **Tobillo pitch en el tope:** al caminar hacia delante pasa del 41 % (`h`) al 45 % (`k`) del tiempo pegado a su tope blando (hasta −1,057 rad, el blando es −0,947). Es el
   rango del CAD; no lo he tocado. Habría que preguntarle al dueño o a Daniel.
3. **La política manda objetivos muy fuera de rango.** La acción no se recorta (`clip_actions` es `None`) y su p99 llega a 4,4 en rodilla y tobillo (con escala 0,3, un objetivo a
   más de 1 rad de la pose por defecto), así que el servo trabaja empujando al par máximo. El modelo BAM lo reproduce; **el servo físico no se ha probado así**. El campo
   `tiempo_accion_saturada` de `diagnose_joint_limits.py` mide |acción| > 0,95 y no es una saturación: solo dice que la acción es mayor que 1.
4. **Giros de `k` al 83 % a 7,4 V, y velocidad por debajo del 90 % a 6 V.** Es el precio de las etapas 2 y 3.
5. **Sin medir:** la marcha lateral con empujones a 300 s, los 5 minutos de la política en el robot real, el periodo del reloj de marcha (0,6 s, estimado) y la escala de acción (0,3)
   para este robot, y el paso a ONNX (no hecho).
6. **Sin repetir con otra semilla:** las diferencias de unos pocos puntos entre `h`, `i`, `j` y `k` en velocidad no son concluyentes.

## Qué sigue

- Decidir si M1 admite una lateral de 0,01 m/s o hay que rediseñar la orden o la marcha. Lo decide el dueño.
- Probar `k` en el robot real, con el robot sujeto, cuando las piernas estén montadas (fase 6). Antes, exportar a ONNX.
- Entrenar M2 (levantarse) y M3 a M5 desde el mismo código (pasos 7.3 y 7.4).
