# Entrenamiento: preparar la computadora

Para el amigo del dueño, que entrena el robot con aprendizaje por refuerzo en su computadora con GPU NVIDIA (RTX 3080 Ti), y para su
Claude.

**Estado:** ya hay un modelo de MuJoCo sacado del CAD, `model/danny.xml` ([robot-model.md](robot-model.md)), con la cabeza aún como
una caja. Mientras se comprueba en la fase 5 del [ROADMAP](../ROADMAP.md), se deja lista la computadora; después, esta guía se amplía con las tareas, en el orden de los [requisitos](requirements.md): caminar (M1),
levantarse (M2) y lo demás (M3 a M5). El entrenamiento va en paralelo con el montaje.

## Preparar

1. Instala [Claude Code](https://claude.com/claude-code), `git`, [uv](https://docs.astral.sh/uv/) y los controladores de NVIDIA.
2. Clona el repositorio:

```bash
git clone https://github.com/danielmoreno510/danny-robot.git
```

3. Comprueba la GPU:

```bash
nvidia-smi
```

4. Abre Claude Code en la carpeta `danny-robot` y pídele: «Lee CLAUDE.md, PROJECT_HANDOFF.md y documentation/training-setup.md, y
   prepara mjlab siguiendo la guía».

## Lo que hay que saber

- **Referencias:** [`xgoduck_rl`](https://github.com/LuwuDynamics/xgoduck_rl) (Apache 2.0) entrena un robot con este mismo servo:
  marcha, levantarse, modelo BAM y exportación ONNX. [`microduck_rl`](https://github.com/pollen-robotics/microduck_rl) trae una guía
  de recetas. Su código se puede adaptar conservando el aviso de licencia; **las piezas 3D del XGO-Duck no se copian**.
- **Versiones:** `xgoduck_rl` fija `mjlab==1.3.0`, `torch==2.9.1` y Python 3.12 por BAM. Empieza con esas y actualiza solo si hace
  falta.
- **Entorno separado:** el entrenamiento va en su propia carpeta, `training/`, con su `uv`. No toques el `.venv` del proyecto.
- **El servo:** usa `analysis/hd1910_bam_parameters.json`, el modelo medido ([servo-hd1910.md](servo-hd1910.md)), con la ganancia de
  firmware P = 32. Con otra ganancia, la política no sirve en el robot.
- **Control:** 50 Hz. En el robot, la política solo tendrá la IMU del torso y la posición y la velocidad de cada servo.
- **Batería:** 2S, de 8,4 V a unos 6 V bajo carga. Se entrena con la tensión variando en ese rango.
- **mjlab, no Isaac Lab.**
- **Simetría:** en el lado derecho, roll y yaw giran con el eje al revés, así que el mismo ángulo es el mismo movimiento en espejo y
  los rangos valen para los dos lados. Para reflejar una observación o una acción, en las articulaciones basta con intercambiar izquierda y derecha;
  el cuello cambia de signo, y la IMU se refleja aparte.
- **Levantarse:** boca arriba, el robot no se incorpora: se gira y se levanta boca abajo. `analysis/search_get_up.py` tiene
  secuencias fijas que lo hacen en el modelo ([robot-model.md](robot-model.md#levantarse-m2)); sirven de referencia o de postura de
  partida, no de política.

**La GPU no se comparte con otro programa pesado.** El 26 dic 2026 un servidor de IA local se cargó en la GPU (7,8 GB) a mitad de un entrenamiento de 4 096
robots (unos 3,5 GB): los dos se quedaron bloqueados, con la GPU al 100 % y sin avanzar ni dar error, hasta parar el entrenamiento. Si el registro deja de crecer,
mira la memoria con `nvidia-smi`, corta el entrenamiento y reanúdalo con `--agent.resume True --agent.load-run <carpeta> --agent.load-checkpoint <modelo>`. Al
reanudar levantarse con ayuda, añade `DANNY_GETUP_ASSIST_FROM_ZERO=1` para que la ayuda siga donde iba.

**Terminado cuando:** un entrenamiento corto de `xgoduck_rl` con su propio robot corre sin errores en la GPU y se ve con `play`.
Después se registra `model/danny.xml`.

## Reglas

Son las de [CLAUDE.md](../CLAUDE.md). Las más importantes:

- Responde en español.
- Fija los criterios antes de entrenar, y dilo si los cambias.
- Mide antes de cambiar. Di lo que no has comprobado, y también lo que falla.
- No modifiques CAD, requisitos ni rangos sin avisar: si un límite físico estorba, repórtalo.
- No compres nada. Commit y push, solo cuando la persona lo pida.

## Devolver el resultado

Por GitHub, en una rama `entrenamiento`, nunca en `main`, que está protegida: el trabajo entra por pull request aprobado por el
dueño. El amigo (`hgomezcoron`) está invitado como colaborador con permiso de escritura: tiene que aceptar la invitación en GitHub.

| Qué | Dónde |
|---|---|
| Código de `training/` | En la rama |
| Políticas | `policies/<tarea>_<fecha>.onnx`, con su configuración en un `.json` al lado |
| Resultados de cada criterio | `results/training_<tarea>.json` |

No subas `logs/` ni todos los puntos de control: GitHub rechaza archivos de más de 100 MB. Anota lo hecho en `PROJECT_HANDOFF.md` y
actualiza `ROADMAP.md`.

Estado del entrenamiento de la marcha (M1): [walking-training.md](walking-training.md).
