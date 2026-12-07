# Robot Danny

Humanoide pequeño y autónomo, impreso en 3D: unos 30 cm, 0,8 kg de objetivo y 17 servos HD-1910 sin engranajes. Camina en todas
direcciones, se levanta solo, señala con los brazos, reconoce objetos y caras con una cámara en la cabeza y habla con una IA
local o por internet. Aprende a moverse en simulación (MuJoCo y
mjlab), como el Microduck y el XGO-Duck, de los que toma el servo y el método, no la forma.

**Estado:** arquitectura aprobada el 6 de diciembre de 2026, servos colocados sin choques, y las piezas de la pierna, el tronco y el brazo dibujadas y comprobadas, y el modelo de MuJoCo sacado del CAD, en el que se comprobó que puede levantarse, agacharse, dar una patada, señalar y mirar; sigue la cabeza en Fusion. Empieza por
[PROJECT_HANDOFF.md](PROJECT_HANDOFF.md).

## Plan

1. Requisitos.
2. Diseño en Autodesk Fusion.
3. Modelo en MuJoCo.
4. Aprendizaje por refuerzo en mjlab, en paralelo con el montaje.
5. Robot físico.

Detalle en [ROADMAP.md](ROADMAP.md).

## Puesta en marcha

```bash
python3.12 -m venv .venv
```

```bash
.venv/bin/pip install -r requirements.txt
```
