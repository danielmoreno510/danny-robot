# Robot Danny

Humanoide pequeño y autónomo, impreso en 3D: unos 30 cm, 0,8 kg de objetivo y 17 servos HD-1910 sin engranajes. Camina en todas
direcciones, se levanta solo, señala con los brazos, reconoce objetos y caras con una cámara en la cabeza y habla con una IA
local o por internet. Aprende a moverse en simulación (MuJoCo y
mjlab), como el Microduck y el XGO-Duck, de los que toma el servo y el método, no la forma.

**Estado:** arquitectura aprobada el 6 de diciembre de 2026, servos colocados sin choques, y las piezas de la pierna, el tronco y el brazo dibujadas y comprobadas con el recorrido de sus cables, y el modelo de MuJoCo sacado del CAD, en el que se comprobó que puede levantarse, agacharse, dar una patada, señalar y mirar. Es montable en el CAD, con su guía; falta la cabeza. Empieza por
[PROJECT_HANDOFF.md](PROJECT_HANDOFF.md).

## Plan

1. Investigación: referencias y servo medido.
2. Definición: requisitos.
3. Diseño: arquitectura.
4. CAD (actual).
5. Simulación en MuJoCo.
6. Imprimir y montar las piernas y el tronco.
7. Aprendizaje por refuerzo en mjlab, en paralelo con el montaje.
8. Terminar el montaje y probar.

Detalle en [ROADMAP.md](ROADMAP.md).

## Puesta en marcha

```bash
python3.12 -m venv .venv
```

```bash
.venv/bin/pip install -r requirements.txt
```
