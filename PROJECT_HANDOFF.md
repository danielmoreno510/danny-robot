# Relevo del proyecto

Punto de entrada para seguir el proyecto desde otro chat u otra computadora. Solo el estado actual y lo siguiente.

**Fecha:** 6 de diciembre de 2026. **Etapa:** 2, diseño en Fusion, sin empezar.

## Qué es

Un humanoide pequeño: unos 29 cm, 0,8 kg de objetivo (0,9 como mucho) y 17 servos HD-1910 sin engranajes (6 por pierna, 2 por brazo y 1 de cuello
con la cámara). Hace lo que hace el Microduck de Pollen: caminar en todas direcciones, levantarse solo, sentarse, agacharse, dar una
patada y recuperar empujones. Además señala con los brazos, reconoce objetos y caras con la cámara y habla con una IA local o por internet.

## Cómo se trabaja

1. Diseño en Fusion, por scripts.
2. Modelo en MuJoCo, sacado del CAD.
3. El amigo del dueño entrena con aprendizaje por refuerzo en su computadora mientras el dueño imprime y monta.
4. Se afina con las medidas del robot montado.

## Qué hay

| Qué | Dónde |
|---|---|
| Requisitos y criterios | [documentation/requirements.md](documentation/requirements.md) |
| Plan y estado | [ROADMAP.md](ROADMAP.md) |
| Pautas de diseño | [documentation/design-guidelines.md](documentation/design-guidelines.md) |
| Servo: curva medida, medidas físicas, banco e IDs | [documentation/servo-hd1910.md](documentation/servo-hd1910.md) |
| Material disponible | [documentation/materials.md](documentation/materials.md) |
| Preparar la computadora de entrenamiento | [documentation/training-setup.md](documentation/training-setup.md) |
| Puente con Fusion | `cad/fusion/DannyBridge` (complemento, enlazado en la carpeta de complementos de Fusion), `cad/fusion/ReportFusionState` y `analysis/run_fusion_script.py` |

## Pendiente de decisión del dueño

- Comprar los 4 servos que faltan para los 17.
- El ordenador de a bordo, con su prueba de cámara ([materials.md](documentation/materials.md)).

## Siguiente paso

Etapa 2.1: la arquitectura. Hay que fijar con números las medidas de cada eslabón, la masa de cada pieza, dónde van la electrónica y la
batería, el cableado y el presupuesto, y comprobar que M1 se sigue cumpliendo. El punto de partida es el modelo de cajas de
[requirements.md](documentation/requirements.md). El dueño aprueba la arquitectura antes de dibujar.

## Poner en marcha

```bash
python3.12 -m venv .venv
```

```bash
.venv/bin/pip install -r requirements.txt
```

Para comprobar que el modelo del servo reproduce el banco:

```bash
.venv/bin/python analysis/evaluate_servo_model.py --label A
```

Para comprobar el puente con Fusion, con Fusion abierto y el complemento activado:

```bash
.venv/bin/python analysis/run_fusion_script.py ReportFusionState
```
