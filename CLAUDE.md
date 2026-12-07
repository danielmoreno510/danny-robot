# Robot Danny — instrucciones para Claude

Humanoide pequeño y autónomo: unos 30 cm, 17 servos HD-1910 sin engranajes. Hace lo que el Microduck, y además señala con los
brazos, reconoce objetos y caras y habla con una IA local o por internet. El usuario escribe en español: responde en español. **Empieza por
[PROJECT_HANDOFF.md](PROJECT_HANDOFF.md)**, y sigue con los [requisitos](documentation/requirements.md). El plan y el estado
están en [ROADMAP.md](ROADMAP.md): es la fuente de verdad y debe estar al día.

**El XGO-Duck y el Microduck son referencias, no plantillas.** Se toman su servo y su método, no su forma. Si algo
necesita otra pieza, se cambia: decide con números para cada articulación y componente.

**Objetivo de movimiento:** el del Microduck, sin movimientos complejos: caminar en todas direcciones, levantarse solo,
sentarse, agacharse, patada y recuperar empujones, más señalar y mirar. No busca aspecto humano. No sacrifiques física,
estabilidad ni viabilidad de motores, y no inviertas en animaciones a mano que se vayan a sustituir.

## Reglas del usuario

1. **Documentación siempre al día.** Cada cambio actualiza lo que corresponda. Sin menciones obsoletas.
2. **Decir cómo verlo.** Tras cada cambio, da el comando exacto para verlo o ejecutarlo.
3. **Quitar lo que no se usa.** Git guarda el historial.
4. **Nombres descriptivos.** Sin versiones como `_v2`. Scripts verbo + objeto. El código compartido va en
   módulos: un script de análisis nunca importa de otro.
5. **Python 3.12**, siempre con el `.venv` del proyecto.
6. **Commit y push solo cuando el usuario lo pida.**
7. **Avisar al terminar cada etapa**, con implementación, validación reproducible y documentación.
8. **Dejar el relevo escrito** en `PROJECT_HANDOFF.md`: debe poder seguirse desde otro chat u otra
   computadora.
9. **Preguntar** cuando falte información que solo tenga el usuario, y avisar de lo que se le pase.

## Cómo se trabaja

- **Fijar los criterios de aceptación antes de ejecutar**, y calcular antes si son físicamente posibles.
  Si se cambian, decirlo y documentarlo.
- **Medir antes de cambiar.** Si un arreglo no explica el fallo, no se deja.
- **Decir lo que no se ha comprobado**, y documentar también lo que falla.
- **No copiar piezas de XGO-Duck:** no tienen licencia final. Su código de entrenamiento es Apache 2.0.
- Unidades SI; ejes REP-103.
- Las cifras de la documentación salen de `results/`, nunca de memoria. Las estimaciones se marcan.
- **No compres nada sin aprobación.**
- Audita de forma independiente al cerrar cada etapa.

## Estado actual

Arquitectura aprobada el 6 de diciembre de 2026 y servos colocados sin choques ([architecture.md](documentation/architecture.md)); etapa
2.2, CAD de cada pieza en Fusion: piezas de la pierna, el tronco y el brazo hechas ([printed-parts.md](documentation/printed-parts.md)), y modelo de MuJoCo exportado, en el que M2 a M5 son posibles (etapa 3.2, [robot-model.md](documentation/robot-model.md)). El entrenamiento, etapa 4, lo hace un
amigo del dueño en su computadora mientras el dueño monta: ver `documentation/training-setup.md`. Pautas de diseño en
`documentation/design-guidelines.md`.
