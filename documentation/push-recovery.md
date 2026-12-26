# Recuperar un empujón (M3)

No es una política aparte: lo hace la marcha, que se entrena con empujones. `training/scripts/measure_push_recovery.py` da a cada robot un solo empujón a los
2 s, de pie o andando: cambia de golpe la velocidad del cuerpo entero en impulso / masa, en cuatro direcciones y con varios impulsos.

## Criterio (fijado el 26 dic 2026, antes de medir)

A 6 y 7,4 V, de pie y andando a 0,117 m/s, al menos el **95 % de los robots** no cae en los 4 s siguientes a un empujón de **0,32 N·s en cualquiera de las cuatro
direcciones**, con la aleatorización completa y el choque completo del cuerpo. Es el mayor impulso que aguanta de pie sin realimentación en alguna dirección
([robot-model.md](robot-model.md): 0,22 adelante, 0,11 atrás y 0,32 de lado), así que exige a la política aguantar en todas lo que sin ella solo aguanta de lado.
El requisito M3 no da cifra: esta la pongo yo. No es idéntico a aquella prueba, que empujaba el tronco durante 0,1 s.

## Resultado de `marcha_nueva_relevo` (26 dic 2026): no cumple

Fracción de robots que no cae, 128 por caso (`results/training_push_recovery_marcha_nueva_relevo_{quieto,andando}_{6.0,7.4}V.json`). Con 0,11 N·s se recupera el
99 % o más en todos los casos.

| Caso | Impulso | Adelante | Izquierda | Atrás | Derecha |
|---|---|---|---|---|---|
| De pie, 7,4 V | 0,22 | 100 % | 100 % | **70 %** | 98 % |
| De pie, 7,4 V | 0,32 | 100 % | 99 % | **27 %** | **72 %** |
| De pie, 6 V | 0,22 | 100 % | 100 % | **82 %** | 98 % |
| De pie, 6 V | 0,32 | 99 % | 97 % | **38 %** | **68 %** |
| Andando, 7,4 V | 0,22 | 98 % | 100 % | 100 % | **91 %** |
| Andando, 7,4 V | 0,32 | **88 %** | **80 %** | **94 %** | **30 %** |
| Andando, 6 V | 0,22 | 95 % | 100 % | 100 % | **81 %** |
| Andando, 6 V | 0,32 | **41 %** | **66 %** | 100 % | **23 %** |

- **Causa probable:** el robot pesa 0,811 kg en el modelo, así que 0,32 N·s son 0,39 m/s de golpe, y la marcha se entrenó con empujones de ±0,25 m/s por eje.
- **Puntos débiles:** hacia atrás de pie, y hacia la derecha en los dos casos. La diferencia entre izquierda y derecha es de la política, no del robot.
- **Siguiente:** al repetir la marcha para el relevo, entrenarla con empujones mayores (`DANNY_PUSH_M_S`). Que eso lo arregle está por comprobar.
