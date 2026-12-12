# Controlador reactivo para un robot de rescate

Trabajo final de la asignatura de **Robótica** (Universidad Carlos III de Madrid, curso 2026/2027).

Controlador en C++ para un robot **Pioneer II** en **Webots 2020b**. El robot cruza un escenario de 10 × 20 m que no conoce, busca a dos personas (cilindros verdes) al pasar la última línea, las rescata dando una vuelta completa junto a cada una y vuelve a la línea de salida, sin chocar y en menos de 4 minutos.

## Cómo funciona

- **Localización:** odometría con los encoders y la brújula, corregida con un GPS de 3 m de resolución.
- **Navegación reactiva:** sin mapa. Va recto hacia la meta y rodea los obstáculos siguiendo su borde (Bug 2) con un control PD.
- **Cámara:** detecta a las personas por su color verde y mide a qué distancia están los obstáculos para ir más rápido cuando el camino está libre.
- **Vuelta por migas de pan:** en la ida guarda su posición cada 0,5 m y en la vuelta recorre ese camino al revés.
- **Máquina de estados en dos niveles:** fases (ida, búsqueda, vuelta, fin) y estados (`ORIENT`, `GO_TO_GOAL`, `FOLLOW_BORDER`, `ESCAPE`, `SCAN`, `APPROACH_VICTIM`, `RESCUE_SPIN`, `FOLLOW_PATH`, `FINISHED`).

La explicación completa está en la [memoria](docs/memoria.pdf).

## Resultados

Tiempo de la misión completa en los diez mundos de prueba, con las dos personas rescatadas:

| Mundo | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 | 9 | 10 | Media |
|---|---|---|---|---|---|---|---|---|---|---|---|
| Tiempo (s) | 134 | 239 | 217 | 127 | 207 | 313 | 186 | 144 | 268 | 199 | **203** |

## Estructura

```
controllers/proyecto_final/   Código del controlador (MyRobot.h, MyRobot.cpp, proyecto_final.cpp, Makefile)
protos/                       Pioneer2 con la lookupTable de los sensores modificada
worlds/                       Los diez escenarios de prueba (submódulo privado)
docs/                         Memoria y presentación
```

## Cómo ejecutarlo

Los mundos de prueba están en un submódulo privado. Si tienes acceso, clona el repositorio con:

```
git clone --recurse-submodules https://github.com/rafatorresolmedo/robot-rescate-webots.git
```

Sin acceso, la carpeta `worlds/` aparece vacía, pero el código y los protos se pueden ver igual.

1. Abre cualquier mundo de `worlds/` con Webots 2020b.
2. El robot usa el controlador `proyecto_final`. Si no está compilado, ábrelo en el editor de Webots y pulsa *Build*, o ejecuta `make` en `controllers/proyecto_final/`.
3. Al rescatar a cada persona escribe `VICTIMA N ENCONTRADA EN X.XX MINUTOS` y, al cruzar la salida, el tiempo total.

## Autores

- Rafael Torres Olmedo
- Jorge Aguiar Blanco
