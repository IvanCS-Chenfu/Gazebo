# Comparar dos tamaños de paso físico

## Objetivo

Comparar cómo cambia una simulación sencilla al modificar solo `max_step_size`. Los dos mundos contienen la misma caja de 1 kg, la misma geometría, gravedad e inicio; uno usa un paso de 1 ms y el otro de 5 ms.

Los tiempos medidos dependen del equipo, del motor de física y de la carga del sistema. Esta práctica no es un benchmark ni pretende declarar un paso óptimo universal.

## 1. Comparar el movimiento

Desde esta carpeta, abre primero un mundo en Gazebo:

```bash
gz sim 2_caida_paso_1ms.sdf
```

Al abrir, la simulación queda pausada. Pulsa Play y observa que la caja cae y queda apoyada en el suelo; con el RTF objetivo alto, el movimiento puede completarse rápidamente. Cierra la simulación y repite con el otro archivo:

```bash
gz sim 2_caida_paso_5ms.sdf
```

Compara el movimiento y el contacto. La diferencia puede ser pequeña en este ejemplo; no cambies otros parámetros para intentar hacerla más evidente.

## 2. Comparar el coste de ejecución

Los dos mundos establecen un RTF objetivo alto (`1000`) para que Gazebo no intente acompasar la ejecución al tiempo real, sino avanzar tan rápido como pueda el equipo. Así se puede comparar el coste de cálculo. Avanzan 20 segundos simulados en la prueba de terminal. El número de iteraciones se ajusta al tamaño de paso: 20 000 iteraciones de 1 ms y 4 000 de 5 ms. `time` informa cuánto tardó cada proceso en tiempo de pared:

```bash
/usr/bin/time -p gz sim -s -r --iterations 20000 2_caida_paso_1ms.sdf
/usr/bin/time -p gz sim -s -r --iterations 4000 2_caida_paso_5ms.sdf
```

Ejecuta cada comando tres veces y anota la mediana de `real`. La duración incluye el arranque y cierre de Gazebo, así que interprétala como una medida de esta prueba, no como el tiempo puro del solver. Mantén cerradas otras simulaciones para reducir interferencias. Si `gz` no está en `PATH`, sustituye `gz` por la ruta completa al ejecutable.

## Registro

| Paso máximo | Iteraciones | Tiempo simulado previsto | `real` (tres repeticiones) | Observación de caída/contacto |
|---:|---:|---:|---|---|
| 1 ms | 20 000 | 20 s | | |
| 5 ms | 4 000 | 20 s | | |

Como referencia, en una validación con Gazebo Sim 8.15.0 y el motor DART, la mediana de tres ejecuciones headless fue 3,11 s para 1 ms y 2,38 s para 5 ms. `real` incluye el arranque y cierre del proceso; estos valores dependen del equipo y no son una medida aislada del solver.

Comprueba que ambos mundos alcanzaron la misma duración simulada prevista: el paso mayor necesita menos iteraciones para avanzar esos 20 segundos. Si la caja cae y se apoya de forma parecida en ambos casos, concluye solo que no observaste una diferencia clara en este escenario. Un caso sencillo no demuestra estabilidad para otros modelos o contactos.

## Qué debes concluir

- `max_step_size` establece el máximo intervalo entre actualizaciones de los sistemas.
- Reducirlo aumenta el número de pasos para una misma duración simulada y puede elevar el coste de cálculo.
- La calidad y estabilidad del resultado dependen del modelo, los contactos, el motor y el fenómeno estudiado. Compara resultados dentro de un caso controlado y evita convertirlos en una regla universal.
