# Medir el rendimiento al aumentar la carga

## Objetivo

Observar cómo cambia el factor de tiempo real (RTF) al añadir modelos y un sensor visual, manteniendo constantes los ajustes de física. Las tres etapas usan `max_step_size` de 1 ms y un RTF objetivo alto para que el simulador intente avanzar tan rápido como permita el equipo.

| Etapa | Mundo | Cambio respecto a la etapa anterior |
|---|---|---|
| Base | `3_base_rtf.sdf` | Suelo y una caja dinámica. |
| Modelos | `3_modelos_rtf.sdf` | 25 cajas dinámicas distribuidas y el soporte del sensor. |
| Sensor | `3_sensor_rtf.sdf` | La misma escena anterior más un GPU LiDAR de 360 × 16 muestras a 10 Hz. |

La comparación enseña tendencias en esta máquina y escena; no es un benchmark universal. Un RTF bajo indica que el simulador no alcanza el tiempo de pared, pero no demuestra por sí solo que los resultados físicos sean incorrectos.

## 1. Medir cada etapa

Desde esta carpeta, ejecuta cada mundo en modo server-only durante 20 000 iteraciones. Con un paso de 1 ms se esperan 20 segundos simulados. `time` informa el tiempo total de pared:

```bash
/usr/bin/time -p gz sim -s --headless-rendering -r --iterations 20000 3_base_rtf.sdf
/usr/bin/time -p gz sim -s --headless-rendering -r --iterations 20000 3_modelos_rtf.sdf
/usr/bin/time -p gz sim -s --headless-rendering -r --iterations 20000 3_sensor_rtf.sdf
```

Repite cada etapa tres veces y anota la mediana de `real`. Una estimación del RTF promedio del proceso es `20 / real`; el cálculo incluye arranque y cierre, así que no equivale al RTF instantáneo del solver. Mantén las demás aplicaciones cerradas y conserva la misma configuración entre repeticiones.

| Etapa | Mediana de `real` (s) | RTF aproximado (`20 / real`) | Observación |
|---|---:|---:|---|
| Base | 3,07 | 6,51 | Una caja dinámica. |
| Modelos | 12,61 | 1,59 | La carga de 25 cuerpos domina este ejemplo. |
| Sensor | 13,06 | 1,53 | El LiDAR añadió una diferencia menor en esta prueba. |

Estos valores son una referencia de Gazebo Sim 8.15.0 con DART, headless rendering y tres ejecuciones por etapa. Cambian con el equipo y la carga del sistema. `real` incluye arranque y cierre, así que los RTF de la tabla son aproximados; no los presentes como coste puro de física o renderizado.

## 2. Comprobar el tópico del sensor

Inicia el mundo de sensor sin límite de iteraciones:

```bash
gz sim -s --headless-rendering -r 3_sensor_rtf.sdf
```

En otra terminal, mientras sigue ejecutándose, solicita un mensaje del LiDAR:

```bash
gz topic -e -t /performance/lidar -n 1
```

Detén el servidor con `Ctrl+C` después de la comprobación. Si `gz topic` falla al resolver una instalación situada bajo una ruta con espacios, ejecuta `gz-transport-topic` directamente desde `<prefijo-de-Gazebo>/libexec/gz/transport13/`, con la ruta entre comillas.

## Interpretación

- Compara primero Base con Modelos para observar el coste de más cuerpos dinámicos.
- Compara Modelos con Sensor para observar el coste adicional del sensor y su sistema de renderizado.
- Si una diferencia es pequeña, regístrala sin exagerar: el coste depende del hardware, el motor, la carga concurrente y la frecuencia/resolución del sensor.
- El RTF mide ritmo de ejecución; la fidelidad física requiere otras comprobaciones, como coherencia del modelo y estabilidad de la respuesta.
