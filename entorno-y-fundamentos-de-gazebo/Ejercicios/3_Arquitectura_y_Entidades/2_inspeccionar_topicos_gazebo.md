# 2. Inspeccionar tópicos de Gazebo

## Objetivo

Observar tópicos anunciados por Gazebo Transport y distinguir nombres del mundo, de una entidad y de sensores con un nombre explícito. La salida de ejemplo se obtuvo con Gazebo Sim 8.15.0 y el mundo de sensores `sensors.sdf` incluido en Harmonic.

## 1. Iniciar el mundo de sensores

En la primera terminal, inicia el servidor. Usa la misma partición en ambas terminales para que la consulta encuentre esta simulación:

```bash
GZ_PARTITION=practica_32 gz sim -s sensors.sdf
```

## 2. Consultar los tópicos

En una segunda terminal:

```bash
GZ_PARTITION=practica_32 gz topic -l
```

La lista observada en la instalación verificada fue:

```text
/air_pressure
/air_speed
/altimeter
/clock
/gazebo/resource_paths
/imu
/magnetometer
/stats
/world/sensors/clock
/world/sensors/dynamic_pose/info
/world/sensors/model/force_torque_demo/joint/joint_01/sensor/force_torque/forcetorque
/world/sensors/pose/info
/world/sensors/scene/deletion
/world/sensors/scene/info
/world/sensors/state
/world/sensors/stats
/world/sensors/light_config
/world/sensors/material_color
```

![Lista real de gz topic -l con ejemplos de tópicos de mundo, de entidad y de sensores con nombres explícitos](../../Figuras/3_Arquitectura_y_Entidades/2_topicos_mundo_y_entidad.svg)

Antes de consultar la tabla, intenta clasificar las rutas por su estructura.

| Ámbito | Ejemplos de esta salida | Cómo leerlos |
|---|---|---|
| Mundo | `/world/sensors/state`, `/world/sensors/pose/info`, `/world/sensors/scene/info` | Empiezan por `/world/` y contienen el nombre del mundo, `sensors`. |
| Entidad | `/world/sensors/model/force_torque_demo/joint/joint_01/sensor/force_torque/forcetorque` | Después del mundo aparece la ruta de modelo, joint y sensor. |
| Sensor con nombre explícito | `/imu`, `/altimeter`, `/air_pressure`, `/air_speed`, `/magnetometer` | El SDF de este ejemplo asigna nombres cortos a esos tópicos; el prefijo por sí solo no muestra la entidad propietaria. |
| Global | `/clock`, `/stats`, `/gazebo/resource_paths` | Son tópicos generales, sin una ruta de mundo o entidad en su nombre. |

La lista depende del mundo y de los sistemas cargados. Los nombres ayudan a encontrar el contexto, pero no describen por sí solos el tipo ni el significado completo del mensaje. Para consultar el tipo asociado a un tópico concreto:

```bash
GZ_PARTITION=practica_32 gz topic -i -t /world/sensors/state
```

## 3. Tópicos y servicios

Los tópicos organizan mensajes publicados y recibidos mediante suscripciones. Los servicios ofrecen solicitudes y respuestas; se inspeccionan con `gz service -l`. El ámbito de una ruta y el tipo de endpoint son dos cuestiones distintas: en esta ejecución, `/world/sensors/state`, `/world/sensors/scene/info` y `/world/sensors/light_config` aparecen tanto en la lista de tópicos como en la de servicios. Ninguno de estos nombres se convierte automáticamente en un tópico ROS 2: `ros_gz` proporciona el puente para los endpoints que se configuran.

### Nota sobre la instalación local

En instalaciones fuente ubicadas en una ruta con espacios, el wrapper Ruby de `gz topic` puede fallar al resolver el ejecutable interno. Si aparece un `Errno::ENOENT` con la ruta truncada, y `gz` ya está disponible en `PATH`, esta llamada directa al binario de Gazebo Transport 13 lista los mismos tópicos:

```bash
gz_launcher="$(readlink -f "$(command -v gz)")"
gz_prefix="${gz_launcher%/bin/gz}"
GZ_PARTITION=practica_32 "$gz_prefix/libexec/gz/transport13/gz-transport-topic" -l
```

## Resumen

- `gz topic -l` enumera los tópicos que están anunciados en la partición de Gazebo activa.
- `/world/<mundo>/...` identifica el contexto del mundo; las rutas pueden continuar con modelo, link o sensor.
- Algunos sensores publican con un nombre explícito corto, así que no todos los tópicos de sensor muestran su entidad en el prefijo.
- Los servicios usan solicitudes y respuestas y se enumeran con `gz service -l`.

## Referencias

- [Gazebo Transport 13](https://gazebosim.org/api/transport/13/): nodos, publicación/suscripción y servicios.
- [Gazebo Sim 8: `topicFromScopedName`](https://gazebosim.org/api/sim/8/namespacegz_1_1sim.html): generación de rutas de tópicos a partir del nombre scoped de una entidad.
- [Integración de ROS 2 con Gazebo Harmonic](https://gazebosim.org/docs/harmonic/ros2_overview/): función del puente `ros_gz`.
