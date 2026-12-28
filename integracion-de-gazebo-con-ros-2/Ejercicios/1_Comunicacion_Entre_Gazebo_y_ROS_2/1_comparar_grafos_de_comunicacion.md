# 1. Comparar los grafos de Gazebo Transport y ROS 2

## Objetivo

Comprobar que Gazebo Transport y ROS 2 mantienen grafos de comunicación separados y que una interfaz de Gazebo no aparece como interfaz ROS automáticamente. Esta práctica no configura el puente; ese paso se desarrolla en 1.3.

## Requisitos

- Gazebo Harmonic (`gz sim` 8) y ROS 2 Jazzy disponibles en terminales separadas.
- El paquete `ros_gz_bridge` no debe ejecutarse durante esta comprobación.

## 1. Iniciar Gazebo

En la primera terminal, inicia el mundo `sensors` incluido en Gazebo. Se fija una partición para consultar la misma instancia en la segunda terminal:

```bash
GZ_PARTITION=practica_11 gz sim -s sensors.sdf
```

## 2. Consultar el grafo de Gazebo

En una segunda terminal:

```bash
GZ_PARTITION=practica_11 gz topic -l
```

Busca, entre otros, `/world/sensors/pose/info` o `/imu`. La lista depende del mundo y de los sistemas cargados; `gz topic -l` enumera las interfaces anunciadas por Gazebo Transport en esa partición.

## 3. Consultar el grafo de ROS 2

En una tercera terminal con ROS 2 Jazzy cargado:

```bash
ros2 topic list -t
```

La salida puede incluir `/rosout`, `/parameter_events` u otros tópicos de ROS. Comprueba si aparecen `/world/sensors/pose/info` o `/imu`. Sin una conexión configurada para esas interfaces, no se esperan como tópicos ROS aunque Gazebo sí los anuncie.

En la ejecución de referencia de esta guía, Gazebo anunció `/world/sensors/pose/info` y `/imu`; ROS 2 mostró `/parameter_events` y `/rosout`. Ninguno de los dos tópicos de Gazebo apareció en ROS 2. La lista completa puede variar con el mundo y los nodos activos.

> [!NOTE]
> Si ya hay otro bridge o nodo que publique esos nombres, cierra esa ejecución o usa un entorno ROS aislado antes de comparar. La ausencia o presencia de otros tópicos ROS no cambia la independencia de los grafos. En instalaciones de Gazebo bajo rutas con espacios, el wrapper Ruby de `gz topic` puede fallar; el ejercicio de [inspección de tópicos de Gazebo](../../../entorno-y-fundamentos-de-gazebo/Ejercicios/3_Arquitectura_y_Entidades/2_inspeccionar_topicos_gazebo.md) explica cómo invocar directamente el binario de Gazebo Transport.

## Interpretación

- `gz topic -l` consulta Gazebo Transport.
- `ros2 topic list -t` consulta el grafo ROS 2.
- Los nombres y tipos se interpretan dentro de cada sistema. Para intercambiar un mensaje se necesita una integración explícita; `ros_gz_bridge` es la opción habitual en este tema y se configura en el subapartado 1.3.

## Referencias

- [Integración de ROS 2 con Gazebo Harmonic](https://gazebosim.org/docs/harmonic/ros2_overview/): distingue Gazebo Transport y ROS 2 y presenta `ros_gz` como integración.
- [Gazebo Transport 13](https://gazebosim.org/api/transport/13/): interfaces de tópicos y servicios de Gazebo Transport.
