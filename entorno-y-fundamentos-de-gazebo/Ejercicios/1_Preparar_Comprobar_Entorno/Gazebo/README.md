# Workspace ROS 2 Gazebo

Workspace de ejemplo para probar la búsqueda de un modelo SDF mediante `GZ_SIM_RESOURCE_PATH`. El paquete `gazebo_entorno_demo` instala un mundo y el modelo local `mi_modelo`.

## Construir

Con ROS 2 Jazzy y Gazebo Harmonic disponibles en el entorno, desde la raíz de este workspace:

```bash
colcon build --symlink-install --packages-select gazebo_entorno_demo
source install/setup.bash
```

## Abrir el mundo

```bash
PACKAGE_SHARE="$PWD/install/gazebo_entorno_demo/share/gazebo_entorno_demo"
export GZ_SIM_RESOURCE_PATH="$PACKAGE_SHARE/models${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"
gz sim "$PACKAGE_SHARE/worlds/3_rutas_y_recursos.sdf"
```

El mundo incluye `model://mi_modelo`. La ruta exportada apunta a `models/`, que contiene la carpeta `mi_modelo/`.

La instalación de Gazebo también debe poder localizar sus plugins de sistema (`Physics`, `UserCommands` y `SceneBroadcaster`). Si tu instalación no configura esa ruta al iniciar, añade su carpeta de bibliotecas a `GZ_SIM_SYSTEM_PLUGIN_PATH` antes de ejecutar `gz sim`.

El paquete solo agrupa e instala recursos SDF; no crea nodos ROS 2 ni depende de `ros_gz_sim`.
