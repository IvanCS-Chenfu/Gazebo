# 4. Verificación inicial de Gazebo

## Objetivo

Comprobar que la terminal encuentra Gazebo, que el workspace instaló el mundo y que Gazebo puede abrirlo con su modelo local. Esta prueba verifica el arranque básico de Gazebo; no comprueba la integración con ROS 2.

## Preparación

Desde la carpeta del workspace `Gazebo`, define las rutas del paquete instalado:

```bash
PACKAGE_SHARE="$PWD/install/gazebo_entorno_demo/share/gazebo_entorno_demo"
WORLD="$PACKAGE_SHARE/worlds/3_rutas_y_recursos.sdf"
```

El workspace debe haberse construido antes con las instrucciones de su [README](Gazebo/README.md). Como el paquete solo instala archivos SDF y no aporta nodos ni comandos ROS 2, esta comprobación puede abrir los recursos instalados directamente sin cargar `install/setup.bash`.

## Comprobaciones

### 1. Ejecutable y versión

```bash
command -v gz
gz sim --versions
```

La primera orden debe mostrar la ruta del ejecutable. La segunda debe informar una versión de Gazebo Sim; el número concreto depende de la instalación.

### 2. Archivo instalado

```bash
test -r "$WORLD" && echo "Mundo legible: $WORLD"
```

Si no aparece el mensaje, comprueba que el paquete se compiló y que estás en la raíz correcta del workspace.

### 3. Arranque del mundo

```bash
export GZ_SIM_RESOURCE_PATH="$PACKAGE_SHARE/models${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"
gz sim -v 4 "$WORLD"
```

Al abrirse la interfaz, comprueba que la escena contiene el suelo y el bloque azul. En la terminal, revisa que Gazebo no informe de que no encuentra `model://mi_modelo` ni de que no puede cargar los plugins de sistema. Cierra la simulación con `Ctrl+C` en la terminal.

## Criterio de éxito

La comprobación pasa si `gz` es localizable, el archivo del mundo es legible y la interfaz muestra el mundo con el modelo. Guarda la salida de terminal y anota si observaste los tres resultados.

## Diagnóstico inicial

| Síntoma | Capa que conviene revisar |
|---|---|
| `gz: command not found` | Instalación de Gazebo o `PATH` de la terminal. |
| El archivo del mundo no existe o no se puede leer | Construcción del workspace o ruta a `install/gazebo_entorno_demo/share/gazebo_entorno_demo`. |
| No se resuelve `model://mi_modelo` | `GZ_SIM_RESOURCE_PATH` debe contener la carpeta `models`, que a su vez contiene `mi_modelo/`. |
| El servidor inicia pero no aparece una escena útil | Comunicación entre servidor y GUI, carga del plugin `SceneBroadcaster` o errores de renderizado. |

Si Gazebo no encuentra un plugin de sistema, comprueba que la instalación de Gazebo esté cargada y que su carpeta de bibliotecas esté disponible mediante `GZ_SIM_SYSTEM_PLUGIN_PATH`. Para más casos, consulta [Errores de arranque](https://github.com/IvanCS-Chenfu/Gazebo/wiki/Entorno-y-fundamentos-de-Gazebo#24-errores-de-arranque).
