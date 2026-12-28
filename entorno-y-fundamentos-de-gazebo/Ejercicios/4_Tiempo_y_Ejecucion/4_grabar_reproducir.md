# Grabar y reproducir el estado de una simulación

## Objetivo

Grabar el estado de un mundo de Gazebo Sim y reproducirlo para distinguir los datos de estado de los mensajes de consola.

## 1. Crear el registro

Desde esta carpeta, ejecuta el mundo durante 5 000 iteraciones. Con un paso de 1 ms, son 5 segundos simulados. `--record-path` activa el registro y usa una carpeta de salida concreta:

```bash
gz sim -s -r --record-path /tmp/gazebo-4-4 --iterations 5000 4_registro_estado.sdf
```

Si `/tmp/gazebo-4-4` ya existe, Gazebo crea otra ruta con un sufijo numérico. Revisa qué carpeta se creó antes de continuar.

## 2. Inspeccionar los archivos

El registro debe contener:

- `server_console.log`: mensajes de consola del servidor, no de la interfaz gráfica.
- `state.tlog`: cambios del estado de simulación, como poses e inserciones o eliminaciones de entidades.

Comprueba los nombres y tamaños de los archivos:

```bash
find /tmp/gazebo-4-4 -maxdepth 1 -type f -printf '%f %s bytes\n'
```

Si Gazebo eligió una carpeta con sufijo, sustituye la ruta en los comandos siguientes por esa carpeta.

## 3. Reproducir

Reproduce el registro desde la línea de comandos:

```bash
gz sim -r --playback /tmp/gazebo-4-4
```

La reproducción usa el estado grabado y no necesita volver a indicar el SDF original. Observa que la caja cae y llega al suelo como en la ejecución registrada.

Al llegar al final, Gazebo informa `End of log file reached`; el servidor puede seguir abierto. Deténlo con `Ctrl+C`. El log de estado guarda cambios, no todas las iteraciones: en esta prueba la caja se estabiliza antes de que termine el proceso de grabación, por lo que la línea temporal reproducible puede acabar antes de los 5 segundos de simulación ejecutados.

## Qué conserva y qué debes guardar aparte

- `state.tlog` sirve para reproducir los cambios de estado registrados. No es un archivo de vídeo ni un registro de todos los tópicos de Gazebo o ROS 2.
- `server_console.log` conserva la salida de consola del servidor; los mensajes propios de la GUI no forman parte de ese archivo.
- En este ejemplo, geometrías y parámetros están dentro del SDF. Conserva también el mundo y las configuraciones que necesites para entender la prueba.
- Si un mundo depende de modelos o texturas externos, `--record-resources` puede incluir esos recursos en el registro; confirma que las rutas y versiones externas también sean conocidas.
- Poder reproducir el estado registrado no demuestra que otro equipo vaya a calcular una trayectoria idéntica desde cero.
