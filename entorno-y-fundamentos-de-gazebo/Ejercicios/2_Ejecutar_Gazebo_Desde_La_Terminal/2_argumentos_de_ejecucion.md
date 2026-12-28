# 2. Argumentos de ejecución

## Objetivo

Comparar cómo cambian el arranque y los mensajes de Gazebo al añadir argumentos a `gz sim`. Se reutiliza `shapes.sdf`, distribuido con Gazebo Sim, y se modifica una opción cada vez.

## 1. Nivel de mensajes

Abre el mundo de forma normal y observa la salida de la terminal:

```bash
gz sim shapes.sdf
```

Cierra esa ejecución con `Ctrl+C` y repítela con más verbosidad:

```bash
gz sim -v 4 shapes.sdf
```

Compara la cantidad y el tipo de mensajes. Con `-v 4` se solicitan mensajes de error, aviso, información y depuración; el detalle y las líneas concretas dependen de la versión y del inicio.

## 2. Fijar la versión

Comprueba qué versiones están disponibles y fuerza la serie 8, correspondiente a Harmonic:

```bash
gz sim --versions
gz sim --force-version 8 -v 4 shapes.sdf
```

La opción acepta un número de versión mayor o una versión concreta de la lista. Si solo tienes una versión instalada, esta comparación no cambia el resultado práctico, pero muestra cómo elegirla cuando conviven varias.

## 3. Iniciar servidor y GUI por separado

Abre dos terminales con el mismo entorno de Gazebo. En la primera, inicia el servidor:

```bash
gz sim -s -v 4 shapes.sdf
```

Déjalo activo. En la segunda, inicia la interfaz:

```bash
gz sim -g
```

La GUI debe conectarse al servidor y mostrar `shapes`. Detén primero la GUI con `Ctrl+C` en la segunda terminal y después el servidor con `Ctrl+C` en la primera. Cierra otras instancias de Gazebo antes de esta prueba: una GUI puede conectarse a un servidor que ya esté activo y mostrar otro mundo. Si la GUI aparece vacía, confirma que el servidor sigue activo y que ambas terminales comparten el mismo entorno de transporte; una GUI sin servidor puede abrirse sin una escena.

## Resumen de argumentos

| Argumento | Efecto al arrancar | Qué observar |
|---|---|---|
| `-v 4` | Aumenta la verbosidad de la consola. | Aparecen más mensajes del servidor y la GUI. |
| `-s` | Inicia solo el servidor. | La simulación y sus mensajes siguen en la primera terminal, sin abrir la ventana de Gazebo. |
| `-g` | Inicia solo la GUI. | Se conecta a un servidor disponible; sin servidor, la escena queda vacía. |
| `--force-version 8` | Selecciona la versión mayor 8. | La ejecución usa Gazebo Harmonic aunque haya otras versiones instaladas. |

`-s` no significa que la simulación quede pausada: selecciona el modo server-only. La comparación detallada entre ejecución con y sin GUI y sus usos se desarrolla en 2.3.
