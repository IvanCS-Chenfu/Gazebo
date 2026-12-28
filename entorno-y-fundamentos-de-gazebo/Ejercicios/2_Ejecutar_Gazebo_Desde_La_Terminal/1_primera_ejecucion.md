# 1. Primera ejecución de Gazebo

## Objetivo

Iniciar una simulación desde la terminal, reconocer la escena y el árbol de entidades de la GUI, y observar los controles de pausa y reproducción. Este primer recorrido usa `shapes.sdf`, el mundo de ejemplo distribuido con Gazebo Sim; no necesita un paquete ROS 2 propio.

## Arranque

En una terminal donde `gz sim --versions` funcione, ejecuta:

```bash
gz sim -v 4 shapes.sdf
```

`-v 4` solicita mensajes detallados en la terminal. El comando inicia el servidor de simulación y la GUI. Mantén la terminal abierta mientras exploras la ventana.

## Qué observar

En la terminal, sigue los mensajes de inicio del servidor y la carga del mundo. En la GUI, identifica:

- la vista 3D con el suelo y seis formas geométricas;
- el árbol de entidades con `ground_plane`, `box`, `cylinder`, `sphere`, `capsule`, `ellipsoid`, `cone` y la luz `sun`;
- el control de reproducción y pausa.

Pulsa el control para pausar y después reanudar. Las formas están quietas en el mundo inicial, así que fíjate en el estado del control; este ejercicio presenta la interfaz y el ciclo básico, sin medir tiempo simulado ni movimiento.

Para cerrar, vuelve a la terminal y pulsa `Ctrl+C`.

## Guion para la grabación

Duración orientativa: alrededor de un minuto. La grabación la realiza el autor; este guion organiza lo que conviene mostrar.

1. **Arranque:** muestra la terminal y ejecuta `gz sim -v 4 shapes.sdf`.
2. **Mensajes:** señala que el comando carga el mundo y mantiene el servidor activo; no hace falta leer cada línea del log.
3. **GUI:** cambia a Gazebo, enseña la vista 3D y el árbol de entidades, y nombra dos o tres formas.
4. **Control:** pausa y reanuda con el botón de la interfaz; aclara que la escena no contiene objetos en movimiento continuo.
5. **Cierre:** regresa a la terminal, pulsa `Ctrl+C` y resume la diferencia entre el proceso de simulación y la interfaz que la muestra.

## Captura de referencia

La captura fue tomada de la ejecución local de Gazebo Harmonic con `shapes.sdf` y muestra tanto las formas como el árbol de entidades.

![Captura real de Gazebo Harmonic con shapes.sdf, seis formas geométricas y el árbol de entidades](../../Figuras/2_Ejecutar_Gazebo_Desde_La_Terminal/1_primera_ejecucion.png)
