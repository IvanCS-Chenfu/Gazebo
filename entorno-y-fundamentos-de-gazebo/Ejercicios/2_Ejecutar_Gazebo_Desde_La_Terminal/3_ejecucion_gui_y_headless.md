# 3. Ejecución con y sin interfaz gráfica

## Objetivo

Comparar qué ofrece Gazebo al ejecutar el mismo mundo con la interfaz gráfica y en modo server-only. La prueba usa `shapes.sdf`, el mundo de ejemplo instalado con Gazebo Sim. Las dos capturas corresponden a ejecuciones separadas del mismo mundo.

## Ejecución con GUI

Inicia el servidor y la interfaz normalmente:

```bash
gz sim shapes.sdf
```

La vista 3D permite inspeccionar las formas y la escena; el árbol de entidades ayuda a comprobar qué objetos forman el mundo. La GUI también permite interactuar con la ejecución, por ejemplo pausar o reanudarla.

![Ejecución de shapes.sdf con la GUI: la vista 3D muestra las formas y el árbol enumera las entidades](../../Figuras/2_Ejecutar_Gazebo_Desde_La_Terminal/1_primera_ejecucion.png)

## Ejecución server-only

Cierra la instancia anterior y ejecuta el mismo mundo solo en el servidor:

```bash
gz sim -s -v 4 shapes.sdf
```

No se abre la vista 3D, pero el servidor carga e inicializa el mundo. La consola permite observar mensajes de arranque y los servicios y tópicos de transporte que el servidor anuncia. En esta captura, por ejemplo, aparecen endpoints del mundo `shapes`, entre ellos los de estado y escena.

![Ejecución server-only de shapes.sdf: la terminal muestra la inicialización del mundo y endpoints de transporte, sin una ventana 3D](../../Figuras/2_Ejecutar_Gazebo_Desde_La_Terminal/3_ejecucion_headless.png)

La salida contiene avisos de DART sobre la generación de mallas de colisión para el elipsoide y el cono. Son avisos de la configuración de esas formas y no impidieron que el mundo se inicializara.

## Qué aporta cada modo

| Aspecto | Con GUI | Server-only |
|---|---|---|
| Estado de la simulación | El servidor mantiene el estado; la GUI recibe información para presentarlo. | El servidor mantiene y actualiza el estado. |
| Inspección visual directa | Sí: vista 3D y árbol de entidades. | No hay vista interactiva; se observan mensajes y datos de transporte desde otras herramientas. |
| Interacción visual | Se puede usar la GUI para controlar la ejecución y sus plugins. | No se dispone de controles visuales; la automatización puede usar interfaces de transporte. |
| Uso habitual | Inspección manual, depuración visual y demostraciones. | Automatización, ejecución en servidores y pruebas sin una sesión gráfica interactiva. |

Headless describe la ausencia de una interfaz gráfica interactiva; no significa que el servidor haya dejado de simular ni que no haya información observable. Las funciones que dependen de renderizado, como ciertos sensores de imagen, requieren sus sistemas de renderizado aunque el servidor se ejecute sin GUI.

## Resumen

- `gz sim shapes.sdf` permite observar el mundo e interactuar con él desde la GUI.
- `gz sim -s -v 4 shapes.sdf` ejecuta el servidor sin abrir la vista 3D y deja mensajes y endpoints disponibles.
- Elige la GUI para inspección manual y el modo server-only cuando la ejecución automatizada no necesita controles visuales.
