# 4. Diagnosticar errores de arranque

## Objetivo

Aprender a relacionar un mensaje de error con la capa que falla y elegir la siguiente comprobación mínima. Los cuatro ejemplos son independientes. Las salidas se obtuvieron en Linux con Gazebo Sim 8.15.0; pueden variar ligeramente en otras versiones.

## Cómo abordar cada caso

Antes de cambiar nada, identifica:

1. Qué comando se ejecutó y qué archivo o recurso debía abrir.
2. En qué capa aparece el fallo: shell, selección de versión, lectura de SDF o búsqueda de recursos.
3. Qué comprobación concreta puede confirmar esa hipótesis.

No cambies a la vez el comando, el mundo y las rutas: así se conserva una causa clara para cada resultado.

## Casos

En cada caso, lee el comando y la salida. Anota qué falla y cuál sería el siguiente paso antes de consultar la solución.

### A. El shell no encuentra `gz`

```bash
env PATH=/usr/bin:/bin bash -c 'gz sim shapes.sdf'
```

Salida:

```text
/bin/bash: line 1: gz: command not found
```

### B. Se fuerza una versión no instalada

```bash
gz sim --force-version 999 -s -v 4 shapes.sdf
```

Salida:

```text
Version error: I cannot find this command in version [999].
```

### C. El archivo SDF no es XML válido

```bash
printf '%s\n' '<sdf version="1.8"><world name="bad"></sdf' > /tmp/codex-gz-24-malformed.sdf
GZ_PARTITION=codex_gz_24_case_c gz sim -s -v 4 /tmp/codex-gz-24-malformed.sdf
```

Salida relevante:

```text
Error parsing XML in file [/tmp/codex-gz-24-malformed.sdf]: Error=XML_ERROR_PARSING_ELEMENT ... XMLElement name=sdf
Unable to read file: [/tmp/codex-gz-24-malformed.sdf]
```

### D. El mundo referencia un modelo que no se encuentra

Crea un mundo mínimo que pide un modelo inexistente:

```bash
cat > /tmp/codex-gz-24-missing-resource.sdf <<'EOF'
<sdf version="1.8">
  <world name="missing_resource">
    <include><uri>model://codex_missing_model_24</uri></include>
  </world>
</sdf>
EOF
GZ_PARTITION=codex_gz_24_case_d gz sim -s -v 4 /tmp/codex-gz-24-missing-resource.sdf
```

Salida relevante:

```text
Error Code 14: ... Unable to find uri[model://codex_missing_model_24]
```

Si una ejecución permanece activa, detenla con `Ctrl+C` antes de pasar al siguiente caso.

## Soluciones orientativas

| Caso | Qué indica | Siguiente comprobación |
|---|---|---|
| A | Bash no pudo localizar el ejecutable; Gazebo todavía no ha leído ningún mundo. | Ejecutar `command -v gz` y revisar si el `bin` de la instalación está incluido en `PATH`. |
| B | La opción solicita la serie 999, que no está disponible en esta instalación. | Consultar `gz sim --versions` y usar una versión de esa lista o retirar `--force-version`. |
| C | El lector no pudo analizar el XML: falta cerrar correctamente el elemento `sdf`. | Abrir exactamente ese archivo, corregir la estructura XML y volver a probarlo. |
| D | Gazebo no pudo resolver el URI `model://codex_missing_model_24`. | Comprobar si el nombre del modelo existe y si su directorio está en una ruta de recursos conocida por Gazebo. |

El texto exacto depende de la versión y del entorno. La pista útil es la parte que identifica la capa: `command not found`, `Version error`, `Error parsing XML` o `Unable to find uri`. Si la siguiente comprobación no confirma la hipótesis, vuelve a la salida y elige una distinta antes de modificar otros elementos.

## Resumen

- Un error de shell ocurre antes de que Gazebo cargue el mundo.
- Un error de versión apunta a la selección de una instalación disponible.
- Un error de XML exige revisar el archivo SDF que se indicó en el comando.
- Un URI sin resolver requiere revisar el nombre del recurso y sus rutas de búsqueda.

## Referencias

- [Gazebo Harmonic: Understanding the GUI](https://gazebosim.org/docs/harmonic/gui/): opciones `--versions` y `--force-version`.
- [SDFormat 1.8: especificación del elemento `include`](https://sdformat.org/spec/1.8/model/): URI para incluir modelos y recursos.
