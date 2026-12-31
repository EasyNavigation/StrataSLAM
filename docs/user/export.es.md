---
english: cabc4e871c4f
---

# Sacar el mapa: `strataslam export`

Los ficheros del mapa ya son PCD y PGM, y puedes abrirlos tal cual. `export` hace copias listas para compartir: todas las
nubes en una carpeta, en otro formato, o mapas de ocupación con otra franja de alturas.

```bash
# las nubes, en PCD
strataslam export <map_dir>
# en PLY
strataslam export <map_dir> --format ply
# un mapa de ocupación por planta, para Nav2
strataslam export <map_dir> --format grid
```

Todo va a `<map_dir>/export/`:

| Fichero | Qué es |
| --- | --- |
| `floor_000.pcd`, `floor_001.pcd`... | cada planta, en su propio marco |
| `global_cloud.pcd` | el edificio, con sus plantas donde las puso `fuse` (sin `fuse`, donde las dejó la odometría) |
| `floor_000.pgm`, `.yaml`... | con `--format grid`, el mapa de ocupación de cada planta |

![Un mapa de ocupación de una planta y, debajo, el mapa de costes de un robot](../media/tutorial_grids.png)

*Arriba, un mapa de ocupación. Abajo, el mapa de costes que [`traversability`](traversability.md) saca de la misma planta.*

## Opciones del mapa de ocupación

| Opción | Por defecto | Qué hace |
| --- | --- | --- |
| `--resolution` | `0.05` | El lado de una celda, en metros |
| `--min-height` | `0.05` | Lo que está más bajo que esto, medido desde la base del robot, no es un obstáculo |
| `--max-height` | `2.0` | Tampoco lo que está más alto. Pon la altura de tu robot |

Si la base va muy por encima del suelo (un sensor llevado a mano, un dron), los valores por defecto son 0.2 y 2.0 m por
encima del suelo. Una altura que des tú se mide siempre desde la base. En `heights`, dentro del `.yaml`, están las que se
usaron, medidas desde la base.

Un edificio de tres plantas de 100 m de largo tarda unos minutos. Si te sirven los valores por defecto, no hace falta
esperar: cada mapa se guarda con ese mapa de ocupación, `floor_<k>/occupancy.pgm`.

## Abrir los resultados

- **Nubes:** CloudCompare, MeshLab, `pcl_viewer`, o `open3d.io.read_point_cloud` en Python.
- **Mapas de ocupación:** `ros2 run nav2_map_server map_server --ros-args -p yaml_filename:=<file>.yaml` y, en
  otra terminal, `ros2 run nav2_util lifecycle_bringup map_server`. O cualquier visor
  de imágenes.

## Cómo se hace el mapa de ocupación

Una celda está ocupada donde los puntos de los fotogramas clave (y, con un escáner 2D y una cámara, sus nubes de
profundidad) quedan entre las dos alturas, libre donde la cruzan los rayos que van del sensor a los puntos, y desconocida
donde no se ha visto nada.

La franja se cuenta en capas de 0.1 m, y un rayo solo despeja, en cada paso, la capa en la que está: el barrido que pasa
por debajo de una mesa no borra el tablero que vio la cámara. En cada capa, una celda es tan oscura como la fracción de
sus observaciones que dieron en ella, así que una persona que pasó andando la deja libre; la celda es la más oscura de
sus capas.

Un mapa escrito antes de `cloud_frame` (ADR-0062) guarda sus nubes en el marco de un sensor cuya pose no conoce, y se
rechaza (ADR-0067).
