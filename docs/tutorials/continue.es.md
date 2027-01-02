---
english: 96dec7587289
---

# Continuar un mapa

Un edificio no siempre se mapea en un día. Una segunda grabación puede empezar sobre el mapa de la primera: lo que ya
estaba se reconoce, y lo nuevo se añade. El resultado es un solo mapa con las dos ejecuciones.

![Los planos de las plantas 1 y 2: en gris, las paredes que vieron las dos grabaciones, unas encima de otras; en naranja, un pasillo entero que solo vio la segunda](../media/docs_continue.png)

*La segunda grabación del [edificio del tutorial](real-building.md) sobre el mapa de la primera. En gris, las paredes que
vieron las dos: están unas encima de otras. En azul, lo que solo vio la primera. En naranja, lo que añadió la segunda. En negro, su recorrido.*

Si el robot solo necesita saber dónde está, no añadas nada al mapa: [localízalo en él](localize.md).

## 1. Lo que necesitas

- Un mapa guardado, hecho con un **LiDAR**. Un mapa hecho solo con una cámara no se puede continuar.
- El **mismo LiDAR**, en el robot o en la grabación nueva.
- **La planta en la que empieza el robot**, si la sabes. En un edificio con plantas que se parecen, ponla siempre.
- Para seguir el ejemplo: el mapa del [tutorial del ascensor](real-building.md) y una segunda grabación,
  `summit_20261203_120119_E3` ([cómo descargarla](localize.md#1-another-recording)).

## 2. El perfil

Copia el perfil con el que se hizo el mapa a `~/summit/summit_continue.yaml` y cambia su `output`:

```yaml
output:
  # el mapa que se continúa. No se modifica
  load_map: "~/strataslam_maps/summit"
  # dónde empieza el robot, con los números de ese mapa
  start_floor: 1
  # el nuevo: las dos ejecuciones
  map_dir: "~/strataslam_maps/summit_continued"
  fuse_on_save: true
```

Los números de las plantas son los de las carpetas del mapa: `floor_000` es la 0 y `floor_001` es la 1.

## 3. Empieza donde ya hay mapa

Empieza en una planta mapeada, en una parte por la que pasó la primera ejecución, y recorre unos metros por ella antes de
ir a lo nuevo. Así es como la segunda ejecución encuentra su lugar: durante 2 m o más, las paredes que ve tienen que estar
donde las tiene el mapa. Si empieza en una parte sin mapear, se sitúa más tarde, al llegar a una mapeada.

```bash
ros2 launch strataslam_ros strataslam.launch.py profile:=$HOME/summit/summit_continue.yaml \
    bag:=$HOME/summit/summit_20261203_120119_E3
```

Sin `bag:=`, lo mismo con el robot en vivo.

## 4. Mira el registro

```text
map loaded: 3 floor(s), 3129 keyframes; the run is placed on it by relocalization on floor 1
```

Después tiene que salir una de estas dos líneas. Hasta entonces la ejecución no está situada en el mapa:

```text
relocalized: session placed on its floor
loop closure accepted: it places a session not relocalized
```

| El registro dice | Qué hacer |
|---|---|
| Ninguna de las dos líneas, minutos después de empezar | El robot está en una parte que el mapa no tiene, o que tiene dos veces. Llévalo a una que tenga una sola vez |
| `a place of floor 0 is seen, but the run may be on floor 1 as well` | Las plantas se parecen, o la 1 no está mapeada ahí: pon `start_floor`, o sigue adelante |
| `the map was saved while the robot's floor was not known` | Es un autoguardado de las escaleras o del ascensor: pon `start_floor`. Si el robot está en una planta que el mapa no tiene, empieza en una que sí |
| `no place of the map loaded was recognised` | Con `start_floor`, al final: lo que mapeó esta ejecución está en esa planta, pero no en su sitio. Repítela desde una parte mapeada |
| `it is not whole`, o `it is cut short` | Al mapa le faltan ficheros o filas, como en una copia a medias: cópialo otra vez |
| `start floor 1: the place verified on floor(s) 0, never on floor 1` | La planta indicada no es la correcta: cambia `start_floor` |
| `the place verifies on floors 0, 1: the session is left unplaced` | Las plantas se parecen: pon `start_floor` |
| `relocalization ambiguous: ...` | El pasillo o las salas se repiten ahí: sigue hasta una parte que no se repita |

## 5. Comprueba el resultado

[![Las tres plantas en gris, como las mapeó la primera grabación, y en naranja lo que añadió la segunda, con su recorrido](../media/maps_3d/continue.jpg)](../media/maps_3d/index.html?map=continue){ .strata-3d }

*Las dos grabaciones en un solo mapa. En naranja, lo que añadió la segunda.*

Abre la nube de puntos de cada planta, `~/strataslam_maps/summit_continued/floor_001/floor_cloud.pcd` para la planta 1,
en CloudCompare o MeshLab, y mírala desde arriba. Las paredes de las dos ejecuciones tienen que estar unas encima de
otras. Si salen dobles, o la segunda ejecución está girada, es que se situó mal: repítela desde otro punto de partida. El
primer mapa sigue en su carpeta, tal como estaba.

Siguiente: [navega con él](navigate.md) o [expórtalo](../user/export.md).
