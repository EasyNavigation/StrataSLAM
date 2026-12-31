---
english: 3168a3fa162d
---

# Navegar con el mapa

Nav2 planifica sobre una sola rejilla plana. Un edificio son varias, así que StrataSLAM da a cada planta la suya, en el
marco de la propia planta, y dice en cada momento en qué planta está el robot. Esta página usa el mapa
del [tutorial del ascensor](real-building.md).

## Un mapa de ocupación por planta

El mapa ya trae el mapa de ocupación de cada planta tal como lo carga `map_server`:

```bash
ros2 run nav2_map_server map_server --ros-args \
    -p yaml_filename:=$HOME/strataslam_maps/summit/floor_000/occupancy.yaml -p frame_id:=floor_0
# en otra terminal: espera a que lo activen
ros2 run nav2_util lifecycle_bringup map_server
```

Cuenta como obstáculo lo que hay entre 5 cm y 2 m por encima de la base del robot (entre 20 cm y 2 m por encima del suelo,
si la base va a 30 cm o más de él). Para otra franja u otro tamaño de
celda: `strataslam export ~/strataslam_maps/summit --format grid --max-height 1.2 --resolution 0.1`.

## Un mapa de costes para tu robot

Un mapa de ocupación no sabe que un bordillo de 6 cm detiene a un robot y a otro no. `traversability` mide el suelo y
aplica los límites de tu robot:

```bash
strataslam traversability ~/strataslam_maps/summit --max-step 0.05 --max-slope 10 --height 0.8 --width 0.6
```

![La planta 1 del edificio dos veces: su mapa de ocupación, donde el hueco redondo del vestíbulo está libre, y el mapa de costes del robot, donde es un obstáculo](../media/tutorial_grids.png)

*La planta 1 del mapa del tutorial. El vestíbulo tiene un hueco redondo que da a la planta de abajo: ahí no hay
nada, así que el mapa de ocupación lo da por libre, y el mapa de costes no deja entrar al robot. Blanco: libre; oscuro:
no se puede cruzar; gris: no se sabe.*

Cada planta recibe `traversability/floor_<k>/costmap.yaml` para `map_server`, y las capas de las que sale (escalón,
pendiente, rugosidad, altura libre, huecos) como imágenes TIFF. Para un segundo robot añade `--reuse`: solo se vuelven a
aplicar los límites. El suelo por el que pasó el robot está libre, también donde su LiDAR, que no se ve los pies, nunca
miró: para eso está `--width`, la anchura del robot que hizo el mapa.
`traversability/transitions.yaml` tiene la subida, la longitud y la pendiente de las escaleras y las rampas.

Para tenerlo con cada mapa, pon los límites en el perfil (`output.traversability`): mira
[Transitabilidad](../user/traversability.md).

## Los marcos

`map -> floor_<k> -> odom -> base_link` ([REP-105](https://www.ros.org/reps/rep-0105.html)):

- `floor_<k>` es el marco del mapa de ocupación y de la nube de puntos de la planta k: el `global_frame` del mapa de
  costes global de Nav2 y de `bt_navigator` mientras el robot está en esa planta.
- `map` es el edificio. Úsalo para lo que abarca varias plantas.
- `odom` nunca salta: déjalo para el mapa de costes local.

## Cambiar de planta

`/strataslam/floor_state` tiene la planta, si el robot está en tránsito y si está localizado. Cuando la planta cambia y
`localized` es verdadero:

1. desactiva y limpia `map_server`, `planner_server` y `bt_navigator`;
2. da a `map_server` el `yaml_filename` y el `frame_id` de la planta nueva, y pon el nuevo `floor_<k>` como
   `global_frame` de `global_costmap` y de `bt_navigator`;
3. configúralos y actívalos, y sigue hacia el objetivo.

Este ciclo hace falta porque Nav2 solo lee estos marcos al configurar un nodo. El mapa de costes local, en `odom`, y el
controlador no se tocan.

Qué ascensor, escalera o rampa une dos plantas, y dónde está en el mapa 2D de cada una, lo dice el `transitions.yaml` del
mapa (`at_from`, `at_to`): el objetivo de la primera mitad del viaje y el comienzo de la segunda.
Para tener el edificio entero en un solo mapa, con sus plantas enlazadas, [conviértelo en un NavMap](navmap.md).

StrataSLAM no llama al ascensor ni elige la ruta entre plantas: eso es cosa de la navegación.
