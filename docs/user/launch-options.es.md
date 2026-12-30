---
english: 1e0932acf0bb
---

# Todas las opciones de arranque

`strataslam.launch.py` arranca StrataSLAM, en vivo o con una grabación. Sus opciones dicen con qué se ejecuta y cómo lo
ves; lo que hace el SLAM en sí se pone en el [perfil](profile-options.md).

Van detrás del fichero launch como `name:=value`, en cualquier orden, y solo `profile:=` es obligatoria:

```bash
ros2 launch strataslam_ros strataslam.launch.py profile:=$HOME/my_robot.yaml viewer:=true
```

## Las opciones

| Opción | Por defecto | Qué hace |
| --- | --- | --- |
| `profile:=` | ninguno, obligatoria | El [perfil del robot](profiles.md), un fichero YAML |
| `bag:=` | vacío: en vivo | [Procesa este rosbag, sin robot](mapping.md#processing-a-rosbag-offline): todos los mensajes en orden, y después guarda el mapa |
| `viewer:=` | `false` | `true` abre la [vista en vivo](viewers.md#the-live-view-rerun) en Rerun |
| `rviz:=` | `false` | `true` abre [RViz2](viewers.md#rviz2) con la configuración del paquete |
| `wait_for_viewer:=` | `false` | `true` retiene el rosbag hasta que escuche un visor abierto aparte ([PlotJuggler](viewers.md#plotjuggler), Foxglove), como mucho 60 s |
| `vocabulary:=` | vacío: el del perfil | Otro [vocabulario](vocabulary.md) para reconocer lugares con la cámara |
| `namespace:=` | vacío | Pone el nodo, sus topics y sus servicios bajo ese nombre, para tener [varias instancias](mapping.md#several-instances-in-one-ros-domain) |
| `use_sim_time:=` | `false` | `true` usa el `/clock` de un rosbag reproducido con `ros2 bag play --clock`; no con `bag:=` |
| `log_level:=` | `info` | `debug`, `info`, `warn`, `error` o `fatal`; [`debug` añade las trazas](troubleshooting.md) |
| `features_topic:=` | vacío | Puntos ya extraídos (`strataslam_msgs/FeatureFrame`) en lugar de la imagen en color de la cámara, como en la [simulación](../tutorials/simulation.md) |

`ros2 launch strataslam_ros strataslam.launch.py --show-args` también las lista. Si el fichero launch no tiene una opción,
ROS 2 la ignora sin decir nada: si una parece no hacer nada, comprueba aquí cómo se escribe.

## Los arranques habituales

```bash
# En vivo, en un robot sin pantalla
ros2 launch strataslam_ros strataslam.launch.py profile:=$HOME/my_robot.yaml

# Una grabación, viéndola mientras mapea
ros2 launch strataslam_ros strataslam.launch.py profile:=$HOME/my_robot.yaml bag:=my_run viewer:=true

# Dos robots en un mismo dominio de ROS: un arranque para cada uno
ros2 launch strataslam_ros strataslam.launch.py profile:=$HOME/robot1.yaml namespace:=robot1
ros2 launch strataslam_ros strataslam.launch.py profile:=$HOME/robot2.yaml namespace:=robot2
```

Para localizarse en un mapa guardado sin cambiarlo no hay opción de arranque: pon `localization_only` en el perfil, como
en [Volver a usar un mapa guardado](saved-maps.md).

## Mira también

- [Todas las opciones del perfil](profile-options.md).
- [Cómo funciona una ejecución](mapping.md): topics, servicios, guardar el mapa.
- [Ver una ejecución](viewers.md).
