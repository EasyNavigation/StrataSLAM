---
english: 642d2f6d070c
---

# Mapear en vivo, con tu robot

El robot se mueve y el mapa crece en tu pantalla. Es igual que con una grabación, con una diferencia: lo que el ordenador
no procesa a tiempo se pierde. Por eso en esta página también se graba todo, para poder repetir el mapa después.

![La vista en vivo durante una ejecución: el edificio en 3D, la vista desde arriba, la altura a lo largo del tiempo, la IMU, el registro y la cámara](../media/rerun_live.jpg)

*La vista en vivo. [Qué enseña cada parte](../user/viewers.md).*

Necesitas StrataSLAM [compilado](../user/install.md) en el ordenador del robot, y los drivers de sus sensores en marcha.

## 1. Mira lo que publica el robot

```bash
ros2 topic list -t                                   # los sensores, con sus tipos
ros2 topic hz /points                                # ¿publica?, ¿a qué frecuencia?
ros2 topic echo /points --field header.frame_id --once
ros2 run tf2_ros tf2_echo base_link <that frame>     # ¿se conoce el montaje del sensor?
```

Apunta tres cosas de cada sensor: su topic, su marco y que el último comando muestra una transformación. Si no la
muestra, publícala con la descripción del robot o con `static_transform_publisher`.

## 2. Escribe el perfil

`strataslam profile` [lo escribe a partir de lo que publica el robot](../user/profile-command.md). O copia la plantilla
[más parecida a tu robot](../user/profiles.md) y cambia los topics y los marcos. Para un robot terrestre con un LiDAR,
una IMU y la odometría de sus ruedas, basta con esto:

```yaml
strataslam: {version: 1}
robot: {platform: ground, base_frame: base_link}
sensors:
  lidar: {topic: /points}
  imu: {topic: /imu/data}
  external_odometry: {topic: /odom, prior: true}
# null: no sabes la altura entre plantas
multifloor: {mode: floors, floor_height_prior: null}
output: {map_dir: "~/strataslam_maps/{date}_{time}", fuse_on_save: true}
```

## 3. Compruébalo, con el robot quieto

```bash
strataslam doctor profile.yaml
```

No sigas si hay una fila con ✘. La mayoría de los mapas malos son una transformación, un reloj o un topic que ya estaba
mal aquí: [cómo arreglar cada uno](../user/doctor.md).

## 4. Arranca

Tres terminales:

```bash
# 1. La grabación, para poder repetir el mapa: los topics del perfil y las transformaciones
ros2 bag record -o my_building /points /imu/data /odom /tf /tf_static

# 2. StrataSLAM. Quita viewer:=true en un robot sin pantalla
ros2 launch strataslam_ros strataslam.launch.py profile:=profile.yaml viewer:=true

# 3. Cómo va
ros2 topic echo /strataslam/floor_state
```

`viewer:=true` necesita Rerun, que se instala una sola vez ([cómo](../user/viewers.md#the-live-view-rerun)). Si no lo tienes,
quita `viewer:=true`.

## 5. Conduce

- **Quédate quieto dos segundos** al empezar: así se nivela el mapa y se mide el giroscopio.
- **Vuelve** a lugares por los que ya has pasado, mejor por el mismo camino: cada bucle quita la deriva.
- **En un ascensor**, entra, quédate quieto hasta que se abran las puertas y sal. Necesita una IMU o un barómetro.
- **En escaleras y rampas**, sigue sin paradas largas a mitad de camino. Un robot terrestre puede parar en una rampa del
  2.5 % o más. Dobla una o dos esquinas antes de una suave: ahí la IMU aprende su rumbo, y con él reconoce la rampa.
- **Gira despacio** en sitios estrechos y al cruzar puertas, sobre todo con una cámara.

En cada cambio de planta, el registro dice lo que ha medido. Compáralo con el edificio:

```text
floor transition ended: elevator 0->1 dz=3.955830
```

Si el robot cambió de planta y no salió nada, díselo tú. `-1` es una planta nueva, una por encima de aquella en la que
estaba (por debajo, con `below: true`); el número de una planta ya mapeada, esa planta:

```bash
ros2 service call /strataslam_node/mark_floor_change strataslam_msgs/srv/MarkFloorChange \
    "{transition_type: elevator, target_floor: -1, below: false}"
```

## 6. Guarda

**Ctrl+C** en el terminal del launch guarda el mapa y, con `fuse_on_save`, une sus plantas. Espera a que termine solo.
Antes de eso, en cualquier momento:

```bash
# guardar ahora y seguir
ros2 service call /strataslam_node/save_map std_srvs/srv/Trigger
# no guardar al final
ros2 service call /strataslam_node/discard_map std_srvs/srv/Trigger
```

También guarda solo cada 5 minutos, por si se acaba la batería.

## 7. Si el ordenador no ha podido seguir el ritmo

El registro y `/diagnostics` avisan de ello (`overloaded`), y el mapa tiene menos detalle. Haz el mapa desde la
grabación, donde no se pierde nada:

```bash
ros2 launch strataslam_ros strataslam.launch.py profile:=profile.yaml bag:=my_building
```

## Más de un LiDAR o una cámara, o una IMU de reserva

Son unas líneas en el perfil. Cada sensor necesita su transformación, y todos el mismo reloj:

```yaml
sensors:
  # se junta con el primero
  lidar: {topic: /front/points, extra_topics: [/rear/points]}
  # trabajan con la primera: el movimiento, los lugares y los colores
  camera:
    rgb_topic: /front/color/image_raw
    depth_topic: /front/aligned_depth_to_color/image_raw
    info_topic: /front/color/camera_info
    extra_cameras:
      - {rgb_topic: /rear/color/image_raw, depth_topic: /rear/aligned_depth_to_color/image_raw, info_topic: /rear/color/camera_info}
  # sustituye a la primera si falla
  imu: {topic: /imu/data, backup_topic: /camera/imu}
```

Si el LiDAR o la cámara principal deja de publicar, los demás siguen, y el registro lo dice.
[Todas las opciones](../user/profile-options.md).

## En un dron

Usa la plantilla `aerial_lidar_imu.yaml` (en exteriores) o `aerial_lidar_camera_imu.yaml` (dentro de un edificio), o pon
`robot.platform: aerial`. Necesita una IMU, empieza en el suelo, en reposo, y con
`multifloor.mode: floors`, como en la segunda plantilla, sus vuelos verticales entre plantas también son cambios de planta.

Siguiente: [volver al edificio](localize.md), [continuar el mapa](continue.md) o
[navegar con él](navigate.md).
