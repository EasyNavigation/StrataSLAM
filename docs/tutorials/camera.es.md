---
english: 0a04e9d8c22f
---

# Con una cámara

Una cámara RGB-D, en un robot o en la mano, basta para hacer un mapa 3D en color. Si al lado hay un escáner láser, deja
que sea el láser el que siga el movimiento: mira [con un láser 2D](laser-2d.md) o [con un LiDAR 3D](real-building.md).

[![Una oficina en color vista desde arriba: sus paredes y puertas, las mesas blancas con sus pantallas, las sillas azules y una estantería](../media/docs_office_camera.jpg)](../media/maps_3d/index.html?map=office&view=2){ .strata-3d }

*Una oficina, mapeada en dos minutos con la cámara de la cabeza de un robot Tiago y su odometría de ruedas, sin su láser.
La mitad de sus puntos están a menos de 4 cm del mapa hecho también con el láser; un tramo de pared sale dibujado dos
veces, a unos 20 cm. Se ha quitado el techo para ver el interior, y no hay suelo porque esta cámara, a 1.3 m de altura y
mirando de frente, no lo mide: inclina la tuya un poco hacia abajo si lo quieres. Ábrela en 3D para pasear por la sala y
comparar los dos mapas.*

## ¿Cuál es tu caso?

| Tienes | Plantilla | Va bien para |
| --- | --- | --- |
| Una cámara en la mano | `handheld_camera_imu.yaml` | Salas y oficinas, escaleras |
| Un robot con una cámara y odometría de ruedas | `ground_camera.yaml` | Una planta con cosas que ver en las paredes |
| Un robot con varias cámaras | `ground_camera.yaml`, y [unas líneas más](#more-than-one-camera) | Paredes blancas y giros, donde una sola cámara ve demasiado poco |

## 1. La cámara

Tiene que dar tres topics: la imagen de color, la profundidad **alineada con ella** y el `camera_info` de la cámara de
color. Con una RealSense:

```bash
ros2 launch realsense2_camera rs_launch.py camera_namespace:=/ align_depth.enable:=true \
    enable_gyro:=true enable_accel:=true unite_imu_method:=2
```

Para otras, mira [las cámaras que se han probado](../user/profiles.md#cameras-that-have-been-tested).

## 2. El perfil

=== "Cámara en la mano"

    ```yaml
    strataslam: {version: 1}
    robot: {platform: handheld, base_frame: camera_link}
    sensors:
      camera:
        rgb_topic: /camera/color/image_raw
        depth_topic: /camera/aligned_depth_to_color/image_raw
        info_topic: /camera/color/camera_info
      imu: {topic: /camera/imu}
    fusion: {vocabulary: default, colorize_cloud: true}
    multifloor: {mode: floors, floor_height_prior: null}
    ```

=== "Robot con una cámara"

    ```yaml
    strataslam: {version: 1}
    robot: {platform: ground, base_frame: base_link}
    sensors:
      camera:
        rgb_topic: /camera/color/image_raw
        depth_topic: /camera/aligned_depth_to_color/image_raw
        info_topic: /camera/color/camera_info
      external_odometry: {topic: /odom}
    fusion: {vocabulary: default, colorize_cloud: true}
    multifloor: {mode: planar}
    ```

`vocabulary: default` es lo que permite a la cámara reconocer un lugar que ya ha visto. No lo quites: sin él, el mapa no
se corrige cuando vuelves.

### Más de una cámara

Si el robot tiene más cámaras RGB-D, añádelas a la primera. Siguen el movimiento entre todas, así que basta con que una
de ellas vea algo, y todas reconocen lugares y dan color al mapa:

```yaml
sensors:
  camera:
    rgb_topic: /front/color/image_raw
    depth_topic: /front/aligned_depth_to_color/image_raw
    info_topic: /front/color/camera_info
    extra_cameras:
      - {rgb_topic: /rear/color/image_raw, depth_topic: /rear/aligned_depth_to_color/image_raw, info_topic: /rear/color/camera_info}
```

Cada una necesita su lugar en el robot en TF, bien calibrado, y todas el mismo reloj. En una grabación de interior con
cuatro cámaras alrededor del robot, el error del recorrido bajó de 12 cm solo con la delantera a 4 cm con las cuatro. Una
cámara que mide mal empeora a las demás, así que prueba antes cada una por separado: los detalles están en
[varias cámaras](../user/profile-options.md#sensorscamera).

## 3. Compruébalo

```bash
strataslam doctor profile.yaml
```

Con una cámara, fíjate sobre todo en `depth_registered`, `valid_depth` y `rgb_depth_sync`. De las demás
cámaras comprueba `camera_rate`, `camera_info`, `depth_encoding` y `rgb_depth_sync`: las de la segunda terminan en `_2`,
las de la tercera en `_3`, y así sucesivamente. Que su profundidad esté alineada con el color tienes que comprobarlo tú.

## 4. Haz el mapa

```bash
ros2 launch strataslam_ros strataslam.launch.py profile:=profile.yaml viewer:=true
```

`viewer:=true` necesita Rerun, que se instala una sola vez ([cómo](../user/viewers.md#the-live-view-rerun)). Si no lo tienes,
quita `viewer:=true`.

En el visor, muestra `colour` y oculta `floors` en el panel de la izquierda para ver el mapa con sus colores reales. La
imagen de la cámara enseña lo bien que sigue el movimiento:

![La vista en vivo, con la imagen de la cámara y sus puntos característicos abajo](../media/rerun_live.jpg)

*Los puntos en verde son los que se están siguiendo. En esta imagen el movimiento lo lleva un LiDAR: los puntos están en
cian y solo sirven para reconocer lugares.*

- **Muévete despacio**, y más despacio aún al girar.
- **Ten siempre a la vista algo con textura**, entre 0.5 y 4 m. Con una pared blanca, una ventana o una habitación a
  oscuras, la cámara se pierde.
- **Vuelve mirando hacia el mismo lado** que la primera vez: una cámara no reconoce un lugar visto desde atrás.
  Con otra que mire hacia atrás, el robot sí.
- **Las rampas** necesitan algo más que una cámara: la odometría de ruedas (`external_odometry`) o un LiDAR.
  También necesitan `multifloor.mode: floors` o `single`: `planar` las dibuja planas.
- Si se pierde, vuelve a un lugar ya mapeado y quédate quieto un momento.

**Ctrl+C** guarda el mapa.

## 5. Lo que obtienes

Los mismos ficheros que [con un LiDAR 3D](real-building.md#4-what-you-get). `floor_000/floor_cloud.pcd` tiene el color de
cada punto (campo `rgb`), y `floor_000/occupancy.pgm` es el mapa 2D para Nav2.

Para una nube de puntos más fina, como la de la imagen de arriba, añade `output: {voxel_size: 0.02}` al perfil: un punto
cada 2 cm, en vez de cada 5.

Si el mapa sale gris, ninguna imagen vio esos puntos; si sale doble, no reconoció el lugar a la vuelta: mira
[la solución de problemas](../user/troubleshooting.md), o [entrena un vocabulario](../user/vocabulary.md) de tu edificio.
