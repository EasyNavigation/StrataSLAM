---
english: 04580270852b
---

# Con un láser 2D

El escáner láser plano que llevan muchos robots de interior basta para mapear una planta. Ve un solo corte del edificio, a
la altura a la que está: el mapa sale en dos dimensiones, como un plano de la planta. Con una cámara RGB-D al
lado, el láser sigue midiendo el movimiento, con precisión, y la cámara pone la tercera dimensión y los colores.

[![La misma oficina dos veces: a la izquierda, contornos planos de las paredes y de las patas de los muebles; a la derecha, la sala entera en color, con sus mesas, sillas, estanterías y puerta](../media/docs_office.jpg)](../media/maps_3d/index.html?map=office){ .strata-3d }

*La misma grabación de dos minutos de un robot Tiago en una oficina, mapeada solo con su láser y también con su cámara.
Se ha quitado el techo para ver el interior; falta el suelo porque ninguno de los dos sensores lo mide: la cámara está
alta y mira de frente. Ábrela en 3D para pasear por la sala y cambiar de una a otra: allí, donde estaría el suelo, está
dibujado el mapa 2D que usa Nav2.*

Es para **robots terrestres**: un barrido plano solo mide el movimiento en su propio plano. En la mano o en el aire
necesitas [una cámara](camera.md) o [un LiDAR 3D](real-building.md).

## 1. El láser

Tiene que dar un topic, un `sensor_msgs/LaserScan`, y estar montado en horizontal. Apunta el topic y comprueba que se
conoce su lugar en el robot:

```bash
ros2 topic hz /scan
ros2 topic echo /scan --field header.frame_id --once
ros2 run tf2_ros tf2_echo base_link <that frame>
```

## 2. El perfil

`type: 2d` es lo que dice que no es un LiDAR 3D:

=== "Solo láser"

    ```yaml
    strataslam: {version: 1}
    robot: {platform: ground, base_frame: base_link}
    sensors:
      lidar: {topic: /scan, type: 2d, min_range: 0.1, max_range: 10.0}
    multifloor: {mode: planar}      # un barrido plano ve un solo nivel
    ```

=== "Láser y odometría de ruedas"

    ```yaml
    strataslam: {version: 1}
    robot: {platform: ground, base_frame: base_link}
    sensors:
      lidar: {topic: /scan, type: 2d, min_range: 0.1, max_range: 10.0}
      external_odometry: {topic: /odom, prior: true}
    multifloor: {mode: planar}
    ```

=== "Láser y cámara"

    ```yaml
    strataslam: {version: 1}
    robot: {platform: ground, base_frame: base_link}
    sensors:
      lidar: {topic: /scan, type: 2d, min_range: 0.1, max_range: 10.0}
      camera:
        rgb_topic: /camera/color/image_raw
        depth_topic: /camera/aligned_depth_to_color/image_raw
        info_topic: /camera/color/camera_info
    fusion: {vocabulary: default, colorize_cloud: true}
    multifloor: {mode: planar}
    ```

- `min_range` tiene que pasar del propio cuerpo del robot, y `max_range` es el del escáner.
- **Los pasillos largos** necesitan la odometría de ruedas o la cámara: dos paredes paralelas no dicen cuánto ha avanzado
  el robot entre ellas.
- Con una cámara, `vocabulary: default` es lo que le permite reconocer un lugar que ya ha visto. Los tres topics que
  necesita están en [el tutorial de la cámara](camera.md#1-the-camera).

Hay una plantilla con todo comentado, `ground_scan_camera_imu.yaml`, y
[un formulario que escribe el perfil](../user/profile-builder.md#with-a-form).

## 3. Compruébalo y haz el mapa

```bash
strataslam doctor profile.yaml
ros2 launch strataslam_ros strataslam.launch.py profile:=profile.yaml viewer:=true
```

`viewer:=true` necesita Rerun, que se instala una sola vez ([cómo](../user/viewers.md#the-live-view-rerun)). Si no lo tienes,
quita `viewer:=true`.

Vuelve al punto de partida antes de terminar: ver otra vez ese lugar es lo que endereza el mapa. **Ctrl+C** lo guarda.
Todo lo demás sobre conducir y guardar está en [Mapear en vivo](live.md#5-drive).

## 4. Lo que obtienes

| Fichero | Solo con el láser | Con la cámara |
| --- | --- | --- |
| `floor_000/occupancy.pgm`, `.yaml` | el mapa 2D, para Nav2, a la altura del láser | también los tableros de las mesas, por debajo de los cuales pasa el láser |
| `floor_000/floor_cloud.pcd` | un corte | la sala en 3D, con el color de cada punto |

Los demás ficheros son los mismos que
[con un LiDAR 3D](real-building.md#4-what-you-get).

## Más de una planta

Un láser plano no ve que el robot ha cambiado de planta. Solo se lo puede decir un barómetro o, en un
ascensor, una IMU con `floor_changes: true`: añade uno de los dos, y pon
`multifloor: {mode: floors, floor_height_prior: null}`. Para edificios con ascensores o rampas es mejor opción
[un LiDAR 3D](real-building.md) o [una cámara](camera.md).

Si algo no tiene buena pinta, mira [la solución de problemas](../user/troubleshooting.md).
