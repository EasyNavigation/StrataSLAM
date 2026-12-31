---
english: 94cd3c02c465
---

# `strataslam profile`

Escribe tu perfil a partir de un rosbag2, o de lo que el robot está publicando, y lo comprueba:

```bash
strataslam profile my_bag                 # escribe my_robot.yaml
strataslam profile                        # escucha al robot en vivo
```

Lee los primeros segundos de la grabación: una larga no tarda más.

## Qué hace

1. **Busca los sensores** que puede usar: LiDAR, cámaras RGB-D, IMU, barómetro, odometría y GPS, y el marco del que
   cuelgan.
2. **Pregunta lo que ningún topic dice**: qué lleva los sensores y cómo es el sitio. Con Intro aceptas lo que propone.
3. **Dice qué deja fuera, y por qué.**
4. **Escribe el perfil y lo comprueba**, con las mismas comprobaciones que [`doctor`](doctor.md).

Con un robot que tiene dos IMU y una cámara:

```text
In the profile:
  LiDAR /front_laser/points: 3D, 10 Hz
  camera /zed2/zed_node/left/image_rect_color: with /zed2/zed_node/depth/depth_registered, 9 Hz
  IMU /imu/data: 100 Hz
  barometer /zed2/zed_node/atm_press: 9 Hz
  odometry /robotnik_base_control/odom: 50 Hz

Left out:
  IMU /zed2/zed_node/imu/data: 9 Hz, it needs 50 at least, and better 100
  IMU /imu/data_raw: /imu/data is used
```

## Lee lo que ha escrito

Es un punto de partida, no un perfil afinado. Mira estas opciones, que ningún mensaje dice con seguridad:

| Opción | Qué mirar |
| --- | --- |
| `robot.platform` | Sabe que un robot lleva ruedas por su odometría, por los marcos de las ruedas o por un topic `cmd_vel` o `joy`, y que es un dron por los topics de su autopiloto (`mavros`, `fmu`, `px4`). Si no, no puede saberlo |
| `sensors.lidar.min_range` | Tiene que dejar fuera el cuerpo del robot |
| `multifloor.floor_height_prior` | Los metros de una planta a la siguiente, si los sabes |

El resto está en [todas las opciones del perfil](profile-options.md). Sin una grabación ni un robot a mano,
[el formulario](profile-builder.md#with-a-form) escribe el mismo perfil con tus respuestas.

## Cómo elige

| | Cuál, si hay varios |
| --- | --- |
| LiDAR | El que tiene más puntos; los demás van en `extra_topics`. Un láser 2D, solo si no hay un LiDAR 3D y en un robot con ruedas |
| Cámara | Cada imagen en color con la profundidad de su mismo marco o, si no la hay, con otra de su driver: si la comprobación dice entonces `depth_registered` ✘, activa la profundidad alineada en el driver. Las que siguen a la primera van en `extra_cameras` |
| IMU | La más rápida. Al menos 50 Hz, con la gravedad en m/s^2 |
| Odometría | La de las ruedas antes que la de un LiDAR o una cámara; sin topic, la TF `odom`. Solo en un robot con ruedas |
| GPS | Uno que tenga posición |

Un sensor sin transformación hasta la base del robot se queda fuera: publícala y vuelve a ejecutar el comando.

## Las opciones

| Opción | Por defecto | Qué hace |
| --- | --- | --- |
| `bag` | en vivo | El rosbag2 que se lee |
| `--out <file>` | `my_robot.yaml` | El fichero que se escribe |
| `--platform` | se pregunta | Qué lleva los sensores: `ground`, `handheld` o `aerial` |
| `--place` | se pregunta | `floors` (varias plantas), `planar` (una planta llana) o `single` (un nivel con pendientes, o en exteriores) |
| `--seconds` | `10` | Cuánto lee de la grabación, o cuánto tiempo escucha |
| `--no-ask` | desactivada | No pregunta nada y toma lo que propondría |
| `--force` | desactivada | Escribe encima de un fichero que ya existe |

Código de salida: 0 escrito, aunque la comprobación encuentre algo que arreglar, 1 no escrito (el fichero existe, no hay
nada con lo que mapear, o `planar` sin un robot terrestre), 3 no se pudo ejecutar
(no hay rosbag, o falta cargar el entorno de ROS 2 con `source`).
