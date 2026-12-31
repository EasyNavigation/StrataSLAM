---
english: 1504c21f8939
---

# `strataslam doctor`

Ejecútalo antes de mapear, con el robot en vivo o con un rosbag2:

```bash
strataslam doctor profile.yaml                 # escucha unos 6 s
strataslam doctor profile.yaml --bag my_bag --json
```

## Cómo se lee

Cuando todo está bien:

```text
✔ profile         valid
✔ topics          6 topic(s) publishing
✔ lidar_rate      /front_laser/points: 10.0 Hz
✔ imu_rate        /imu/data: 100.0 Hz
✔ imu_rest        |a| = 9.64 m/s^2, up = [-0.05, 0.01, 1.0]
✔ tf_chain        static transforms for lidar, imu
✔ time            stamps monotonic
✔ disk            115.4 GB free at /home/you/strataslam_maps
```

Cuando algo no lo está, la línea de debajo dice qué hacer. Aquí, un topic está mal escrito en el perfil y el marco base no
es el del robot:

```text
✘ topics            no data on: /camera/colour/camera_info
                    -> check the driver and the topic names in the profile
✘ camera_info       camera_info is missing
                    -> the driver must publish camera_info with a valid K
✘ tf_chain          base_footprint -> camera_color_optical_frame (camera) is missing; base_footprint -> imu_link (imu) is missing
                    -> publish the sensor mounting transforms (robot_state_publisher / static_transform_publisher)
```

Arregla el primer ✘ y ejecútalo otra vez: muchas veces una sola causa da varios.

Cada comprobación escribe ✔ (correcto), ⚠ (aviso) o ✘ (error) y, si no es correcta, cómo arreglarla. Código de salida:
0 todo ✔, 1 algún ⚠, 2 algún ✘, 3 el propio doctor no se ha podido ejecutar (no hay perfil, no hay rosbag o no se puede
leer).

## Las comprobaciones

| Comprobación | ✔ | ⚠ | ✘ |
| --- | --- | --- | --- |
| perfil | válido (lo valida la propia biblioteca principal, como en el arranque) | un aviso de la validación (p. ej., aéreo sin IMU), o sin validar porque `strataslam_ros` no está instalado | no válido |
| topics | todos publican (con `external_odometry.frame`, existe la TF odom -> base) | | falta alguno |
| frecuencia de la cámara | >= 15 Hz | 5-15 | < 5 |
| frecuencia del LiDAR (PointCloud2, o LaserScan con `lidar.type: 2d`) | >= 5 Hz | 2-5 | < 2 |
| frecuencia de la IMU | >= 100 Hz | 50-100 | < 50 |
| frecuencia del barómetro | >= 5 Hz | 1-5 | < 1 |
| frecuencia del GNSS (`sensors.gnss`) | >= 1 Hz | 0.2-1 | < 0.2 |
| camera_info | K válida, el tamaño coincide | distorsión no estándar, o imágenes sin rectificar | falta, K nula o NaN, o un tamaño distinto del de la imagen |
| codificación de la profundidad | 16UC1 / 32FC1 | | otra |
| profundidad alineada con el color | mismo marco | | no alineada |
| píxeles de profundidad válidos | >= 50 % | 20-50 % | < 20 % |
| desfase entre RGB y profundidad | < 10 ms | 10-30 | > 30 |
| desfase entre LiDAR y cámara | < 20 ms | 20-50 | > 50 |
| TF base -> sensor | transformación estática | pasa por articulaciones móviles (/tf): el nodo lee el montaje una sola vez, al arrancar; o sin comprobar, porque no llegó ningún mensaje de los sensores | falta |
| extrínseca LiDAR-cámara | está | | falta |
| IMU en reposo | \|a\| = 9.81 ± 0.3, +z hacia arriba en el marco base | algo desviada | eje o unidades incorrectos |
| barómetro | 80-110 kPa, poco ruido | mucho ruido, o no está en Pa (StrataSLAM lee hPa igualmente) | fuera de rango |
| tiempo | marcas de tiempo monótonas | | marcas de tiempo a cero / que van hacia atrás / en vivo, `use_sim_time` no concuerda con ellas |
| disco en `map_dir` | >= 10 GB | 2-10 | < 2 |

Con varias cámaras (`extra_cameras`), cada una de las demás tiene sus propias filas para la frecuencia, `camera_info`, la
codificación de la profundidad y el desfase entre RGB y profundidad, con su número en el nombre: `camera_rate_2`,
`camera_info_2`... Sus topics y su TF están en las filas `topics` y `tf_chain`, con los de los demás sensores.

## Cómo arreglar los fallos habituales

| Fila | Causa habitual | Qué hacer |
| --- | --- | --- |
| `topics` | Un nombre del perfil, o un driver que no está en marcha | Compáralo con `ros2 topic list` |
| `lidar_rate`, `camera_rate`, `imu_rate` | La red, o un driver configurado con una frecuencia baja | Ejecútalo en el ordenador del robot, sube la frecuencia en el driver |
| `depth_registered` | La profundidad está en su propio marco | Activa en el driver la alineación con el color (`align_depth.enable:=true` en una RealSense) |
| `tf_chain` | No hay transformación de la base al sensor | `ros2 run tf2_ros static_transform_publisher --x 0.2 --z 0.5 --frame-id base_link --child-frame-id lidar` |
| `imu_rest` | El robot se estaba moviendo, o el marco de la IMU está girado | Repítelo con el robot quieto; después comprueba la transformación de la IMU |
| `time`, los desfases | Dos ordenadores con relojes distintos | Sincronízalos (chrony, PTP), o indica el `time_offset` del sensor |

## Las opciones

| Opción | Por defecto | Qué hace |
| --- | --- | --- |
| `--bag <folder>` | en vivo | Comprueba una grabación en vez del robot |
| `--seconds` | `6` | Cuánto tiempo escucha, en vivo |
| `--json` | desactivado | Escribe el resultado para que lo lea un programa |

Una grabación larga lleva un rato: 1 minuto para una de 19 minutos y 6 GB.

## Cómo se miden los desfases

Para medir los desfases, los flujos de igual frecuencia se emparejan por índice (emparejar con la marca de tiempo más
cercana ocultaría un desfase de un periodo entero). Si uno tiene uno o dos mensajes más (al otro le faltan porque el
driver los perdió o no se grabaron), se prueban todos los desplazamientos hasta esa diferencia y se usa la mediana de
las diferencias de las parejas, para que una pérdida no parezca un desfase de un periodo. Los flujos de distinta
frecuencia se emparejan con la marca de tiempo más cercana, lo que solo da el desfase módulo el periodo más lento (100
ms para un LiDAR de 10 Hz): la fila de LiDAR y cámara lo dice, porque un desfase de un periodo entero no se puede ver en
las marcas de tiempo.
