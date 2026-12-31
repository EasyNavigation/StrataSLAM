---
english: 952cbbaa9c43
---

# Escribir un perfil

Un perfil es un fichero YAML que dice qué sensores tiene tu robot, en qué topics, y qué hacer con ellos. Es toda la
configuración: lo que dice es lo que se ejecuta, y cada mapa guardado conserva una copia (`profile.yaml`).

Esta página te ayuda a escribir el tuyo. Para saber qué hace cada opción, si es obligatoria, qué valores admite y cuál es
su valor por defecto, mira [todas las opciones del perfil](profile-options.md).

!!! tip "¿Tienes prisa?"
    [Crea tu perfil](profile-builder.md): desde un rosbag con un solo comando, o con un formulario.

## 1. Copia la plantilla más parecida

Están en `strataslam_ros/profiles/`. Cada una tiene todas las opciones: activas si ese robot las usa y, si no,
comentadas, con su valor por defecto o, en un sensor que ese robot no tiene, con un ejemplo. Para activar un sensor,
descomenta también sus líneas: `prior: true` para una odometría con un LiDAR, `vocabulary: default` para una cámara.

| Plantilla | Para | Sensores |
| --- | --- | --- |
| `ground_lidar.yaml` | robot terrestre | LiDAR 3D |
| `ground_camera.yaml` | robot terrestre | cámara RGB-D y odometría de ruedas |
| `ground_lidar_camera_imu.yaml` | robot terrestre | LiDAR 3D, cámara RGB-D e IMU |
| `ground_lidar_camera_imu_baro.yaml` | robot terrestre en un edificio con ascensores | LiDAR 3D, cámara RGB-D, IMU, barómetro y odometría de ruedas |
| `ground_scan_camera_imu.yaml` | robot terrestre en una sola planta llana | escáner láser 2D, cámara RGB-D e IMU |
| `handheld_camera_imu.yaml` | llevado a mano | cámara RGB-D e IMU |
| `aerial_lidar_camera_imu.yaml` | dron dentro de un edificio | LiDAR 3D, cámara RGB-D e IMU |
| `aerial_lidar_imu.yaml` | dron en exteriores | LiDAR 3D e IMU |

## 2. Pon lo que es tuyo

Repasa esto en orden. Lo demás puede quedarse como está.

1. **`robot.platform`**: `ground` para un robot con ruedas o patas, `handheld` o `aerial`. Si no lo pones, es `handheld`.
2. **`robot.base_frame`**: el marco de tu robot. La TF tiene que unirlo con todos los sensores.
3. **Los topics** de cada sensor. Una sección que borras, o con `enabled: false`, es un sensor que no tienes.
4. **`multifloor.floor_height_prior`**: la altura de una planta a la siguiente si la sabes, o `null` si no la sabes.
   No lo omitas: eso significa 3 m.
5. **`multifloor.mode`**, si el lugar tiene una sola planta: `planar` si es llana, `single` si tiene pendientes.

Para un robot con LiDAR, IMU y ruedas, puede ser tan corto como este:

```yaml
strataslam: {version: 1}
robot: {platform: ground, base_frame: base_link}
sensors:
  lidar: {topic: /points}
  imu: {topic: /imu}
  external_odometry: {topic: /odom, prior: true}
multifloor: {floor_height_prior: null}
```

## 3. Compruébalo

```bash
strataslam doctor my_robot.yaml                  # con el robot encendido
strataslam doctor my_robot.yaml --bag my_bag     # o con una grabación
```

Lee el perfil, mira los topics, sus frecuencias, los relojes y las transformaciones, y dice cómo arreglar lo que está mal
([doctor](doctor.md)). Un perfil con un error no arranca: se listan todos los errores, con el nombre de la opción.

## ¿Qué sensores necesito?

| Para | Usa |
| --- | --- |
| Mapear cualquier cosa | una cámara RGB-D, un LiDAR 3D, o un escáner 2D en un robot terrestre |
| Ir en ascensor | una IMU o un barómetro; mejor, los dos |
| Subir escaleras con un LiDAR | una IMU; si va llevado a mano, también un barómetro; en un robot que camina, su propia odometría, con `prior: true` |
| Recorrer pasillos largos en los que cada metro parece igual | la odometría de ruedas, con `prior: true` |
| Tener el mapa en color | una cámara |
| Seguir el movimiento solo con cámaras, ante paredes blancas y en los giros | varias cámaras RGB-D que miren a sitios distintos |
| Situar el mapa en la Tierra y evitar su deriva en exteriores | un receptor GPS, con parte del recorrido en exteriores |

Con una cámara y un LiDAR, el LiDAR sigue el movimiento y la cámara reconoce los lugares. `fusion.loop_closure_from:
both` permite que el LiDAR también los reconozca, lo que ayuda a un robot que vuelve por un pasillo mirando al otro lado.

## Cámaras que se han probado

| Cámara | Driver y arranque | Topics | Alcance de la profundidad | IMU |
| --- | --- | --- | --- | --- |
| Intel RealSense D435i | `realsense2_camera` 4.x: `ros2 launch realsense2_camera rs_launch.py camera_namespace:=/ align_depth.enable:=true enable_gyro:=true enable_accel:=true unite_imu_method:=2` (tal como viene, el driver pone los topics bajo `/camera/camera/` y desactiva la profundidad alineada y la IMU) | `/camera/color/image_raw`<br>`/camera/aligned_depth_to_color/image_raw`<br>`/camera/color/camera_info` | de 0.3 a 6 m | `/camera/imu`, con el ruido por defecto |
| Luxonis OAK-D Lite | [oak_d_camera](https://github.com/jmguerreroh/oak_d_camera): `ros2 launch oak_d_camera camera.launch.py use_color:=true use_depth:=true use_imu:=true` (720p o menos) | `/oak/color/image`<br>`/oak/stereo/depth`<br>`/oak/color/camera_info` | de 0.4 a 6 m | `/oak/imu`, con `accel_noise_density: 1.57e-3` y `gyro_noise_density: 1.22e-4`, de su hoja de datos. Llevada a mano, `robot.base_frame: oak_base_frame` |
| Stereolabs ZED 2, en un Robotnik Summit XL | `zed_wrapper`: `ros2 launch zed_wrapper zed_camera.launch.py camera_model:=zed2 camera_name:=zed2` (sus últimas versiones dan otros nombres a los topics: míralos con `ros2 topic list`) | `/zed2/zed_node/left/image_rect_color`<br>`/zed2/zed_node/depth/depth_registered`<br>`/zed2/zed_node/left/camera_info` | de 0.3 a 8 m | La del robot |
| Orbbec Astra, en la cabeza de un PAL Tiago | El del propio robot | `/head_front_camera/rgb/image_raw`<br>`/head_front_camera/depth/image_raw`<br>`/head_front_camera/rgb/camera_info` | de 0.4 a 6 m | La del robot |
| Cuatro Intel RealSense D455, que miran hacia delante, la izquierda, la derecha y atrás | Ninguno: dos [grabaciones públicas](https://github.com/seungsang07/multi-rgbd-inertial-dataset), convertidas a ROS 2, con los `camera_info` y las TF escritos a partir de su calibración | `/camera_front/color/image_raw`<br>`/camera_front/aligned_depth_to_color/image_raw`<br>`/camera_front/color/camera_info`<br>y los mismos con `left`, `right` y `rear`, en [`extra_cameras`](profile-options.md#sensorscamera) | de 0.3 a 6 m | Una aparte, en `/imu`, con el ruido por defecto |

También se ha probado la primera Kinect de Microsoft, con las imágenes de las grabaciones públicas TUM RGB-D, leídas de sus
ficheros y no a través de ROS.

Cualquier otra cámara RGB-D funciona si su driver da la imagen en color, la profundidad alineada con ella y el
`camera_info`.

Siguiente: [comprobar tu montaje](doctor.md).
