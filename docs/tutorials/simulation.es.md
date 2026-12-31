---
english: 7d071e9e9774
---

# Un primer mapa, en simulación

La forma más rápida de ver funcionar StrataSLAM: sin sensor, sin descargas, en un par de minutos. El simulador escribe
una grabación de un edificio con dos plantas idénticas y una escalera, como la haría una RealSense llevada en la mano, y
tú haces el mapa.

![A la izquierda: las dos plantas del edificio simulado, una encima de otra, con el camino recorrido en ambas y por la escalera. A la derecha: la altura a lo largo del tiempo, comparada con la referencia](../media/docs_sim.png)

*Lo que tendrás. Dos plantas que parecen iguales siguen siendo dos plantas, y la escalera que las une mide unos 2.9 m,
cuando en el edificio simulado son 3 m.*

Necesitas StrataSLAM [compilado con ROS](../user/install.md).

## 1. La grabación

```bash
source ~/strataslam_ws/install/setup.bash
P=$(ros2 pkg prefix strataslam_ros)/share/strataslam_ros/profiles/handheld_camera_imu.yaml
ros2 run strataslam_ros strataslam_sim_export_bag S03 ~/strataslam_demo --profile $P
```

En `~/strataslam_demo` quedan el rosbag, su referencia (`trajectory.tum`) y un vocabulario visual para él.

## 2. Compruébala

```bash
strataslam doctor $P --bag ~/strataslam_demo/bag
```

```text
✔ profile           valid
✔ topics            4 topic(s) publishing
✔ camera_rate       /camera/color/image_raw: 15.0 Hz
✔ camera_info       fx=228.5, 320x240, plumb_bob
✔ depth_encoding    32FC1
✔ depth_registered  depth in frame camera_color_optical_frame
✔ valid_depth       73 % of pixels in [0.3, 6] m
✔ rgb_depth_sync    0.0 ms
✔ imu_rate          /camera/imu: 200.0 Hz
✔ imu_rest          |a| = 9.80 m/s^2, up = [0.05, 0.0, 1.0]
✔ tf_chain          static transforms for camera, imu
✔ time              stamps monotonic
✔ disk              115.4 GB free at /home/you/strataslam_maps
```

Todas las filas están bien, así que la grabación y el perfil coinciden. [Qué significa cada fila](../user/doctor.md).

## 3. Haz el mapa

```bash
ros2 launch strataslam_ros strataslam.launch.py profile:=$P vocabulary:=$HOME/strataslam_demo/vocab.bin \
    features_topic:=/strataslam/features bag:=$HOME/strataslam_demo/bag
```

El simulador publica puntos característicos en vez de imágenes, y de ahí `features_topic`; con una cámara de verdad no
se pone. El registro va diciendo cada cosa según la encuentra, y termina con la carpeta del mapa:

```text
visual loop closure accepted
floor transition started
floor transition ended: stairs 0->1 dz=2.835508
save_map: /home/you/strataslam_maps/20261224_173600 (721 keyframes, 7 loop closures accepted, ...)
```

Añade `viewer:=true` para [verlo](../user/viewers.md) mientras se hace. Necesita Rerun
([cómo se instala](../user/viewers.md#the-live-view-rerun)).

## 4. Usa el mapa

```bash
# el mapa más reciente
MAP=$(ls -dt ~/strataslam_maps/*/ | head -1)
# las plantas, unidas en un solo edificio
strataslam fuse $MAP
# las nubes de puntos, en PCD
strataslam export $MAP
# por dónde puede ir un robot, para Nav2
strataslam traversability $MAP
# el error respecto a la referencia
strataslam eval $MAP --gt ~/strataslam_demo
```

`fuse` dice dónde está cada planta en el edificio: aquí la segunda queda 2.89 m por encima de la primera.

```text
floors:
  - floor: 0
    theta: 4.90897217444e-25
    t: [-1.43688693333e-25, 2.29370806398e-26, 0]
  - floor: 1
    theta: -0.00533873035583
    t: [22.3157174364, -0.0697392438749, 2.89156458435]
```

[![Las dos plantas del edificio simulado, una encima de otra, con el camino recorrido en ambas y por la escalera](../media/maps_3d/simulation.jpg)](../media/maps_3d/index.html?map=simulation){ .strata-3d }

*El resultado. Oculta una planta, o sepáralas, para ver la otra.*

Cada comando tiene [su propia página](../user/tools.md).

## La grabación como si fuera en vivo

Un robot publica sus sensores y el nodo escucha. Para ver eso en lugar de usar `bag:=`, arranca el nodo sin rosbag y
reproduce la grabación desde otro terminal:

```bash
ros2 launch strataslam_ros strataslam.launch.py profile:=$P vocabulary:=$HOME/strataslam_demo/vocab.bin \
    features_topic:=/strataslam/features
# en otro terminal
ros2 bag play ~/strataslam_demo/bag
# cuando termine
ros2 service call /strataslam_node/save_map std_srvs/srv/Trigger
```

## Otros edificios para simular

`S03` es uno de los [escenarios](../scenarios.md): `S05` y `S06` tienen ascensor, `S08` una rampa y `S15` cuatro plantas.
Sin `--profile`, el programa que escribe la grabación deja junto al rosbag el perfil propio del escenario,
`profile.yaml`, y su segunda línea es el comando con el que se hace el mapa.

Siguiente: [un edificio real](real-building.md).
