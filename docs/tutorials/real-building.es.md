---
english: 2b388aa48140
---

# Con un LiDAR 3D: un edificio real con ascensor

Un Robotnik Summit XL, con un LiDAR 3D, recorre tres plantas de un edificio universitario, dos de ellas con la misma
distribución, y cambia de planta en ascensor. Dentro de la cabina, el LiDAR ve cuatro paredes que no se mueven: el viaje
lo miden la IMU y el barómetro. La grabación es pública
([10.5281/zenodo.24899584](https://doi.org/10.5281/zenodo.24899584), CC BY 4.0) y no tiene imágenes.

Esto es lo que tendrás al final, 19 minutos de recorrido en 14 segundos:

![Las tres plantas del edificio aparecen una encima de otra mientras el robot, un punto amarillo, recorre cada una y sube y baja en ascensor entre ellas](../media/tutorial_mapping.webp)

*Cada planta es un mapa propio (azul, naranja, verde), colocado a la altura que midieron los viajes en ascensor. Sin los
techos y con las alturas dibujadas ×2.2.*

Necesitas StrataSLAM [compilado](../user/install.md), 13 GB de disco y unos 4 GB de memoria libre.

## 1. La grabación

```bash
mkdir -p ~/summit && cd ~/summit
# 6 GB, 19 minutos de recorrido
wget https://zenodo.org/records/24899584/files/summit_20261203_113920_E4.tar
tar xf summit_20261203_113920_E4.tar
ros2 bag info summit_20261203_113920_E4
```

## 2. El perfil

Un perfil le dice a StrataSLAM qué sensores tiene el robot y en qué topics publican. Este es el de este robot, completo
([summit.yaml](summit.yaml), guárdalo como `~/summit/summit.yaml`); todo lo que no dice se queda con su valor por defecto
([todas las opciones](../user/profile-options.md)):

```yaml
strataslam: {version: 1}
robot: {platform: ground, base_frame: base_link, odom_frame: odom, map_frame: map}
sensors:
  lidar: {enabled: true, topic: /front_laser/points, type: 3d, min_range: 0.5, max_range: 50.0}
  imu: {enabled: true, topic: /imu/data, floor_changes: true}
  barometer: {enabled: true, topic: /zed2/zed_node/atm_press}
  external_odometry: {enabled: true, topic: /robotnik_base_control/odom, prior: true}
fusion: {odometry_from: auto, loop_closure_from: lidar}
# null: no se sabe la altura entre plantas
multifloor: {mode: floors, floor_height_prior: null}
output: {map_dir: "~/strataslam_maps/summit", fuse_on_save: true}
runtime: {threads: 1}
```

Compruébalo con la grabación antes de hacer el mapa. `doctor` mira los topics, su frecuencia, las transformaciones y los
relojes, y dice qué hacer con cada fila que no está bien ([doctor](../user/doctor.md)):

```bash
strataslam doctor ~/summit/summit.yaml --bag ~/summit/summit_20261203_113920_E4
```

## 3. Haz el mapa

```bash
ros2 launch strataslam_ros strataslam.launch.py profile:=$HOME/summit/summit.yaml \
    bag:=$HOME/summit/summit_20261203_113920_E4 viewer:=true
```

`viewer:=true` necesita Rerun, que se instala una sola vez ([cómo](../user/viewers.md#the-live-view-rerun)). Si no lo tienes,
quita `viewer:=true`.

Con `bag:=` se procesan todos los mensajes en orden y no se pierde ninguno, así que el mapa es el mismo en cualquier
ordenador. El visor es opcional. El registro anuncia cada cambio de planta en cuanto lo mide:

```text
IMU: mounting learned from 911 deg of turning and the accelerations: 165.8 deg from the TF, gravity scaled by 1.019; used from now on
floor transition ended: elevator 0->1 dz=3.955830
floor transition ended: elevator 1->0 dz=-4.221056
floor transition ended: elevator 0->2 dz=7.954263
floor transition ended: elevator 2->0 dz=-7.486419
save_map: 3 floor(s) fused into /home/you/strataslam_maps/summit/fused
```

La primera línea no habla de plantas: la IMU de este robot está montada girada media vuelta respecto a lo que dice su TF.
StrataSLAM lo descubrió durante el recorrido y lo corrigió.

## 4. Lo que obtienes

En `~/strataslam_maps/summit` hay una carpeta por planta y el edificio que resulta de unirlas (`fuse_on_save`):

```bash
# otra vez, a mano: muestra las alturas de las plantas y las restricciones que ha usado
strataslam fuse ~/strataslam_maps/summit
```

```text
floors:
  - floor: 0
    theta: 8.40148785865e-22
    t: [2.40974289117e-22, -3.39092501638e-22, 2.66881684109e-26]
  - floor: 1
    theta: -3.12891934786
    t: [-0.53474591548, -0.0858890428211, 4.09504462873]
  - floor: 2
    theta: -3.11819145059
    t: [-1.72332271012, 0.0148115000389, 7.75071562692]
```

Es el lugar de cada planta en el edificio: su giro (rad) y `x, y, z` (m). El marco de cada planta empieza donde el robot
la pisó por primera vez, por eso aquí las dos de arriba están giradas.

Las dos primeras plantas están a 3.92 m una de otra, medidos en la escalera, y hasta la tercera hay los mismos escalones:
3.92 y 7.84 m, frente a los 4.10 y 7.75 m de aquí.

[![Las tres plantas del edificio, una encima de otra, cada una de un color, con el camino del robot por ellas](../media/maps_3d/building.jpg)](../media/maps_3d/index.html?map=building){ .strata-3d }

*El edificio que obtienes. Separa las plantas para ver cada una, y compara cómo las dejó la odometría con cómo las deja
`fuse`.*

| Fichero | Qué es |
|---|---|
| `floor_<k>/floor_cloud.pcd` | la nube de puntos de la planta; cada punto dice qué fotograma clave lo vio, cuántos lo vieron y desde qué distancia |
| `floor_<k>/occupancy.pgm`, `.yaml` | el mapa de ocupación de la planta, para Nav2 |
| `transitions.yaml` | los viajes en ascensor: de qué planta a cuál, su altura y en qué punto de cada planta |
| `fused/global_cloud.pcd` | el edificio |
| `fused/fusion_report.yaml` | cómo se colocó cada planta y con qué seguridad |

Todos los ficheros se describen en el [formato del mapa](../data_format.md). Siguiente:
[volver a este edificio](localize.md) con la grabación de otro recorrido.

## Con tu propio robot

Esto es una versión corta de [Mapear en vivo, con tu robot](live.md). Copia la [plantilla](https://github.com/EasyNavigation/StrataSLAM/tree/main/strataslam_ros/profiles) que más se le parezca,
cambia los topics y los marcos, y ejecuta `doctor` hasta que todas las filas estén bien. Lo que más importa para las
plantas:

- **Un ascensor** necesita una IMU o un barómetro; con los dos, cada uno cubre al otro. Quédate quieto en la cabina.
- **Las escaleras y las rampas** necesitan una odometría que no se corte: un LiDAR 3D, o una cámara con luz.
- **La gente que camina junto al robot** todo el recorrido frena la odometría de un LiDAR. Que vaya detrás o lejos, o pon
  `sensors.lidar.drop_moving: true`, que gasta más CPU ([por qué](../user/profile-options.md#sensorslidar)).
- **Empieza en reposo** uno o dos segundos: así se nivela el mapa y se mide el sesgo del giroscopio.
