---
english: 6acedd75454e
---

# Formato de los datos del mapa (versión 1)

Abierto y con versión; se puede leer sin StrataSLAM. `manifest.yaml` se escribe el último, así que su presencia indica un
mapa completo. Los lectores rechazan cualquier `format_version` distinto de 1. Un mapa se escribe entero en una carpeta
oculta junto a la suya (`.<name>.writing-<pid>-<n>`), se vuelca al disco y después se pone en su sitio: un mapa que se
vuelve a guardar sustituye entero al que había (se van con él sus plantas, sus nubes, `output_jumps.csv` y las carpetas
`fused/`, `export/` y `traversability/`; los demás
ficheros se conservan), y una ejecución interrumpida a la fuerza mientras escribe deja el mapa guardado antes. En una
carpeta que no está vacía y no contiene un mapa no se escribe. Los lectores (`read_map`,
`strataslam_tools.mapio.validate_map`) rechazan un mapa cuyos ficheros no concuerdan, y dicen qué
está mal: una planta con menos (o más) fotogramas clave, aristas, nubes o contenidos binarios de los que cuenta el
manifiesto, o un mapa con menos transiciones o plantas (ADR-0284; un manifiesto escrito antes de la 1.6.0 solo cuenta los
fotogramas clave), un fotograma clave repetido, un número que no es finito, un
cuaternión que no es unitario, una nube, un contenido binario o una arista de un fotograma clave que la planta no tiene,
una nube o un contenido binario cortados. Un mapa guardado a través de un enlace se escribe donde apunta el enlace. Si la
carpeta del mapa es un sistema de ficheros propio (un volumen de un contenedor, un disco montado), no se puede sustituir
de una vez: el mapa nuevo se escribe en una carpeta oculta dentro de ella y se mueve elemento a elemento, con el
manifiesto al final, y lo que una ejecución interrumpida deja a medias no se lee como un mapa; el siguiente guardado
vuelve a poner primero el mapa anterior (ADR-0214).

```
<map_dir>/
├── manifest.yaml        strataslam_version (easyslam_version en mapas de la 0.2.x), format_version, profile, calibration, transitions, georef,
│                        transition_count, floor_count, floors[{id, dir y cuántos tiene de: keyframes, edges, clouds,
│                        depth_clouds, visual, lidar, revisits, gps, unreliable, floor_cloud}]; floor_change_open: true si
│                        se guardó con el robot entre dos plantas, o perdido (ADR-0283)
├── profile.yaml         copia literal del perfil usado en la captura
├── calibration.yaml     la calibración que usó la ejecución (opcional, ADR-0102): extrínsecos (xyz, rpy_deg) y lo aprendido de la IMU
├── transitions.yaml     lista de registros de transición
├── georef.yaml          dónde está el mapa en la Tierra, según sus posiciones GNSS (opcional: una ejecución con sensors.gnss, ADR-0191)
├── global_cloud.pcd     la nube de cada planta colocada por su `placement`: el edificio como lo mostró la vista en vivo (ADR-0064)
├── output_jumps.csv     stamp_ns,from_floor,to_floor,horizontal_m,vertical_m,yaw_deg (opcional, lo escribe el nodo,
│                        ADR-0137): cada salto de 0.05 m o 1 grado o más del robot que publicó en `map`
├── floor_000/
│   ├── metadata.yaml    floor_id, gravity, ground_normal, reference_pressure_pa, sensors,
│   │                    sessions, alignment_residual_rad, altitude_m, cloud_frame, placement,
│   │                    cloud_origin, depth_origin (opcional: las posiciones de los sensores en el marco base)
│   ├── keyframes.csv    id,stamp_ns,session,x,y,z,qx,qy,qz,qw   (pose en el marco de la planta)
│   ├── revisits.csv     stamp_ns,anchor,x,y,z,qx,qy,qz,qw   (opcional, ADR-0135: donde se volvió a recorrer la ruta
│   │                    y no se añadió ningún fotograma clave, colocado por el fotograma clave `anchor`; con
│   │                    keyframes.csv, la trayectoria completa)
│   ├── edges.csv        type,from,to,measurement,info_dim,information
│   ├── gps.csv          las posiciones GNSS tomadas en la planta (opcional, ADR-0191; columnas más abajo)
│   ├── unreliable.csv   keyframe,state (opcional, ADR-0193): los fotogramas clave que la odometría siguió como `degraded` o `lost`
│   ├── clouds/<id>.pcd  nube de cada fotograma clave (PCD v0.7 binario: x y z [rgb] [intensity], float32), en el marco que dice `cloud_frame`
│   ├── depth_clouds/<id>.pcd  fotograma clave de un escáner plano con cámara: la nube de la imagen de profundidad,
│   │                    x y z [rgb], en el marco base del fotograma clave (ADR-0068)
│   ├── visual/<id>.bin  puntos característicos + descriptores (solo fotogramas clave con una observación de la cámara)
│   ├── lidar/<id>.bin   Scan Context + metadatos (solo cuando el cierre de bucle usa el LiDAR)
│   ├── floor_cloud.pcd  nube de la planta reducida por vóxeles (opcional)
│   └── occupancy.pgm    el mapa de ocupación de la planta + occupancy.yaml (map_server de nav2, trinary; opcional,
│                        `output.grid`, ADR-0193)
├── floor_001/ ...
├── export/              lo escribe `strataslam export` (opcional): las nubes (PCD o PLY) o, con `--format grid`,
│                        un mapa de ocupación por planta, floor_<k>.pgm + floor_<k>.yaml (map_server de nav2, trinary)
├── traversability/      lo escribe `strataslam traversability`, o el nodo al guardar con output.traversability (opcional)
│   ├── floor_000/       layers.yaml + <layer>.tif (TIFF float32, uno por capa) y costmap.pgm + costmap.yaml
│   └── transitions.yaml cada escalera y cada rampa: type, from, to, rise, run, mean_slope_deg, steepest_slope_deg
└── fused/               lo escribe `strataslam fuse`, o el nodo al guardar con output.fuse_on_save (opcional)
    ├── floor_transforms.yaml   T_map_floor de cada planta (Pose4: yaw, x, y, z) y su covarianza
    ├── fusion_report.yaml      restricciones usadas/rechazadas, avisos, candidatas a mismo nivel, y `map`: las plantas, los
    │                           fotogramas clave y la última marca de tiempo del mapa del que salió
    ├── georef.yaml             el mapa en la Tierra con las plantas ya unidas (con ficheros gps.csv)
    └── global_cloud.pcd        las nubes de todas las plantas en el marco del mapa (PCD binario; ADR-0039)
```

`visual/`, `lidar/`, `clouds/`, `depth_clouds/`, `revisits.csv`, `gps.csv`, `unreliable.csv`, `occupancy.pgm` y
`floor_cloud.pcd` son opcionales: un lector tiene que aceptar una planta sin ellos (un mapa de cámara + LiDAR cuyos
bucles los cierra la cámara tiene `lidar/` vacía, o no la tiene; a uno solo de LiDAR le pasa con
`visual/`).

Convenciones: unidades del SI, radianes, marcas de tiempo en nanosegundos enteros, cuaterniones como (x, y, z, w), marcos
de las plantas alineados con la gravedad (z hacia arriba).

Nubes por fotograma clave: con `cloud_frame: base` (todos los mapas escritos desde que existe el campo), una nube está en
el marco base de su fotograma clave, y la pose de este en `keyframes.csv` la coloca en el marco de la planta. Los mapas
escritos antes no tienen el campo `cloud_frame`, y eso se lee como `sensor`: sus nubes están en el marco del sensor que
las tomó (el marco óptico de la cámara o el del LiDAR), cuyo montaje el mapa no guarda. `floor_cloud.pcd` y el
`global_cloud.pcd` unido están en los marcos de la planta y del mapa en los dos casos. ADR-0062.

Nubes de profundidad (ADR-0068): una planta mapeada por un escáner plano (`lidar.type: 2d`) con cámara guarda, junto al
barrido de cada fotograma clave en `clouds/`, la imagen de profundidad más cercana a él en el tiempo, como
`depth_clouds/<id>.pcd`, en el marco base del fotograma clave y con los colores de sus píxeles; `floor_cloud.pcd` tiene
las dos. `cloud_origin` y `depth_origin`, en los metadatos, dicen dónde está el sensor de cada una en el marco base (el
origen de sus rayos, para un mapa de ocupación); los mapas escritos antes no tienen ninguno de los dos, y los lectores
tienen que aceptar una planta sin ellos. Las nubes por fotograma clave llevan `rgb` cuando el mapa se coloreó.

Fotogramas clave poco fiables (ADR-0193): `unreliable.csv` enumera los fotogramas clave de la planta que la odometría no
siguió bien, `degraded` (un registro de nubes débil, o un tramo en el que la pose la llevó la odometría del propio robot)
o `lost`; el mapa es menos seguro a su alrededor, y una ejecución que continúa el mapa los conserva así. No está cuando
no hay ninguno, ni en los mapas escritos antes de la 1.0.0. Dónde saltó el robot publicado en `map` está en
`output_jumps.csv`, en la raíz, por marca de tiempo.

Mapas de ocupación (ADR-0193): con `output.grid` (activado por defecto) el nodo escribe, junto a los ficheros de cada
planta, su mapa de ocupación tal como lo lee el map_server de nav2: `occupancy.pgm` (0 ocupado ... 254 libre, 205
desconocido) y `occupancy.yaml`, en el marco de la planta, con los puntos entre 0.05 y 2.0 m por encima de la base del
fotograma clave que los vio (entre 0.2 y 2.0 m por encima del suelo si la base va muy por encima de él; `heights`, en el
YAML, da las dos alturas usadas, medidas desde la base, ADR-0275), en celdas de 0.05 m, el mismo mapa que `strataslam export --format grid` con sus valores por
defecto (una planta cuyo mapa de ocupación necesitaría más de 1 GB para hacerse recibe celdas el doble de grandes, o más:
el YAML lo dice). `free_thresh` es 0.196: un lector toma 205 como 0.19608 ocupado, y con el 0.25 de los mapas de
ocupación escritos antes de la 1.0.0 lo que nunca se vio se carga como libre (pon 0.196 en su YAML, o vuelve a escribir
el mapa de ocupación).

Transitabilidad (ADR-0194, ADR-0219): `strataslam traversability` escribe `traversability/floor_<k>/`, en el marco de la
planta: `layers.yaml` (`resolution`, `origin` de la esquina de la celda inferior izquierda, `rows`, `cols`,
`base_above_ground` y el `file` y la `unit` de cada capa) y un TIFF float32 de una sola banda por capa, con la fila
superior en la y más alta, como en una imagen: `ground_height` (m, NaN donde no se vio suelo), `step` (m), `slope`
(grados), `roughness` (m), `clearance` (m, inf donde no se vio nada encima), `no_ground` (0/1), `driven` (m), `transient`
(0-1) y `observed_free` (0/1); en un mapa con posiciones GNSS, también `gnss_error` (m, inf donde el receptor no tenía
señal) y `gnss_trust` (0-1), NaN a más de 5 m de la ruta, y `gnss_route.csv` con los dos a lo largo de ella (`stamp_ns`,
`x`, `y`, `z`, `error_m`, `trust`; vacío donde no se conoce; ADR-0231); y `costmap.pgm` + `.yaml` para el map_server de
nav2 (trinary, como `occupancy.pgm`) con los límites del robot que se le dieron.

Campos por punto (ADR-0193): además de `x y z` (float32) y `rgb` (uint32, 0x00RRGGBB), un PCD puede llevar, por nombre,
`floor` (int32: la planta a la que pertenece un punto del `global_cloud.pcd` de la raíz o del unido), `keyframe` (uint32:
en `floor_cloud.pcd`, el fotograma clave que vio el vóxel desde más cerca), `seen` (uint16: cuántos fotogramas clave lo
vieron, con saturación) y `range` (float32: metros desde el sensor de ese fotograma clave hasta el punto). Los mapas
escritos antes de la 1.0.0 no tienen ninguno. Los lectores buscan los campos por nombre, se saltan los que no conocen y
tienen que aceptar una nube sin ninguno de ellos; no se escriben ni `COUNT` mayor que 1 ni `DATA ascii`. Una exportación
a PLY conserva solo `x y z` y los colores.

Colocación de las plantas: `placement: {theta, t: [x, y, z]}`, en `metadata.yaml`, es donde la odometría dejó la planta,
como T_map_floor (Pose4: yaw alrededor de la gravedad y una traslación) en el marco de la primera planta del mapa (cuyo
placement es cero); el `global_cloud.pcd` de la raíz son las nubes de las plantas colocadas así. Conserva la deriva de la
odometría, incluida la altura a través de un cambio sin medir: `strataslam fuse` lo refina en `fused/`, y solo lo usa
para una planta que ninguna medida enlaza con las demás. Los mapas escritos antes de que existiera el campo no tienen
`placement` ni `global_cloud.pcd` en la raíz; `placement: null` es una planta que no se colocó. ADR-0064. `placed: false`
(solo se escribe en ese caso) es una planta a la que la ejecución llegó a través de un giro que nada midió, o desde una
planta así: su `placement` es donde la dejó la odometría, con el rumbo y el sitio desconocidos, y el `global_cloud.pcd`
de la raíz no la incluye; si no está, la planta está colocada (ADR-0168, ADR-0170). `height_known: false` (solo se escribe
en ese caso) es una planta cuya altura sobre la planta 0 nada midió: abierta una planta más arriba por suposición tras un
cambio que nada midió, o a la que se llegó desde una planta así; su `altitude_m` y la altura de su `placement` son esa
suposición. Si no está, la altura se midió (ADR-0174). `not_places: [ids]` (solo se escribe cuando hay alguno) enumera
los fotogramas clave de la planta que no son un lugar: tomados en la cabina de un ascensor o a mitad de una subida, nunca
candidatos a un bucle ni a una relocalización, y una ejecución que continúa el mapa los conserva así (ADR-0179).

## GNSS: `georef.yaml` y `gps.csv` (ADR-0191)

Una ejecución con un receptor GNSS (`sensors.gnss`) sitúa el mapa en la Tierra cuando lo guarda. Antes de eso, salvo que
`correct_map` sea `false`, las posiciones del receptor corrigen la deriva del mapa mientras se hace (ADR-0230). Cada
posición se coloca en la trayectoria de la planta en la que estaba el robot (sus fotogramas clave y sus revisitas,
interpolados en el instante de la posición, separados 10 s como mucho; una posición en un hueco más largo, o anterior al
primer fotograma clave, se deja fuera), con el sitio de su antena en el robot tomado de la TF. El rumbo y el origen del
marco del mapa se ajustan a las posiciones de las plantas colocadas: RANSAC con parejas de posiciones separadas al menos
10 m, y después mínimos cuadrados ponderados con las que quedan a menos de 2 m en horizontal y 4 m en vertical (más con
un receptor peor, hasta 40 m). La
covarianza del receptor pondera unas posiciones frente a otras; los residuos dan la covarianza del resultado, ampliada
según lo parecido que es el residuo de una posición al de la anterior (los errores de un receptor duran minutos: m
posiciones cuyos residuos tienen una correlación rho cuentan como m (1 - rho) / (1 + rho), al menos 3). Un error común a
todas las posiciones de una ejecución no está incluido: los residuos no lo ven.

`georef.yaml`:

```yaml
georeferenced: true          # false: las posiciones no situaron el mapa, y `reason` dice por qué; después solo va `fixes`
origin: {latitude_deg: 40.284047, longitude_deg: -3.821489, altitude_m: 713.19}   # el origen del marco del mapa, WGS84
heading_deg: 30.05           # el eje x del mapa, en sentido antihorario desde el este, en el plano tangente en el origen
covariance: [16 numbers]     # 4x4 por filas de (rumbo rad, este m, norte m, arriba m) del origen
sigma: {heading_deg: 0.14, east_m: 0.02, north_m: 0.03, up_m: 0.01}   # sus raíces cuadradas, para leerlas
utm: {zone: 30, hemisphere: north, epsg: 32630, easting: 430168.93, northing: 4459608.13, heading_deg: 29.52}
fixes: {received: 20, on_trajectory: 20, used: 20, used_fix: 20, used_sbas: 0, used_gbas: 0}
span_m: 18.7                 # la mayor distancia entre dos posiciones usadas, en el mapa
residuals: {horizontal_median_m: 0.06, horizontal_rms_m: 0.08, horizontal_max_m: 0.25, vertical_rms_m: 0.05,
            horizontal_correlation: 0.02, vertical_correlation: 0.0}   # con la anterior (desfase uno), 0-1
```

Un punto (x, y, z) del marco del mapa está a este, norte, arriba = (x cos h - y sin h, x sin h + y cos h, z) del origen,
con h el rumbo: es el plano tangente en el origen (a un kilómetro, el suelo queda 8 cm por debajo de él).
`utm.heading_deg` es el mismo eje en la cuadrícula UTM de la zona del origen (el rumbo más la convergencia de la
cuadrícula allí). No se georreferencia con menos de 10 posiciones que concuerden, ni cuando fijan el rumbo con más de 5
grados de incertidumbre (todas las posiciones a menos de 10 m unas de otras).

`gps.csv`, una fila por posición en la trayectoria de la planta, en orden de tiempo:

| columna | |
| --- | --- |
| `stamp_ns`, `latitude_deg`, `longitude_deg`, `altitude_m` | la posición tal como se recibió (sensor_msgs/NavSatFix, WGS84) |
| `status` | -1 sin posición, 0 posición, 1 SBAS, 2 GBAS (RTK): NavSatStatus |
| `cov_ee`, `cov_en`, `cov_eu`, `cov_nn`, `cov_nu`, `cov_uu`, `covariance_known` | la covarianza del receptor (m²), y 0 cuando no dio ninguna |
| `antenna_x`, `antenna_y`, `antenna_z` | la antena en el marco base (m, de la TF) |
| `keyframe` | el fotograma clave de la planta más cercano en el tiempo |
| `x`, `y`, `z` | la antena en el marco de la planta en el instante de la posición |
| `residual_horizontal_m`, `residual_vertical_m` | la posición frente a la georreferencia (vacío cuando no hay georreferencia o la planta no está colocada) |
| `used` | 1 cuando la georreferencia la usó |

Una ejecución que continúa el mapa (`output.load_map`) vuelve a colocar las posiciones guardadas junto con las suyas en
cada guardado.

## Contenedores binarios (`visual/*.bin`, `lidar/*.bin`)

Little-endian. Cabecera: `"ESLM"` (4 bytes, del nombre anterior, easyslam) · u32 versión del formato · u32 tipo (1
visual, 2 lidar) · u64 tamaño del contenido. Contenido:

- Visual: u32 n · u32 descriptor_cols · n × (f32 x, y, response, depth) · n·descriptor_cols bytes.
- Lidar: u32 rings · u32 sectors · u32 num_points · f32 max_range · rings·sectors f32 de Scan Context (por filas) ·
  rings f32 de ring key.

Integridad: los lectores comprueban los bytes de identificación, la versión, el tipo, los tamaños declarados frente al
tamaño del fichero y el número de columnas de los ficheros CSV, y fallan con un error (nunca con un cierre inesperado ni
reservando memoria a partir de un tamaño sin comprobar). No hay suma de comprobación: un byte cambiado dentro de los
datos de un `.bin` o un `.pcd` se lee como dato. Una suma de comprobación cambiaría el formato (versión 2); hasta
entonces, copia los mapas con una herramienta que los verifique (`rsync -c`, `sha256sum`).

## Transiciones

`transitions.yaml` → `transitions:` lista de `{type, from, to, kf_before, kf_after, delta_z|null, covariance (16 valores,
4×4 por filas, orden tangente de Pose4 φ, ρx, ρy, ρz), continuous_tracking, relative|null}`. `relative` es
`[yaw, x, y, z]`: la pose de la base en `kf_after` respecto a la base en `kf_before`, en el marco continuo de la odometría
(la z, del barómetro o de la IMU en los ascensores). `delta_z` es la altura de la base en `kf_after` sobre la base en
`kf_before`; en un ascensor, `height_source` dice qué la midió, `barometer` o `imu` (no está en los demás tipos ni en los
mapas escritos antes de la 1.1.0).
`type` ∈ stairs, ramp, elevator, aerial, unknown. Una transición que perdió el seguimiento en un giro que nada midió
puede llevar `blind_point: [x, y, z]`, donde estaba el cuerpo cuando la odometría volvió a empezar, en el marco de la base
en `kf_after` alineado con la gravedad (solo yaw), y `blind_reach_m`, cuánto puede haberse alejado el cuerpo de ese punto
mientras iba a ciegas; los mapas escritos antes no tienen ninguno de los dos (ADR-0170).
Dónde está una transición en el plano (ADR-0193): `at_from: [x, y, z]`, la base en `kf_before` en el marco de la planta
`from`, y `at_to`, la base en `kf_after` en el de la planta `to`, tal como los coloca `keyframes.csv` (no están cuando el
fotograma clave no está en ninguna planta del mapa); `transit: [ids]`, los fotogramas clave tomados por el camino (en las
escaleras o en la rampa), cada uno en la planta `from` o en la `to`. Los mapas escritos antes de la 1.0.0 no tienen
ninguno de ellos.

## Aristas

`edges.csv` tiene una fila por arista: la pose del fotograma clave `to` vista desde el fotograma clave `from`.

- `type`: `odometry` (de un fotograma clave al siguiente), `bridge` (a través de una pérdida corta, o donde una sesión se
  unió a la planta) o `loop`. Un mapa con cualquier otro se rechaza.
- `measurement`: siete números separados por `;`: `x;y;z;qx;qy;qz;qw`, en metros y un cuaternión unitario.
- `info_dim`: 6.
- `information`: los 21 números del triángulo superior de la matriz de información 6x6, fila a fila, separados por `;`. En
  ella va primero la rotación, alrededor de x, y, z (rad), y luego la traslación (m), todo en el marco de `to` (el `Pose3` de
  GTSAM).

Un fotograma clave de `transitions.yaml` (`kf_before`, `kf_after`) tiene que estar en el mapa si lo está su planta. Mira el
ADR-0005 en `decisions.md`.
