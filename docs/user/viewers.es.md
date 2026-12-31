---
english: b45261603422
---

# Ver una ejecución

| Visor | Cómo | Qué muestra |
| --- | --- | --- |
| [Rerun](#the-live-view-rerun) | `viewer:=true` | Todo: 3D, vista desde arriba, alturas, IMU, registro, cámara |
| [RViz2](#rviz2) | `rviz:=true` | 3D, vista desde arriba, cámara |
| [PlotJuggler 4](#plotjuggler) | su disposición de paneles, `wait_for_viewer:=true` | Todo |

Los tres funcionan en vivo y con `bag:=`. El mapa es el mismo con visor o sin él.

**Durante la ejecución y al final.** Mientras el robot mapea, cada planta está donde la dejó la odometría, así que las
plantas pueden verse giradas o desplazadas unas respecto a otras: para alinearlas hace falta la ejecución entera. Al
acabar un rosbag, el nodo hace lo mismo que [`strataslam fuse`](fusion.md), y los visores muestran el edificio con sus
plantas alineadas. En RViz2 y PlotJuggler es el propio mapa el que se mueve a su sitio; en Rerun se abre en una pestaña
junto al mapa en vivo, con `output.fuse_on_save: true`.

## La vista en vivo (Rerun)

```bash
# una sola vez (mira más abajo)
pip install --user --break-system-packages "rerun-sdk[numpy1]==0.45.0"
ros2 launch strataslam_ros strataslam.launch.py profile:=profile.yaml viewer:=true [bag:=/path/to/bag]
```

![El visor Rerun durante una ejecución: el edificio en 3D, la vista desde arriba, la línea de altura, la IMU, el registro y la cámara](../media/rerun_live.jpg)

*Durante la ejecución, en la segunda planta.*

![El visor Rerun al final de una ejecución: la pestaña Fused building tiene las tres plantas alineadas, y el mapa en vivo está en la pestaña de al lado](../media/rerun_fused.jpg)

*Al final, con las plantas unidas por `fuse`.*

`viewer:=true` abre una ventana de [Rerun](https://rerun.io), en vivo o desde un rosbag, con:

- **3D**: la nube de cada planta en su color y el camino recorrido, en blanco en las plantas, en cian en las
  transiciones (escaleras, rampas, un viaje en ascensor desde la planta que dejó hasta aquella a la que llegó) y en gris
  mientras el seguimiento está perdido (una transición, que no está en el mapa de ninguna planta, toma en cada extremo la
  corrección que los cierres de bucle hicieron al camino de la planta contigua, así que sale de uno y llega al otro);
  donde cada transición une dos plantas, una marca cian donde salió y otra más grande, con su tipo y su altura
  (`elevator 0→1 +3.67 m`), donde llegó (`transitions` en el panel, también en la vista desde arriba); y el robot en
  amarillo, como una chincheta de mapa: un poste vertical desde donde está hasta justo por encima de la nube mapeada
  sobre él (en cualquier planta), que permite encontrarlo desde cualquier ángulo (una bola al pie marca el sitio del
  robot), y arriba una punta de flecha plana que señala hacia dónde mira (su eje x, en la horizontal; la última dirección
  mientras mira casi recto hacia arriba o hacia abajo, un octógono antes de tener alguna), en metros como el mapa, así
  que conserva su forma con cualquier zoom; en la vista desde arriba, la misma punta de flecha con el borde oscuro; en
  magenta, lo que los sensores ven ahora mismo (el barrido del LiDAR, la profundidad de la cámara) dentro de la extensión
  del mapa, para que los puntos lejanos no muevan el encuadre, en `sensor` dentro del árbol de entidades. Es una sola
  vista 3D, para que cambiar lo que muestra no mueva la cámara, con el mapa en capas que se muestran u ocultan con el ojo
  de cada una en el panel: `floors`, cada planta en su color (visible; debajo, las plantas de una en una); `height`, la
  misma nube coloreada por altura con los colores de StrataSLAM, los de sus vídeos y su logotipo: azul (el punto más bajo
  mapeado hasta ahora), cian, verde agua y magenta (el más alto); los colores se vuelven a repartir por todo el mapa
  cuando crece más de medio metro. Y, con `fusion.colorize_cloud` y una cámara, `colour`, el mapa con los colores de la
  cámara (gris donde ninguna imagen lo vio), tal como los lleva `/strataslam/floor_cloud` (un campo `rgb`, como lo leen
  RViz y PCL). `height` y `colour` empiezan ocultas: muestra una y oculta `floors` para verla sola.
- **Top view**: el mapa desde arriba, cada planta en su color.
- **Level line** (la línea de altura): la altura del robot a lo largo del tiempo, coloreada por planta (cian en una
  transición, gris mientras el seguimiento está perdido), en una sola línea: cada tramo llega hasta la primera pose del
  siguiente, así que el cian de un viaje en ascensor sube hasta la planta en la que acaba. Con un barómetro, su altura
  filtrada es una línea magenta, alineada con la altura del robot en su primera lectura: en cada transición muestra si el
  barómetro coincide con la odometría, y en una planta, cuánto deriva.
- **IMU angular velocity** e **IMU acceleration** (la velocidad angular y la aceleración de la IMU), debajo de la línea
  de altura cuando la IMU está activada: x, y, z (rojo, verde, azul) en el marco de la IMU, de `/strataslam/imu`, como
  medias de 50 ms. Igual que la línea de altura, las gráficas muestran la ejecución entera desde el principio y se
  amplían a medida que avanza, así que el empujón de un ascensor o un giro siguen a la vista.
- **Log**: el registro del nodo (transiciones con su tipo y su cambio de altura, cierres de bucle, relocalizaciones,
  pérdidas), cuándo una transición empieza a subir o a bajar, y si la planta en la que acaba es nueva o una ya mapeada
  que se reconoce como el mismo nivel. Las plantas que *podrían* ser un mismo nivel (una deriva de la odometría en z lo
  partió) aparecen como avisos, `floors 2 and 3 could be the same level ...`: el nodo compara cada planta con las demás
  como hace `strataslam fuse`, y solo informa; confirma una pareja con `strataslam fuse --same-level 2,3`.
- **Camera** y **Depth used** (la cámara y la profundidad usada), junto al registro cuando el perfil tiene cámara
  (aparecen con su primera imagen): la imagen con sus puntos característicos, coloreados según lo que hizo el seguimiento
  con cada uno, y la imagen de profundidad tal como la usa el seguimiento (negra donde no es válida o está fuera de
  `depth_min`..`depth_max`, así que ahí no se toma ningún punto). Verde: emparejado y usado para la pose; naranja:
  emparejado pero rechazado (un valor atípico del PnP, o la imagen se perdió); rojo: sin emparejar (los más fuertes pasan
  a ser puntos de referencia en el siguiente fotograma clave); cian: la cámara no es la fuente de la odometría (odometría
  del LiDAR) y sus puntos solo sirven para los cierres de bucle. Al pasar el ratón por un punto se ve su clase. Pocos
  verdes entre muchos rojos es lo que precede a una pérdida del seguimiento: un pasillo sin textura, reflejos, paredes
  fuera de alcance. Con entrada de puntos ya extraídos (`features_topic:=`) no hay imagen, solo los puntos y la
  profundidad.

Todo se dibuja en el marco del mapa de la TF del nodo: cada planta donde la colocan sus transiciones según avanza la
ejecución, y el robot sobre el mapa optimizado mediante la corrección de los cierres de bucle (ADR-0075); el edificio ya
unido es la salida de `strataslam fuse`. Con `output.fuse_on_save: true`, una vez guardado el mapa, el edificio unido se
abre en una pestaña 3D propia, **Fused building**, con cada planta en su color, el mapa en vivo una pestaña más atrás
para comparar, y los avisos de la fusión en el registro (una transición que rechazó, un apilado que no pudo decidir:
donde ese edificio puede estar mal). El panel de la izquierda enumera lo que se dibuja, con un ojo para mostrar u
ocultar cada elemento: todas las nubes de las plantas a la vez (`floors`), una planta, el camino o el robot. La vista 3D
ocupa la mayor parte de la ventana, y el registro y las imágenes de la cámara, una fila estrecha debajo. La línea de
tiempo de abajo empieza plegada (solo sus controles de reproducción y la barra de tiempo; despliégala para ver cada
flujo) y rebobina el robot, la línea de altura y el registro; las nubes, el camino y las imágenes de la cámara muestran
su último estado (guardar cada actualización ocuparía gigabytes en una ejecución larga). Con un rosbag, el procesamiento
espera a la ventana (hasta 30 s) para que vea todas las poses, y la nube de la planta se actualiza como mucho cada
segundo (es una nube para ver: hasta 1.5 millones de puntos, con un vóxel que crece con la planta, mientras que el mapa
guardado mantiene el `voxel_size` del perfil); el mapa es el mismo que sin el visor.

La ventana dura lo que dura el launch. **Ctrl+C** la cierra junto con todo lo demás (el SLAM guarda su mapa). **Cerrar
la ventana mientras el SLAM está en marcha** pregunta qué hacer: volver a abrir el visor (también si se cierra la propia
pregunta; los caminos y las nubes de las plantas vuelven, la línea de tiempo anterior no), parar el SLAM y guardar el
mapa, o pararlo sin guardar (lo vuelve a preguntar, con las plantas y los fotogramas clave que se perderían; es el
`~/discard_map` del nodo, tras el cual un `~/save_map` explícito todavía guarda). Para mapear sin ventana, arranca sin
`viewer:=true`. **Cuando se ha procesado un rosbag**, la ventana se queda, para mirar el resultado, hasta que la cierras
o pulsas Ctrl+C. La pregunta necesita Tk (`python3-tk`, que instala `scripts/install_deps.sh ros`); sin él, cerrar la
ventana cierra solo el visor. Una ventana de Rerun que ya estuviera abierta se reutiliza y se deja abierta.

ROS 2 Jazzy trae numpy 1.x. El extra `numpy1` mantiene pyarrow, que Rerun importa, en una versión que carga con él.
`pip install -e "strataslam_tools[viewer]"` instala lo mismo.

## Otros visores: los topics

El nodo publica el edificio en tipos de mensaje estándar, para que un visor lo dibuje sin código nuestro, y el paquete
trae una configuración para RViz2 y una disposición de paneles para PlotJuggler que lo dibujan todo. Todo está en el
árbol TF del nodo (`map -> floor_<k> -> odom -> base`) y lleva la hora de los datos.
Las nubes se publican cada 5 s, y cada segundo con `viewer:=true`, `rviz:=true` o `wait_for_viewer:=true` (el parámetro
`cloud_period_s` del nodo, que pone el fichero launch).

| Topic | Tipo | Qué lleva |
| --- | --- | --- |
| `/strataslam/map_cloud` | `sensor_msgs/PointCloud2`, latched | Las nubes de todas las plantas en una sola, en `map`. Campos `x y z`, `floor` (el número de la planta, como float32) y `rgb`: el color de cada planta, el de la vista en vivo. Es una nube para ver, de 1.5 millones de puntos como mucho, que solo se construye mientras alguien escucha |
| `/strataslam/map_cloud_camera` | `PointCloud2`, latched | El mismo edificio con los colores de la cámara (`fusion.colorize_cloud`; gris donde ninguna imagen coloreó un punto), que solo se construye mientras alguien escucha |
| `/strataslam/markers` | `visualization_msgs/MarkerArray`, latched | En `map`: el camino de cada planta como una línea blanca (espacio de nombres `path`, un marcador por planta) y como una banda blanca con bordes negros (`path_band`), para que el visor dibuje la que le convenga; cada transición como una flecha vertical, hacia arriba o hacia abajo, desde donde salió hasta la altura a la que llegó (`transition`), una línea desde ahí hasta donde llegó (`transition_across`), una bola en cada extremo (`transition_ends`) y su etiqueta, `elevator 0->1 +3.71 m` (`transition_label`) |
| `/strataslam/top_view` | `MarkerArray`, latched | Los mismos caminos y transiciones, levantados por encima del edificio, para una vista desde arriba: la nube de ninguna planta los tapa |
| `/strataslam/robot` | `MarkerArray`, latched | El robot, como lo dibuja la vista en vivo: una bola donde está, un poste hasta por encima del edificio y allí una punta de flecha que señala hacia dónde mira, con un tamaño acorde al edificio (el 4 % de su lado, al menos 1.5 m) para que se vea con todo el edificio a la vista |
| `/strataslam/level` | `strataslam_msgs/LevelLine` | La línea de altura, para una gráfica: la altura del robot en la serie de la planta en la que está (`floors[k]`, una por planta encontrada), en `transition` mientras cambia de planta, y la altura del barómetro con la misma referencia |
| `/strataslam/imu` | `sensor_msgs/Imu`, best effort | La IMU que usa el SLAM, tal como llegó (también de un rosbag leído con `bag:=`, que ningún topic lleva), solo mientras alguien escucha |
| `/strataslam/transitions` | `strataslam_msgs/Transition`, latched (las últimas 100) | Un mensaje por cada transición que registra el mapa, cuando su primer fotograma clave en la planta de llegada entra en el mapa: el tipo, las dos plantas, la altura medida y sus dos extremos, cada uno en el marco de su planta |
| `/strataslam/floor_cloud`, `/strataslam/path` | `PointCloud2` (latched), `nav_msgs/Path` | Solo la planta actual, en `floor_<k>` |
| `/strataslam/floor_state` | `strataslam_msgs/FloorState` | La planta, su estado, `altitude`, si su altura se midió (`height_known`, ADR-0174), si está colocada respecto a las demás plantas (`placed`, ADR-0168, ADR-0178) y, con un barómetro, `baro_height` |
| `/strataslam/scan`, `/strataslam/depth_cloud` | `PointCloud2`, best effort | Lo que los sensores ven ahora mismo, en el marco de la odometría |
| `/strataslam/camera/keypoints_image`, `/strataslam/camera/depth_used` | `sensor_msgs/Image` | La vista de la cámara: la imagen con sus puntos característicos pintados según su uso (los colores de la vista en vivo), y la profundidad que usa el seguimiento (`16UC1`, milímetros, 0 donde no se usa) |
| `/rosout` | `rcl_interfaces/Log` | El registro del nodo: cierres de bucle, transiciones, pérdidas |

**Al acabar un rosbag** (`bag:=`) con un visor escuchando, el nodo une las plantas (`strataslam fuse`, en memoria; solo
se escribe en `<map>/fused/` con `output.fuse_on_save`) y publica el edificio una vez más tal como lo coloca la fusión:
el visor termina con las plantas alineadas. El árbol TF conserva la colocación en vivo (las plantas colocadas por sus
transiciones según avanzaba la ejecución, ADR-0139, sin el apilado por niveles ni la unión de plantas a una misma altura
que hace la fusión del mapa guardado), y los ficheros del propio mapa conservan dónde entró la odometría en cada planta
(ADR-0064). El registro dice cuál es: `the building is shown with its N floors placed by the fusion`.

## RViz2

![RViz2 con la configuración de StrataSLAM: las tres plantas de un edificio, cada una en su color, y a la izquierda la imagen de la cámara con sus puntos característicos y la profundidad que usa](../media/rviz2.jpg)

*Al acabar un rosbag: las plantas alineadas, con la vista girada para ver el edificio entero. Los dos paneles de la cámara
dicen «No Image» si el perfil no tiene cámara.*

Con el SLAM:

```bash
ros2 launch strataslam_ros strataslam.launch.py profile:=... bag:=... rviz:=true
```

abre RViz2 con la configuración del paquete, y el rosbag empieza en cuanto RViz2 escucha. Cuando el rosbag acaba, la
ventana se queda, para mirar el resultado; cerrarla termina el launch (si se cierra con el SLAM en marcha, el SLAM
sigue). Sin el SLAM: `rviz2 -d $(ros2 pkg prefix strataslam_ros)/share/strataslam_ros/config/strataslam.rviz`. Muestra el
edificio con cada planta en su color, los caminos en blanco, las transiciones en cian, el barrido actual en magenta, el
robot y, con una cámara, sus dos imágenes en paneles de la ventana, con `map` como marco fijo. El panel **Views** tiene
dos vistas guardadas, **3D** y **Top**; para la vista desde arriba marca **Top view** en Displays (los caminos por encima
del edificio). El edificio se dibuja translúcido (el `Alpha` del elemento), para que el camino se vea debajo de los
techos. **Building (camera colours)** lo dibuja con los colores de la cámara. Los topics latched necesitan que la
durabilidad del elemento sea `Transient Local`, como la tiene la configuración; un elemento añadido a mano con los
valores por defecto de RViz no muestra nada hasta el siguiente mensaje. RViz2 no dibuja gráficas ni el registro: la línea
de altura, la IMU y el registro están en la disposición de PlotJuggler.

## PlotJuggler

![PlotJuggler con la disposición de paneles de StrataSLAM: el edificio, la vista desde arriba, la línea de altura, la IMU, el registro y la cámara](../media/plotjuggler.jpg)

*Al acabar un rosbag: las plantas alineadas, con las vistas giradas para ver el edificio entero.*

PlotJuggler 4 con la disposición de paneles del paquete, en una terminal con ROS 2 y StrataSLAM cargados y en el
`ROS_DOMAIN_ID` del nodo:

```bash
plotjuggler4 -l $(ros2 pkg prefix strataslam_ros)/share/strataslam_ros/config/strataslam.pj4.xml
# en otra terminal
ros2 launch strataslam_ros strataslam.launch.py profile:=... bag:=... wait_for_viewer:=true
```

Al abrir la disposición arranca su ROS 2 Topic Subscriber con los topics del nodo, sin ningún diálogo;
`wait_for_viewer:=true` empieza el rosbag cuando un visor escucha (espera hasta 60 s; la disposición también se puede
abrir después del launch). Una sola pestaña, como la vista en vivo: el edificio en 3D con sus caminos, sus transiciones,
el barrido y el robot; una vista desde arriba; la línea de altura, cada planta en su color y las transiciones en cian,
con el barómetro en magenta (solo las plantas encontradas tienen línea); la aceleración y la velocidad angular de la IMU;
el registro; y las dos imágenes de la cámara (vacías sin cámara). Su fondo es blanco y dibuja las líneas de un píxel de
ancho: ahí el camino es la banda de `path_band`. Sus nubes son opacas: desde arriba, los caminos de la vista desde arriba
se dibujan por encima del edificio. PlotJuggler 4.2 muestra en la leyenda la ruta completa de cada curva
(`strataslam/imu/linear_acceleration/x`): una disposición no puede cambiarle el nombre. La disposición la escribe
`strataslam_ros/scripts/make_pj4_layout.py`.

## Foxglove

Foxglove lee los mismos tipos estándar, pero no se ha probado con este paquete y no se incluye ninguna disposición de
paneles para él.

Con un espacio de nombres (`namespace:=robot1`) los topics son `/robot1/strataslam/...`: las configuraciones incluidas
usan `/strataslam/...` y necesitan el prefijo.

Lo que estos visores no muestran y `viewer:=true` sí: una planta oculta o visible por separado, el edificio coloreado por
altura y la clase del punto característico que hay bajo el ratón.

Con `output.publish_tf: false` el marco `map` es de otro nodo, así que no se publica nada en `map`:
`/strataslam/map_cloud`, `map_cloud_camera`, `markers`, `top_view`, `robot` ni `level`. Las configuraciones de RViz2 y
PlotJuggler quedan entonces casi vacías: usa `viewer:=true`. La nube y el camino de la planta actual y las transiciones sí
se publican, en `floor_<k>`.
