---
english: a6a3997dff49
---

# Mapear

Cómo funciona una ejecución, en vivo o desde una grabación. Para hacerlo paso a paso, empieza por un tutorial: [en
simulación](../tutorials/simulation.md), [una grabación de un edificio real](../tutorials/real-building.md) o [en vivo,
con tu robot](../tutorials/live.md).

```bash
strataslam doctor profile.yaml
# = ros2 launch strataslam_ros strataslam.launch.py ...
strataslam map profile.yaml --vocabulary vocab.bin
ros2 service call /strataslam_node/save_map std_srvs/srv/Trigger
```

El fichero launch valida primero el perfil con el código del propio núcleo; un perfil no válido muestra sus errores y no
arranca nada.

`strataslam map` arranca el nodo en vivo, con un perfil y, si se lo das, un vocabulario. El fichero launch admite más:
una grabación, un visor, un espacio de nombres. Están en [todas las opciones de arranque](launch-options.md).

## Topics

`/strataslam/odometry`, `/strataslam/path`, `/strataslam/floor_state` (planta, estado, tipo de transición),
`/strataslam/floor_cloud` (planta actual), `/strataslam/map_saved` (dónde se guardó el último mapa, retenido o
*latched*: de ahí saca la vista en vivo el edificio unido que enseña). El edificio entero, retenido, para cualquier
visor ([otros visores](viewers.md)): `/strataslam/map_cloud` (la nube de todas las plantas en `map`, con la planta de
cada punto), `/strataslam/transitions` (un `strataslam_msgs/Transition` por cada transición que anota el mapa) y
`/strataslam/markers` (el recorrido de cada planta y las transiciones, como marcadores). Cada mensaje lleva el tiempo
de los datos con los que se hizo, también desde un rosbag.

## Qué le llega al nodo

En vivo, el nodo recoge todos los mensajes en un hilo propio (la IMU, el barómetro y la odometría de ruedas en otro,
para que nunca esperen detrás de una nube o una imagen) y los procesa en el orden en que llegaron, así que un fotograma
clave o un cierre de bucle que tarde medio segundo no pierde nada. `/diagnostics` (`diagnostic_msgs/DiagnosticArray`,
una vez por segundo, para `rqt_runtime_monitor` o un agregador de diagnósticos) tiene, por sensor, los mensajes
recibidos, los que el nodo descartó (sobrecargado, más abajo) y los que nunca le llegaron (huecos en los sellos de
tiempo del sensor: los perdió el driver o el transporte, o al proceso del propio nodo le faltó CPU para leerlos a
tiempo). Una pérdida se dice también en el registro, y las cuentas están en el resumen de cada guardado (ADR-0123). El
nodo se suscribe a un sensor en modo fiable (*reliable*) cuando todos los que publican el topic lo son (como hace
`ros2 bag record`), y si no en *best effort*; muchos barridos perdidos con un publicador *best effort* apuntan a la
red, no al SLAM.

## Cuando la máquina es demasiado lenta

En cuanto un barrido o una imagen lleva medio segundo esperando, el nodo descarta los más antiguos de los que esperan,
de forma repartida, y busca bucles solo mientras haya tiempo para ello, para que la pose siga llegando a tiempo: hasta
que vuelve a dar abasto, el estado `slam` de `/diagnostics` avisa de que está sobrecargado. El mismo estado tiene el
retraso de la pose desde que llegó su imagen o su barrido y lo que tardan el seguimiento y las comprobaciones de
bucles. El mapa de una ejecución sobrecargada mucho tiempo tiene menos fotogramas clave y menos bucles; procesar el
rosbag grabado (`bag:=`) no descarta nada (ADR-0199).

## En qué estado está

En el mismo `/diagnostics`, un sensor está en error cuando lleva 2 s en silencio (cinco de sus periodos, si es más) o no ha hablado nunca, y en aviso
cuando el SLAM rechazó muestras suyas (congeladas, saturadas, con sellos de tiempo que retroceden; los motivos y las
cuentas están en sus valores). El estado `slam` está en error cuando se ha perdido el seguimiento, y en aviso cuando
está degradado (un pasillo sin rasgos), cuando el robot espera a relocalizarse, o cuando no se midió la altura o el
sitio de la planta.

## Lo segura que es la odometría

`/strataslam/odometry` lleva la covarianza de su pose en el marco de la odometría: lo que ha derivado desde que empezó.
Crece con la distancia, más deprisa donde los barridos no observan el movimiento, y con el tiempo que está perdida; un
cierre de bucle corrige `floor_<k> -> odom` y no la reduce. Es el ruido que supone el propio grafo del mapa, del lado
seguro. Un filtro que tenga otras odometrías (`robot_localization`) debería tomar la velocidad del mensaje, que tiene
una covarianza propia que no crece (ADR-0197).

## TF

El nodo es dueño de los marcos que están por encima de la odometría del robot, como un SLAM en la REP-105:
`map -> floor_<k> -> odom -> base_frame`. `map` (`robot.map_frame`) es la primera planta; todas las demás cuelgan de él
donde el robot entró en ellas, tal como la planta de la que venía lo tenía en su mapa corregido, altura incluida,
y todas se vuelven a colocar con sus transiciones cada vez que se anota una o se cierra un bucle (ADR-0139; `strataslam
fuse` lo afina después). `floor_<k> -> odom` lleva la corrección de la odometría que dan los cierres de
bucle (rumbo y posición), así que cambia con cada uno (ADR-0075). Una planta a la que se llega a ciegas tras un giro
que nada midió (una cámara perdida en el giro de una rampa, sin IMU) no tiene `map -> floor_<k>` hasta que la fusión o
las anclas la sitúan: el registro lo dice, y `floor_<k> -> odom` se sigue publicando (ADR-0168). Si nadie más publica
`odom -> base_frame`, lo hace el nodo, con su odometría; si lo hace el robot (odometría de ruedas), el nodo publica
`floor_<k> -> odom` como la corrección por encima de ella, y su propia odometría (`/strataslam/odometry`) va en un
marco hermano, `strataslam_odom`. El registro del arranque dice cuál de las dos cosas pasa. Si la odometría del robot
empieza después de que el nodo haya decidido (en vivo), se ve en `/tf`: desde entonces el nodo le deja
`odom -> base_frame`, publica la corrección por encima de ella, y lo dice (ADR-0124).
**Con otro localizador** que sea dueño de `map -> odom` (AMCL, el localizador de un sistema de navegación), `odom`
tendría dos padres: el nodo avisa, y `output.publish_tf: false` en el perfil hace que publique solo su propia rama
`floor_<k> -> strataslam_odom` (como `publish_tf` en RTAB-Map o `publish_to_tf` en Cartographer). Esa rama no se une a
`map` a propósito: su única unión estaría debajo de `odom`, y un marco del mundo como `floor_<k>` colgado de un marco
que deriva va contra la REP-105 (se deslizaría en `map` con la deriva de las ruedas). RViz con el marco fijo `map` la
muestra como "No transform from [floor_0]": mírala con el marco fijo `floor_0` (una segunda vista o ventana), o en el
visor (`viewer:=true`), que la dibuja aparte. Para que sea StrataSLAM quien localice a la navegación, detén el otro
localizador y deja `publish_tf: true`.
**Saltos en `map`.** `odom` no salta con las correcciones, pero el robot en `map` sí: un cierre de bucle, un camino
recorrido otra vez o un viaje en ascensor o unas escaleras que corrigen dónde está una planta (las plantas se sitúan
con todas sus transiciones, ADR-0139) lo mueven de golpe lo que se haya corregido. También lo hacen las posiciones de
un receptor GNSS, en exteriores (ADR-0230), y las paredes de una planta a la que se llegó con el rumbo perdido, como al
salir de un ascensor con el equipo en la mano, que la enderezan (ADR-0229): estos pueden ser de metros. Un controlador
que trabaja en `odom` no lo nota; un planificador o un mapa de costes en `map` sí. Al final de una ejecución el
registro dice cuánto (`output continuity: ...`: el mayor salto en una planta, su percentil 99 y el mayor donde cambió
la planta), y el mapa guardado enumera en `output_jumps.csv` cada salto de 0.05 m o 1 grado en adelante (ADR-0137).

## Visores

En *best effort* y solo el último mensaje: `/strataslam/scan` (el barrido actual del LiDAR), `/strataslam/depth_cloud`
(la imagen de profundidad actual como puntos) y `/strataslam/camera_view` (la imagen con sus puntos característicos,
coloreados según su uso). La vista de la cámara sale también como dos imágenes corrientes:
`/strataslam/camera/keypoints_image` (`rgb8`, con los puntos característicos pintados encima) y
`/strataslam/camera/depth_used` (`16UC1`, milímetros).

## Varias instancias en un mismo dominio de ROS

Cada una necesita su propio espacio de nombres: `namespace:=robot1` pone el nodo, sus topics y sus servicios bajo
`/robot1` (`/robot1/strataslam/odometry`, `/robot1/strataslam_node/save_map`). Un segundo nodo con el mismo nombre se
rechaza: muestra "another /strataslam_node is running in ROS_DOMAIN_ID ..." y su arranque termina, mientras el primero
sigue funcionando. Con `bag:=` es solo un aviso, porque los dos se limitarían a publicar en los mismos topics. Los
marcos no llevan espacio de nombres: dos robots en un mismo dominio necesitan `robot.odom_frame`/`base_frame` distintos
en sus perfiles.

## Servicios

`~/save_map`, `~/new_session`, `~/mark_floor_change` (dile que acabas de cambiar de planta, con un tipo de transición
opcional: `target_floor` es la planta a la que llegas, una ya mapeada, o -1 para una nueva, una planta más arriba, o
más abajo con `below: true`; una planta que no existe se rechaza), `~/discard_map` (no guardar el mapa cuando se pare
el nodo; un `~/save_map` explícito sí guarda). También responden mientras se procesa
un rosbag (`bag:=`). `~/save_map` durante la ejecución escribe el mapa tal como está y deja
la ejecución como estaba: un cambio de planta aún en curso (un viaje en ascensor, unas escaleras) todavía no está en
ese mapa, y el nodo dice cuántos fotogramas clave deja fuera; el mapa que se guarda cuando el nodo se para sí lo tiene.

## Plantas

El sistema nunca cierra un bucle entre dos plantas que ha distinguido. Un cambio de planta que no detecta (una rampa de
menos del 1.5 %, o de menos del 3 % sin IMU o a mano, un viaje que descarta, un sensor de altura que se queda en silencio
durante el viaje) deja dos plantas en un mismo submapa, y entonces los bucles pueden unirlas: mira las limitaciones
conocidas en [solución de problemas](troubleshooting.md). Las escaleras, las rampas, los ascensores (con un barómetro
o una IMU) y el vuelo vertical se detectan y se anotan. Sin IMU ni barómetro, un viaje en ascensor no se puede
observar: se abre una planta nueva cuando la sesión no consigue relocalizarse y la transición se anota como `unknown`;
pon anclas al unir las plantas (mira [fusión](fusion.md)). Tampoco se puede observar un cambio de planta durante una
pérdida del seguimiento de 6 s o más que ningún sensor de altura midió: no hay ninguno en el perfil, uno se quedó en
silencio en algún momento de la pérdida, o solo hay una IMU y duró demasiado. La IMU distingue una planta de la
siguiente durante unos 13 s andando a ciegas, y casi un minuto de pie o en una cabina (ADR-0281); un barómetro,
siempre. La sesión se sitúa en otra planta si su sitio basta por sí solo para verificarla, salvo que una segunda planta
se vea igual ahí, pero nunca se devuelve a la planta que dejó solo por su sitio, porque las plantas
construidas igual se ven iguales; recibe una planta propia, y el registro lo dice (ADR-0165). Con un barómetro, una
subida a pie que él no vio se toma por deriva de la odometría, no por escaleras (ADR-0090).
**Un edificio de una sola planta, sin IMU ni barómetro**: la misma regla convierte cada pérdida del seguimiento de 6 s
o más (un apagón de varios segundos, una habitación a oscuras) en una planta propia, en un edificio que solo tiene una.
Dilo en el perfil: `multifloor.mode: planar` (un robot terrestre en una planta llana) o `single` (pendientes, rampas,
una cámara llevada a mano) mantienen un solo mapa, y ahí una pérdida abre una sesión del mismo nivel, que se une con el
siguiente cierre de bucle. La odometría de ruedas (`external_odometry`) lleva la pose durante la propia pérdida.

## Sesiones

Tras perder el seguimiento empieza una sesión nueva; se vuelve a conectar a la planta con un cierre de bucle.

## Parar

Ctrl+C guarda el mapa de la ejecución en `output.map_dir`, tanto en vivo como con `bag:=`, salvo que no se haya mapeado
nada desde el último `~/save_map`. El mapa contiene cada planta en su propio marco y, en `global_cloud.pcd`, el
edificio entero tal como lo enseñaba la vista en vivo al final: cada planta donde la colocan sus transiciones.
`strataslam fuse` lo afina en `fused/global_cloud.pcd`; con `output.fuse_on_save: true` en el perfil lo hace el propio
nodo cuando guarda el mapa (los ficheros del mapa en sí se quedan como estaban), dice lo que la fusión no
pudo usar, y la vista en vivo enseña el edificio unido (ADR-0087). El mapa de ocupación de cada planta se guarda con el
mapa (`output.grid`) y, con `output.traversability`, [cómo es su suelo y el mapa de costes de tu
robot](traversability.md).

**Espera a que el launch termine solo**: primero se escribe el mapa y después los mapas de ocupación y lo demás, que en un
edificio grande puede tardar minutos. El launch le da 10 minutos al nodo.

## Guardado automático

Una ejecución en vivo tiene su mapa en memoria hasta que se para: un fallo, un cierre por falta de memoria o un corte
de luz lo perderían entero. Por eso el mapa, tal como está, se guarda también cada 5 minutos
(`output.autosave_period_s: 300`, igual que hace `~/save_map`: lo que aún no está decidido, un cambio de planta en
curso, no está en él), y una parada así pierde ese tiempo como mucho. Un guardado automático es solo el mapa: tras un
fallo, haz sus mapas de ocupación con `strataslam export --format grid`, y lo demás con `strataslam traversability` y
`strataslam fuse`. Los guardados automáticos van a una sola carpeta,
con el nombre que da `output.map_dir` cuando se escribe el primero, y el mapa que se guarda cuando el nodo se para
sustituye allí al último de ellos; un `~/save_map` durante la ejecución va a una carpeta propia, con el nombre del
momento en que se pide (la misma si `map_dir` no tiene `{time}`). Se prepara y se escribe en un hilo propio, igual que
`~/save_map` durante la ejecución: el procesado sigue, y mientras tanto el nodo ocupa más o menos el doble de su
memoria. Tras `~/discard_map` el último guardado automático se queda donde está, y el nodo dice dónde.
`autosave_period_s: 0` no guarda nunca de forma automática; con `bag:=` y con `localization_only` no hay guardado
automático (ADR-0122, ADR-0202, ADR-0217).

## Procesar un rosbag, sin el robot

```bash
ros2 launch strataslam_ros strataslam.launch.py profile:=profile.yaml bag:=/path/to/bag
```

Con `bag:=` el nodo lee el rosbag2 y procesa todos los mensajes en orden, uno detrás de otro, guarda el mapa en el
`output.map_dir` del perfil y termina. Ctrl+C lo para antes y guarda el mapa de lo procesado hasta ese momento.
Reproducir el rosbag con `ros2 bag play`, en cambio, pasa por las colas de las suscripciones: cuando el procesado va
más lento que el sensor, se descartan barridos y el resultado cambia de una ejecución a otra. Si tienes que reproducir
el rosbag (para verlo en otra herramienta), `ros2 bag play -r 0.5` va a la mitad de velocidad y le da tiempo al nodo
para todos los barridos; el nodo dice en el registro cuántos ha recibido cuando guarda el mapa. Un rosbag reproducido
con `--clock` para otros nodos que necesitan su tiempo (un filtro `robot_localization` alimentado con él) necesita
también `use_sim_time:=true` en el arranque: el nodo y el visor van entonces con el `/clock` del rosbag (si no hay
ninguno, el nodo avisa tras 5 s de mensajes). Con `bag:=` el arranque lo rechaza, porque el rosbag lo lee el propio
nodo. Desde un rosbag no hay pérdidas, y el resultado es idéntico ejecución tras ejecución sea cual sea
`runtime.threads`: la alineación de los barridos del LiDAR agrupa sus sumas de la misma forma con un hilo que con
veinte (ADR-0048), así que el mapa tampoco depende del número de núcleos de la máquina. Admite LiDAR (nubes de puntos
3D, o los barridos de un escáner 2D con `lidar.type: 2d`), cámara, IMU, barómetro, GNSS y odometría externa. Cada imagen en
color (o cada mensaje de puntos característicos con `features_topic:=`) se empareja con la imagen de profundidad del
sello de tiempo más cercano, a 25 ms como mucho, y con el último `camera_info`. Usa el `camera_info` de la cámara de
color: algunos drivers publican el de profundidad sin K, y entonces el nodo avisa y descarta las imágenes. El registro
termina con el número de mensajes, de barridos del LiDAR y de imágenes de la cámara procesados.

## Mira también

- [Ver una ejecución](viewers.md): la vista en vivo, RViz2 y PlotJuggler.
- [Continuar un mapa guardado, o localizarse en él](saved-maps.md).
- [Situar el mapa en la Tierra](../tutorials/gnss.md) con un receptor GNSS.
