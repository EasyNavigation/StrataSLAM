---
english: d9cedd8181ed
---

# Preguntas y respuestas

## ¿Sirve para mi robot?

**¿Qué es lo mínimo que necesito?** Uno de estos: un LiDAR 3D, una cámara RGB-D o un escáner láser 2D en un robot
terrestre; y un [perfil](user/profiles.md) YAML con sus topics y marcos. No hace falta GPU.

**¿Qué debería añadir para edificios de varias plantas?** En rampas suele bastar con el LiDAR 3D de un robot terrestre.
En una escalera, un LiDAR sin más puede acumular deriva en altura: añade una IMU. En un ascensor el sensor se mueve con la
cabina y no ve moverse nada, así que hay que medir el viaje: con una IMU, con un barómetro o, mejor, con los dos. Si
llevas el equipo a mano, añade un barómetro: la altura de un equipo llevado a mano deriva tan deprisa como sube una
rampa suave, y un LiDAR 3D solo distingue una cosa de la otra donde ve paredes a varios lados.

**Mi robot tiene odometría de ruedas. ¿Ayuda?** Sí, dásela como `external_odometry` con `prior: true`. Lleva al robot
por los pasillos en los que el LiDAR no tiene delante nada a lo que agarrarse, y al pasar ante puertas de ascensor que
se deslizan delante de él.

**Mi robot camina. ¿Qué perfil uso?** `robot.platform: ground`, como para uno con ruedas. Dale también la odometría del
propio robot, como `external_odometry` con `prior: true`: en las escaleras las patas miden la altura mejor que los barridos.
En nuestras pruebas con grabaciones públicas de un ANYmal, con un LiDAR 3D y una IMU, por rampas y varios tramos de escalera,
las alturas salieron así con un error de 0.1-0.3 m. Una planta a la que se vuelve por un camino que el robot no había visto
puede salir repetida: `strataslam fuse` propone unir las dos.

**¿Y con una sola planta?** Funciona como cualquier SLAM 3D. Pon `multifloor.mode: single` y nunca buscará otra.

**¿Dos LiDAR, varias cámaras o una IMU de reserva?** `sensors.lidar.extra_topics` une más LiDAR 3D al primero;
`sensors.camera.extra_cameras` añade cámaras RGB-D que siguen el movimiento juntas, reconocen lugares y dan color al
mapa; `sensors.imu.backup_topic` sustituye a la IMU mientras está callada, congelada o saturada. Todos tienen que
compartir un mismo reloj.

## Mapear

**Mis plantas parecen iguales. ¿Se mezclarán?** Para ese caso está hecho StrataSLAM. Cada planta tiene su propio mapa, y
no se acepta ningún bucle entre dos plantas que ha distinguido. Lo que puede fallar es no detectar el propio cambio,
como en una rampa más suave que el 1.5 % (3 % sin IMU o a mano): mira las [limitaciones conocidas](user/troubleshooting.md) y
marca el cambio a mano con `~/mark_floor_change`.

**¿En vivo o desde un rosbag?** Las dos cosas. Con `bag:=` se procesan todos los mensajes y no se pierde ninguno, así
que el mapa no depende de lo rápido que sea el ordenador. Graba un rosbag de tus primeras ejecuciones: podrás volver a
mapearlo con otro perfil.

**¿Y si el ordenador se queda sin corriente?** Una ejecución en vivo se guarda cada 5 minutos
(`output.autosave_period_s`).

**¿Puedo seguir con un mapa otro día?** Sí: `output.load_map` [lo continúa](user/saved-maps.md#continuing-a-saved-map).
Con `output.localization_only` el robot [se localiza en él](tutorials/localize.md) y el mapa no cambia.

**El mapa está mal. ¿Por dónde empiezo?** Por `strataslam doctor`: la mayoría de los mapas malos se deben a una
transformación, un reloj o un topic que no es lo que dice el perfil. Después, por la [solución de
problemas](user/troubleshooting.md), que va de lo que ves a su causa.

## Usar el mapa

**¿Qué obtengo?** Una nube por planta y otra del edificio (PCD), un mapa de ocupación 2D por planta para Nav2, cada
cambio de planta con su tipo, su altura y su lugar en los dos planos, y la trayectoria del robot. Los ficheros se
describen en el [formato del mapa](data_format.md).

**¿Funciona con Nav2?** Sí, planta a planta: [navega con el mapa](tutorials/navigate.md). No llama al ascensor ni
planifica una ruta entre plantas.

**¿Puedo situar el mapa en la Tierra?** Con un receptor GNSS y parte del recorrido en exteriores:
[georreferenciación](tutorials/gnss.md).

**¿Sabe por dónde puede ir mi robot?** Sí: con los límites de tu robot (el escalón que sube, la pendiente, su altura),
cada planta tiene un mapa de costes para Nav2, hecho al guardar el mapa o más tarde desde cualquier mapa. Mira
[Transitabilidad](user/traversability.md).

## El proyecto

**¿En qué sistemas?** Ubuntu 24.04 con ROS 2 Jazzy y Ubuntu 26.04 con ROS 2 Lyrical. La biblioteca principal también se
compila sin ROS.

**¿Puedo usarlo en un producto?** Sí, es Apache-2.0. Las licencias de aquello de lo que depende están en
[THIRD_PARTY.md](https://github.com/EasyNavigation/StrataSLAM/blob/main/THIRD_PARTY.md).

**¿Cómo lo cito, o cómo contribuyo?** La cita está en la [página de inicio](index.md#citing). Para contribuir, abre una
pull request: [CONTRIBUTING.md](https://github.com/EasyNavigation/StrataSLAM/blob/main/CONTRIBUTING.md) dice qué
necesita.
