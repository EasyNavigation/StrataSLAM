---
english: 74b8004c99a5
---

# Guía de uso de StrataSLAM

StrataSLAM construye mapas 3D de edificios de varias plantas: una nube de puntos por planta y una global, sin que las
plantas se mezclen unas con otras. Funciona con una o varias cámaras RGB-D, LiDAR 3D o ambos, o con un escáner láser 2D en
un robot terrestre (un nivel cada vez, con o sin cámara). La IMU, el barómetro, una odometría externa y un receptor GNSS
son opcionales. Se configura con un único perfil YAML. Además de las nubes, un mapa tiene un mapa de ocupación por
planta para navegar (nav2) y [capas que dicen cómo es el suelo](traversability.md), con el mapa de costes según los
límites de un robot.

1. [Instalar y compilar](install.md)
2. [Escribir un perfil](profiles.md), o [hacerlo desde un rosbag](profile-command.md), y [todas las opciones que puede tener](profile-options.md)
3. [Comprobar tu montaje con `strataslam doctor`](doctor.md)
4. [Cómo funciona una ejecución](mapping.md), [todas las opciones de arranque](launch-options.md) y [cómo verla](viewers.md)
5. [Volver a usar un mapa guardado](saved-maps.md)
6. [Las herramientas](tools.md): [fuse](fusion.md), [export](export.md), [traversability](traversability.md), [eval](eval.md),
   [imu-noise](imu-noise.md), [vocab](vocabulary.md)
7. [Solución de problemas](troubleshooting.md)

¿Acabas de llegar? Los [tutoriales](../tutorials/README.md) van paso a paso.

Una marca como ADR-0072 es el número de una decisión de diseño: por qué algo funciona como funciona, con sus medidas. No
las necesitas para usar StrataSLAM.

Referencia: [formato del mapa](../data_format.md) · [decisiones de diseño](../decisions.md) · [matemáticas de Pose4](../math/pose4.md) ·
[mediciones](../benchmarks.md) · [resultados de los escenarios](../scenarios.md).
