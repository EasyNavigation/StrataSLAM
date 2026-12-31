---
english: 2810b75d6541
hide:
  - navigation
  - toc
---

<div class="strata-hero" markdown>
![Logotipo de StrataSLAM](media/logo.png)

# StrataSLAM

<p class="strata-tagline">SLAM 3D abierto de varias plantas para ROS 2: <strong>una nube de puntos por planta y una global,
sin que las plantas se mezclen unas con otras.</strong></p>

[Empezar](user/install.md){ .md-button .md-button--primary }
[Tutoriales](tutorials/README.md){ .md-button }
[Guía de uso](user/README.md){ .md-button }
[GitHub](https://github.com/EasyNavigation/StrataSLAM){ .md-button }
</div>

<div class="strata-band"></div>

Cuando un robot cambia de planta (ascensor, escaleras, rampa, dron), los sistemas de SLAM pierden la altura (la cabina
del ascensor se mueve con el sensor), cierran bucles falsos entre plantas que parecen iguales o reinician el origen en
una escalera a oscuras. StrataSLAM guarda **un submapa por planta**, detecta y clasifica cada transición, y al terminar
une las plantas con las restricciones de las transiciones, el barómetro, las anclas estructurales y un valor previo
de la altura entre plantas.

![Un edificio de tres plantas mapeado por un robot terrestre, después de `strataslam fuse`, coloreado por altura en el visor Rerun de StrataSLAM](media/rerun_height.jpg)

[![Tres plantas de un edificio a su altura real dentro de su contorno, sobre una foto aérea, cada una de su color, con el recorrido del robot por ellas y el ascensor que las une](media/building_3d.jpg)](media/building_3d/index.html){ .strata-3d }

*Tres plantas mapeadas por un robot terrestre, a su altura real, sobre una foto aérea. Los contornos y el número de
plantas del edificio son los del catastro; su altura es aproximada. [Abre la vista 3D en su propia página](media/building_3d/index.html).
Foto aérea: PNOA, CC BY 4.0 [scne.es](https://www.scne.es). Contornos de los edificios: Dirección General del Catastro.*

## Qué hace

<div class="grid cards" markdown>

-   **Tus sensores**

    Una o varias cámaras RGB-D, LiDAR 3D o ambos, o un escáner láser 2D en un robot terrestre. La IMU, el barómetro,
    la odometría de ruedas y el receptor GNSS son opcionales. Robots terrestres, equipos llevados a mano y drones.

-   **Un solo perfil YAML**

    Copia la plantilla de tu tipo de robot y pon sus topics y marcos: [perfiles](user/profiles.md).
    O [deja que te lo hagan](user/profile-builder.md), desde un rosbag o con un formulario.

-   **`strataslam doctor`**

    Comprueba los topics, las frecuencias, la TF y la sincronización con lo que dice el perfil, antes de mapear:
    [doctor](user/doctor.md).

-   **Las plantas, unidas al terminar**

    `strataslam fuse` coloca las plantas, aunque no tengan nada visible en común, en un grupo de cuatro grados de
    libertad alineado con la gravedad: [fusión](user/fusion.md).

-   **Para navegar**

    `map -> floor_<k> -> odom` (REP-105) para Nav2 o EasyNav mientras mapea, y un mapa de ocupación por planta que se
    guarda con el mapa: [navega con él](tutorials/navigate.md). O el edificio entero como un solo
    [NavMap](tutorials/navmap.md).

-   **Por dónde puede ir tu robot**

    Dale los límites de tu robot y cada planta vendrá con su mapa de costes: bordillos, pendientes, mesas bajas y
    huecos de escalera: [transitabilidad](user/traversability.md).

-   **Situado en la Tierra**

    Con un receptor GNSS el mapa obtiene su latitud, longitud y rumbo, tiene mucha menos deriva en exteriores y dice
    dónde se puede confiar en el receptor: [GNSS](tutorials/gnss.md).

-   **Vistas en vivo**

    Su propio visor Rerun, o RViz2 y PlotJuggler con las configuraciones que trae:
    [ver una ejecución](user/viewers.md).

</div>

## Inicio rápido

```bash
# ROS 2 Jazzy (Ubuntu 24.04) o Lyrical (Ubuntu 26.04: pon lyrical donde dice jazzy).
mkdir -p ~/strataslam_ws/src && cd ~/strataslam_ws/src
git clone https://github.com/EasyNavigation/StrataSLAM.git && cd ..
source /opt/ros/jazzy/setup.bash
src/StrataSLAM/scripts/install_deps.sh ros
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
strataslam --help
```

¿No tienes un sensor a mano? [Un primer mapa, de principio a fin](tutorials/simulation.md)
mapea un edificio simulado de dos plantas desde un rosbag que escribe el simulador. O
[mapea uno real](tutorials/real-building.md), con tres plantas y un ascensor, desde una grabación pública.

Con un robot ([paso a paso](tutorials/live.md)) o con un rosbag grabado:

```bash
# --bag my_run para un rosbag grabado
strataslam doctor ~/my_robot.yaml
# bag:=my_run; viewer:=true necesita Rerun (mira Instalar)
ros2 launch strataslam_ros strataslam.launch.py profile:=$HOME/my_robot.yaml viewer:=true
# une las plantas en un solo edificio
strataslam fuse ~/strataslam_maps/<run>
```

![El visor Rerun durante una ejecución, en la segunda de las plantas de un edificio: el mapa 3D, la vista desde arriba, la línea de altura, la IMU, el registro y la imagen de la cámara con su profundidad](media/rerun_live.jpg)

## Versiones

Esta web describe la rama `main`, que es la que descargan los comandos de arriba. Lo que trae cada versión, y lo nuevo
desde la última, está en el [registro de cambios](https://github.com/EasyNavigation/StrataSLAM/blob/main/CHANGELOG.md).

## Cómo citarlo

Archivado en Zenodo: [10.5281/zenodo.24682464](https://doi.org/10.5281/zenodo.24682464) (todas las versiones; cada una
tiene allí también su propio DOI). Los metadatos de la cita están en
[CITATION.cff](https://github.com/EasyNavigation/StrataSLAM/blob/main/CITATION.cff).

Este trabajo forma parte del proyecto AURORAS (PID2024-161761OB-C22), financiado por MICIU/AEI/10.13039/501100011033.
