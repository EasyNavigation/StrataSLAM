---
hide:
  - navigation
  - toc
---

<div class="strata-hero" markdown>
![StrataSLAM logo](media/logo.png)

# StrataSLAM

<p class="strata-tagline">Open multi-floor 3D SLAM for ROS 2: <strong>one point cloud per floor and a global one,
without the floors collapsing into each other.</strong></p>

[Get started](user/install.md){ .md-button .md-button--primary }
[Tutorials](tutorials/README.md){ .md-button }
[User guide](user/README.md){ .md-button }
[GitHub](https://github.com/EasyNavigation/StrataSLAM){ .md-button }
</div>

<div class="strata-band"></div>

When a robot changes floor (elevator, stairs, ramp, drone) SLAM systems lose the height (an elevator cabin moves
with the sensor), close false loops between identical-looking floors, or reset the origin in a dark stairwell.
StrataSLAM keeps **one submap per floor**, detects and classifies each transition, and fuses the floors offline
with the transition constraints, the barometer, structural anchors and a floor-height prior.

![A three-floor building mapped by a ground robot, after `strataslam fuse`, coloured by height in StrataSLAM's Rerun viewer](media/rerun_height.jpg)

[![Three floors of a building at their real heights inside its outline, over an aerial photo, each in its colour, with the robot's path through them and the elevator between them](media/building_3d.jpg)](media/building_3d/index.html){ .strata-3d }

*Three floors mapped by a ground robot, at their real heights, over an aerial photo. The outlines and number of floors
of the building come from the cadastre; its height is approximate. [Open the 3D view on its own page](media/building_3d/index.html).
Aerial photo: PNOA, CC BY 4.0 [scne.es](https://www.scne.es). Building outlines: Dirección General del Catastro.*

## What it does

<div class="grid cards" markdown>

-   **Your sensors**

    One or more RGB-D cameras, 3D LiDARs or both, or a 2D laser scanner on a ground robot. An IMU, a barometer,
    the wheels' odometry and a GNSS receiver are optional. Ground robots, hand-held rigs and drones.

-   **One YAML profile**

    Copy the template of your kind of robot, set its topics and frames: [profiles](user/profiles.md).
    Or [have it made](user/profile-builder.md), from a rosbag or with a form.

-   **`strataslam doctor`**

    Checks topics, rates, TF and synchronization against the profile before you map:
    [doctor](user/doctor.md).

-   **Floors fused offline**

    `strataslam fuse` places the floors, even without visual overlap, in a gravity-aligned four-degree-of-freedom
    group: [fusion](user/fusion.md).

-   **For navigation**

    `map -> floor_<k> -> odom` (REP-105) for Nav2 or EasyNav while it maps, and an occupancy grid per floor saved
    with the map: [navigate with it](tutorials/navigate.md). Or the whole building as one
    [NavMap](tutorials/navmap.md).

-   **Where your robot can go**

    Give it your robot's limits and each floor comes with its costmap: kerbs, slopes, low tables and stairwells:
    [traversability](user/traversability.md).

-   **Placed on the Earth**

    With a GNSS receiver the map gets its latitude, longitude and heading, drifts far less outdoors, and says where the
    receiver can be trusted: [GNSS](tutorials/gnss.md).

-   **Live views**

    Its own Rerun viewer, or RViz2 and PlotJuggler with the layouts that come with it:
    [watching a run](user/viewers.md).

</div>

## Quick start

```bash
# ROS 2 Jazzy (Ubuntu 24.04) or Lyrical (Ubuntu 26.04: lyrical for jazzy below).
mkdir -p ~/strataslam_ws/src && cd ~/strataslam_ws/src
git clone https://github.com/EasyNavigation/StrataSLAM.git && cd ..
source /opt/ros/jazzy/setup.bash
src/StrataSLAM/scripts/install_deps.sh ros
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
strataslam --help
```

No sensor at hand? [A first map, start to finish](tutorials/simulation.md)
maps a simulated two-storey building from a rosbag the simulator writes. Or
[map a real one](tutorials/real-building.md), three floors and an elevator, from a public recording.

With a robot ([step by step](tutorials/live.md)), or a recorded rosbag:

```bash
# --bag my_run for a recorded bag
strataslam doctor ~/my_robot.yaml
# bag:=my_run; viewer:=true needs Rerun (see Install)
ros2 launch strataslam_ros strataslam.launch.py profile:=$HOME/my_robot.yaml viewer:=true
# the floors into one building
strataslam fuse ~/strataslam_maps/<run>
```

![The Rerun viewer during a run, on the second floor of a building: the 3D map, the top view, the level line, the IMU, the log, and the camera's image with its depth](media/rerun_live.jpg)

## Versions

This site describes the `main` branch, which the commands above download. What each version brings, and what is new
since the last one, is in the [changelog](https://github.com/EasyNavigation/StrataSLAM/blob/main/CHANGELOG.md).

## Citing

Archived on Zenodo: [10.5281/zenodo.24682464](https://doi.org/10.5281/zenodo.24682464) (every version; each
release has its own DOI there too). The citation metadata are in
[CITATION.cff](https://github.com/EasyNavigation/StrataSLAM/blob/main/CITATION.cff).

This work is part of the project AURORAS (PID2024-161761OB-C22), funded by MICIU/AEI/10.13039/501100011033.
