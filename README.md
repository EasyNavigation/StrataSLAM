<p align="center">
  <img src="docs/media/logo.png" alt="StrataSLAM logo" width="200">
</p>

<p align="center">
  <b><a href="https://easynavigation.github.io/StrataSLAM/">Website</a></b> ·
  <a href="https://easynavigation.github.io/StrataSLAM/user/install/">Install</a> ·
  <a href="https://easynavigation.github.io/StrataSLAM/tutorials/">Tutorials</a> ·
  <a href="https://easynavigation.github.io/StrataSLAM/media/building_3d/">3D maps</a>
</p>

<p align="center">
  <a href="https://github.com/EasyNavigation/StrataSLAM/actions/workflows/core.yml"><img src="https://img.shields.io/github/actions/workflow/status/EasyNavigation/StrataSLAM/core.yml?branch=main&label=core&logo=githubactions&logoColor=white" alt="core"></a>
  <a href="https://github.com/EasyNavigation/StrataSLAM/actions/workflows/ros-jazzy.yml"><img src="https://img.shields.io/github/actions/workflow/status/EasyNavigation/StrataSLAM/ros-jazzy.yml?branch=main&label=ROS%202%20Jazzy&logo=ros&logoColor=white" alt="ROS 2 Jazzy"></a>
  <a href="https://github.com/EasyNavigation/StrataSLAM/actions/workflows/ros-lyrical.yml"><img src="https://img.shields.io/github/actions/workflow/status/EasyNavigation/StrataSLAM/ros-lyrical.yml?branch=main&label=ROS%202%20Lyrical&logo=ros&logoColor=white" alt="ROS 2 Lyrical"></a>
  <a href="https://github.com/EasyNavigation/StrataSLAM/actions/workflows/lint.yml"><img src="https://img.shields.io/github/actions/workflow/status/EasyNavigation/StrataSLAM/lint.yml?branch=main&label=lint&logo=githubactions&logoColor=white" alt="lint"></a>
  <a href="https://github.com/EasyNavigation/StrataSLAM/actions/workflows/nightly.yml"><img src="https://img.shields.io/github/actions/workflow/status/EasyNavigation/StrataSLAM/nightly.yml?branch=main&label=nightly&logo=githubactions&logoColor=white" alt="nightly"></a>
  <a href="https://codecov.io/gh/EasyNavigation/StrataSLAM"><img src="https://img.shields.io/codecov/c/github/EasyNavigation/StrataSLAM/main?label=coverage&logo=codecov&logoColor=white" alt="coverage"></a>
</p>

<p align="center">
  <a href="https://github.com/EasyNavigation/StrataSLAM/releases/latest"><img src="https://img.shields.io/github/v/release/EasyNavigation/StrataSLAM?label=release&color=2b7489" alt="latest release"></a>
  <a href="https://easynavigation.github.io/StrataSLAM/"><img src="https://img.shields.io/github/actions/workflow/status/EasyNavigation/StrataSLAM/docs.yml?branch=main&label=docs&logo=materialformkdocs&logoColor=white" alt="docs"></a>
  <a href="docs/user/install.md"><img src="https://img.shields.io/badge/ROS%202-Jazzy%20%7C%20Lyrical-22314E?logo=ros&logoColor=white" alt="ROS 2 Jazzy | Lyrical"></a>
  <img src="https://img.shields.io/badge/C%2B%2B-17-00599C?logo=cplusplus&logoColor=white" alt="C++17">
  <a href="LICENSE"><img src="https://img.shields.io/badge/license-Apache--2.0-blue" alt="License: Apache-2.0"></a>
  <a href="https://doi.org/10.5281/zenodo.24682464"><img src="https://img.shields.io/badge/DOI-10.5281%2Fzenodo.24682464-1682D4?logo=zenodo&logoColor=white" alt="DOI 10.5281/zenodo.24682464"></a>
</p>

# StrataSLAM

Open multi-floor 3D SLAM for ROS 2: **one point cloud per floor and a global one, without the floors
collapsing into each other.** One or more RGB-D cameras, 3D LiDARs or both, or a 2D laser scanner on a ground robot; IMU,
barometer, external odometry and GNSS are optional; everything is configured with one YAML profile. `strataslam doctor` checks your setup before you
map, and an offline tool fuses the floors, even without any visual overlap, in a gravity-aligned
4-degree-of-freedom group (SE(2)×ℝ).

<p align="center">
  <img src="docs/media/floors.png" width="100%" alt="The same recording of a building with three floors that look the same, in one map (the floors collapse into one) and by StrataSLAM (each floor in its own map, at its height)">
</p>

Status: **v1.5.0**. Licensed under Apache-2.0; third-party dependencies are in [THIRD_PARTY.md](THIRD_PARTY.md).

## Why

When a robot changes floor (elevator, stairs, ramp, drone) current SLAM systems lose the height (an
elevator cabin moves with the sensor), close false loops between identical-looking floors, or reset the
origin in a dark stairwell. StrataSLAM keeps **one submap per floor** (no online code path accepts a loop
between two floors it tells apart; a floor change it misses leaves two floors in one submap, see the
[known limitations](docs/user/troubleshooting.md)), detects and classifies each transition, and fuses the floors offline with the
transition constraints, the barometer, structural anchors and a floor-height prior.

## What it needs and what you get

<p align="center">
  <img src="docs/media/overview.png" width="100%" alt="It needs a 3D LiDAR, an RGB-D camera or a 2D laser scanner, and a YAML profile; an IMU, a barometer, wheel odometry and GNSS are optional. It gives a 3D map of each floor, the whole building, a 2D grid of each floor, every floor change, the robot's live pose and floor, and a map to come back with">
</p>

Give your robot's limits in the profile and each map also comes with a costmap of where it can go on each floor, kerbs,
slopes and openings included: [traversability](docs/user/traversability.md).

## Quick start

```bash
# ROS 2 Jazzy (Ubuntu 24.04) or Lyrical (Ubuntu 26.04: lyrical for jazzy below). The first build downloads
# small_gicp (pinned commit): it needs network.
mkdir -p ~/strataslam_ws/src && cd ~/strataslam_ws/src
git clone https://github.com/EasyNavigation/StrataSLAM.git && cd ..
source /opt/ros/jazzy/setup.bash
src/StrataSLAM/scripts/install_deps.sh ros          # apt: GTSAM, Eigen, yaml-cpp, OpenCV, libpng, libjpeg, pybind11, GTest
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
strataslam --help                                   # the command line: profile, doctor, map, fuse, export, eval, ...
```

**Every new terminal** needs the workspace sourced before `strataslam`, `ros2 launch strataslam_ros` or
`ros2 run strataslam_ros` (otherwise `strataslam: command not found`):

```bash
source ~/strataslam_ws/install/setup.bash          # or once: echo "source ~/strataslam_ws/install/setup.bash" >> ~/.bashrc
```

No sensor at hand? [A first map, start to finish](docs/tutorials/simulation.md)
maps a simulated two-storey building from a rosbag the simulator writes.

## Running with ROS 2

Everything is configured by one YAML profile. `strataslam profile my_bag` writes it from a recording, or from the live
robot without one ([how](docs/user/profile-command.md)). Or copy the template of your kind of robot and set its topics and frames
([profiles](docs/user/profiles.md)): `ground_camera`, `ground_lidar`,
`ground_scan_camera_imu` (a 2D laser, one flat floor), `ground_lidar_camera_imu`,
`ground_lidar_camera_imu_baro` (every sensor, elevators), `handheld_camera_imu`,
`aerial_lidar_camera_imu` or `aerial_lidar_imu` (a drone outdoors).

```bash
P=$(ros2 pkg prefix strataslam_ros)/share/strataslam_ros/profiles
cp $P/ground_lidar.yaml ~/my_robot.yaml      # then edit topics and frames
```

**Mapping with a real robot.** With the robot's drivers running:

```bash
strataslam doctor ~/my_robot.yaml            # checks topics, rates, TF and sync against the profile
ros2 launch strataslam_ros strataslam.launch.py profile:=$HOME/my_robot.yaml viewer:=true
# drive the robot around, across floors if you like; then save the map (Ctrl+C saves it too):
ros2 service call /strataslam_node/save_map std_srvs/srv/Trigger
```

**From a recorded rosbag.** Record the topics of the profile with TF, then process the bag offline: every message
in order, none dropped, so a run repeats exactly (with `runtime: {threads: 1}` bit for bit). The map is saved when the
bag ends.

```bash
ros2 bag record -o my_run /points /tf /tf_static   # the profile's topics, here ground_lidar's
strataslam doctor ~/my_robot.yaml --bag my_run
ros2 launch strataslam_ros strataslam.launch.py profile:=$HOME/my_robot.yaml bag:=my_run viewer:=true
```

**With a navigation stack.** StrataSLAM publishes `map -> floor_<k> -> odom` (REP-105), so [Nav2](https://nav2.org) or
[EasyNav](https://github.com/EasyNavigation/EasyNavigation) and RViz see the robot in `map` while it maps. If
another localizer owns `map -> odom` (AMCL), set `output.publish_tf: false` in the profile
([TF](docs/user/mapping.md#tf)).

What the node publishes: `/strataslam/odometry`, `/strataslam/path`, `/strataslam/floor_state` (current floor and
transitions), `/strataslam/floor_cloud` (the current floor's cloud), `/strataslam/map_cloud`,
`/strataslam/transitions`, `/strataslam/markers`, `/strataslam/robot` and `/strataslam/level` (the whole building,
for RViz2, Foxglove or PlotJuggler: `rviz:=true` opens RViz2 with the package's configuration, and a PlotJuggler 4
layout comes with it: [other viewers](docs/user/viewers.md)) and
`/strataslam/map_saved` (where the last map was saved); services `~/save_map`,
`~/discard_map`, `~/new_session` and `~/mark_floor_change`. `viewer:=true` needs `rerun-sdk`
([live view](docs/user/viewers.md)). Each run is saved under `~/strataslam_maps/<date>_<time>/`; afterwards:

```bash
strataslam fuse   ~/strataslam_maps/<run>        # the floors into one building (--anchors anchors.yaml if needed)
strataslam export ~/strataslam_maps/<run>        # one PCD per floor; --format ply for PLY
strataslam export ~/strataslam_maps/<run> --format grid   # an occupancy grid per floor for nav2 (PGM + YAML)
strataslam traversability ~/strataslam_maps/<run>         # where your robot can go: steps, slopes, openings, a costmap
```

The documentation, with tutorials on a public recording and answers to common questions, is at
**[easynavigation.github.io/StrataSLAM](https://easynavigation.github.io/StrataSLAM/)**. The same user guide is in
[docs/user/](docs/user/README.md), step-by-step tutorials in [docs/tutorials/](docs/tutorials/README.md), the on-disk map format in [docs/data_format.md](docs/data_format.md) and the design
decisions (and the deviations from the plan, each with its reason) in [docs/decisions.md](docs/decisions.md).

## Layout

| Directory | Contents |
| --- | --- |
| `strataslam_core/` | ROS-free C++ library: config, Pose4 and Lie-group math, frontends, place recognition, floor manager, backend, mapping, I/O, fusion, metrics |
| `strataslam_sim/` | synthetic multi-floor buildings (stairs, elevator, ramp, atrium), trajectories, sensors with exact ground truth, scenarios S01-S17, benchmarks |
| `strataslam_msgs/`, `strataslam_ros/` | messages/services, the node, launch file, example profiles, simulator-bag exporter |
| `strataslam_tools/` | Python: the `strataslam` command line, doctor, evaluation, export |

## Build and test

Installation, for users and from a clean machine: [docs/user/install.md](docs/user/install.md). For development:

```bash
# Core and simulator, no ROS needed (scripts/install_deps.sh core installs the system packages):
cmake -S superbuild -B build -DCMAKE_BUILD_TYPE=Release && cmake --build build -j4   # over 1 GB each
ctest --test-dir build --output-on-failure -j4                 # unit tests + scenarios S01-S17 (seed 42)
python3 scripts/run_seeds.py --runner build/strataslam_sim/strataslam_scenario_runner --seeds 1001-1020   # 20 seeds
# Python (lint and types as in CI), in an environment of its own:
python3 -m venv --system-site-packages ~/strataslam_venv
source ~/strataslam_venv/bin/activate
pip install -e "strataslam_tools[dev,viewer]" "numpy==1.26.4"
ruff check . && (cd strataslam_tools && mypy strataslam_tools)
STRATASLAM_SAMPLE_BIN=build/strataslam_core/strataslam_write_sample_clouds STRATASLAM_EVAL_BIN=build/strataslam_core/strataslam_eval_tool pytest strataslam_tools/tests
python3 scripts/license_audit.py --ldd build/strataslam_core/libstrataslam_core.so && python3 scripts/check_links.py
# ROS 2, from a workspace with this repository in src/:
colcon build && colcon test
# The install guide itself, in clean Docker containers:
scripts/check_install.sh core && scripts/check_install.sh ros
# Before pushing: the CI's quick checks (clang-format, clang-tidy on the changed sources, ruff, mypy, links, licences);
# --install-hook runs them before every git push
scripts/check_before_push.sh --install-hook
```

Sanitizers: `-DSTRATASLAM_ENABLE_SANITIZERS=ON`. Coverage: `-DSTRATASLAM_ENABLE_COVERAGE=ON` then
`scripts/check_coverage.py`. Lint: `run-clang-tidy -p build` (`.clang-tidy`). Benchmarks:
`build/strataslam_sim/strataslam_benchmarks`.

## Contributing

Pull requests are welcome. [CONTRIBUTING.md](CONTRIBUTING.md) says what one needs before it is merged: every commit
signed off (DCO) and every CI check green.

## Results

[docs/results.md](docs/results.md): the sixteen synthetic scenarios on 20 seeds (pass rate, mean, deviation and worst
case of every criterion, each failure with its seed), a camera-noise study, TUM RGB-D fr1/fr2 and a KITTI drive. [docs/scenarios.md](docs/scenarios.md) has the full report of every scenario on the CI seed. Both are
written by `scripts/make_results.sh` (ADR-0035). [docs/benchmarks.md](docs/benchmarks.md) has the real-data and
performance figures of the current version, taken from the same script's output.

The evaluation on public multi-floor datasets and on our own recordings, with the scripts that reproduce it, is in
[StrataSLAM_experiments](https://github.com/jmguerreroh/StrataSLAM_experiments).

## Citing

Archived on Zenodo: [10.5281/zenodo.24682464](https://doi.org/10.5281/zenodo.24682464) (every version; each release
has its own DOI there too). The citation metadata are in [CITATION.cff](CITATION.cff).

## Acknowledgements

This work is part of the project AURORAS (PID2024-161761OB-C22), funded by MICIU/AEI/10.13039/501100011033.
