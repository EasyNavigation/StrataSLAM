# With a 3D LiDAR: a real building with an elevator

A Robotnik Summit XL, with a 3D LiDAR, drives through three floors of a university building, two of them with the same layout, and
changes floor by elevator. In the cabin the LiDAR sees four walls that do not move: the ride is measured by the IMU and
the barometer. The recording is public
([10.5281/zenodo.24899584](https://doi.org/10.5281/zenodo.24899584), CC BY 4.0) and has no images.

This is what you will have at the end, 19 minutes of driving in 14 seconds:

![The three floors of the building appear one above the other as the robot, a yellow dot, drives through each and rides the elevator between them](../media/tutorial_mapping.webp)

*Each floor is a map of its own (blue, orange, green), placed at the height the elevator rides measured. Ceilings cut
away, heights drawn ×2.2.*

You need StrataSLAM [built](../user/install.md), 13 GB of disk and about 4 GB of free memory.

## 1. The recording

```bash
mkdir -p ~/summit && cd ~/summit
# 6 GB, 19 minutes of driving
wget https://zenodo.org/records/24899584/files/summit_20261203_113920_E4.tar
tar xf summit_20261203_113920_E4.tar
ros2 bag info summit_20261203_113920_E4
```

## 2. The profile

A profile tells StrataSLAM which sensors the robot has and on which topics. This is the whole of this robot's
([summit.yaml](summit.yaml), to save as `~/summit/summit.yaml`); everything it does not say keeps its default
([every option](../user/profile-options.md)):

```yaml
strataslam: {version: 1}
robot: {platform: ground, base_frame: base_link, odom_frame: odom, map_frame: map}
sensors:
  lidar: {enabled: true, topic: /front_laser/points, type: 3d, min_range: 0.5, max_range: 50.0}
  imu: {enabled: true, topic: /imu/data, floor_changes: true}
  barometer: {enabled: true, topic: /zed2/zed_node/atm_press}
  external_odometry: {enabled: true, topic: /robotnik_base_control/odom, prior: true}
fusion: {odometry_from: auto, loop_closure_from: lidar}
# null: the storeys' height is not known
multifloor: {mode: floors, floor_height_prior: null}
output: {map_dir: "~/strataslam_maps/summit", fuse_on_save: true}
runtime: {threads: 1}
```

Check it against the recording before mapping. `doctor` looks at the topics, their rates, the transforms and the
clocks, and says what to do about each row that is not right ([doctor](../user/doctor.md)):

```bash
strataslam doctor ~/summit/summit.yaml --bag ~/summit/summit_20261203_113920_E4
```

## 3. Map

```bash
ros2 launch strataslam_ros strataslam.launch.py profile:=$HOME/summit/summit.yaml \
    bag:=$HOME/summit/summit_20261203_113920_E4 viewer:=true
```

`viewer:=true` needs Rerun, installed once ([how](../user/viewers.md#the-live-view-rerun)). Without it, leave `viewer:=true` out.

With `bag:=` every message is processed in order and none is lost, so the map is the same on any computer. The viewer
is optional. The log says each floor change as it is measured:

```text
IMU: mounting learned from 911 deg of turning and the accelerations: 165.8 deg from the TF, gravity scaled by 1.019; used from now on
floor transition ended: elevator 0->1 dz=3.955830
floor transition ended: elevator 1->0 dz=-4.221056
floor transition ended: elevator 0->2 dz=7.954263
floor transition ended: elevator 2->0 dz=-7.486419
save_map: 3 floor(s) fused into /home/you/strataslam_maps/summit/fused
```

The first line is not about floors: this robot's IMU is mounted turned half around from what its TF says. StrataSLAM
found out by driving, and corrected it.

## 4. What you get

`~/strataslam_maps/summit` has a folder per floor and the building fused from them (`fuse_on_save`):

```bash
# again by hand: prints the floors' heights and the constraints it used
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

Each floor's place in the building: its turn (rad) and `x, y, z` (m). A floor's own frame starts where the robot first
stood on it, so here the upper two are turned around.

The first two floors are 3.92 m apart, measured on the stairs, and the third is as many steps above: 3.92 and 7.84 m,
against 4.10 and 7.75 m here.

[![The three floors of the building, one above the other, each in its colour, with the path of the robot through them](../media/maps_3d/building.jpg)](../media/maps_3d/index.html?map=building){ .strata-3d }

*The building you get. Move the floors apart to see each one, and compare how the odometry left them with how `fuse` does.*

| File | What it is |
|---|---|
| `floor_<k>/floor_cloud.pcd` | the floor's cloud; each point says which keyframe saw it, how many did and from how far |
| `floor_<k>/occupancy.pgm`, `.yaml` | the floor's occupancy grid, for Nav2 |
| `transitions.yaml` | the elevator rides: from which floor to which, their height, and where on each floor |
| `fused/global_cloud.pcd` | the building |
| `fused/fusion_report.yaml` | how each floor was placed, and how sure it is |

Every file is described in the [map format](../data_format.md). Next: [come back to this building](localize.md) with
another recording.

## With your own robot

This is a short version of [Map live, with your robot](live.md). Copy the [template](https://github.com/EasyNavigation/StrataSLAM/tree/main/strataslam_ros/profiles) closest to it,
change the topics and frames, and run `doctor` until every row is right. What matters most for floors:

- **An elevator** needs an IMU or a barometer; with both, each covers the other. Stand still in the cabin.
- **Stairs and ramps** need an odometry that keeps going: a 3D LiDAR, or a camera with light.
- **People walking beside the robot** all the way hold a LiDAR's odometry back. Keep them behind or away, or set
  `sensors.lidar.drop_moving: true`, which takes more CPU ([why](../user/profile-options.md#sensorslidar)).
- **Start at rest** for a second or two: it levels the map and measures the gyroscope's bias.
