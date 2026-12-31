# Map live, with your robot

The robot drives and the map grows on your screen. It is the same as with a recording, with one difference: what the
computer does not process in time is lost. So this page also records everything, to be able to repeat the map later.

![The live view during a run: the building in 3D, the top view, the height over time, the IMU, the log and the camera](../media/rerun_live.jpg)

*The live view. [What each part shows](../user/viewers.md).*

You need StrataSLAM [built](../user/install.md) on the robot's computer, and the drivers of its sensors running.

## 1. See what the robot publishes

```bash
ros2 topic list -t                                   # the sensors, with their types
ros2 topic hz /points                                # is it publishing, and how fast?
ros2 topic echo /points --field header.frame_id --once
ros2 run tf2_ros tf2_echo base_link <that frame>     # is the sensor's mounting known?
```

Note down three things for each sensor: its topic, its frame, and that the last command prints a transform. If it does
not, publish it with the robot's description or with `static_transform_publisher`.

## 2. Write the profile

`strataslam profile` [writes it from what the robot publishes](../user/profile-command.md). Or copy the template [closest to your robot](../user/profiles.md) and change the topics and the frames. For a ground robot
with a LiDAR, an IMU and its wheels' odometry, this is enough:

```yaml
strataslam: {version: 1}
robot: {platform: ground, base_frame: base_link}
sensors:
  lidar: {topic: /points}
  imu: {topic: /imu/data}
  external_odometry: {topic: /odom, prior: true}
# null: you do not know the height of a storey
multifloor: {mode: floors, floor_height_prior: null}
output: {map_dir: "~/strataslam_maps/{date}_{time}", fuse_on_save: true}
```

## 3. Check it, with the robot still

```bash
strataslam doctor profile.yaml
```

Do not go on with an ✘ row. Most bad maps are a transform, a clock or a topic that was wrong here:
[how to fix each one](../user/doctor.md).

## 4. Start

Three terminals:

```bash
# 1. The recording, to be able to repeat the map: the profile's topics and the transforms
ros2 bag record -o my_building /points /imu/data /odom /tf /tf_static

# 2. StrataSLAM. Leave out viewer:=true on a robot without a screen
ros2 launch strataslam_ros strataslam.launch.py profile:=profile.yaml viewer:=true

# 3. How it is doing
ros2 topic echo /strataslam/floor_state
```

`viewer:=true` needs Rerun, installed once ([how](../user/viewers.md#the-live-view-rerun)). Without it, leave `viewer:=true` out.

## 5. Drive

- **Stand still for two seconds** at the start: it levels the map and measures the gyroscope.
- **Come back** to places you have been to, best along the same way: each loop takes out the drift.
- **In an elevator**, drive in, stand still until the doors open and drive out. It needs an IMU or a barometer.
- **On stairs and ramps**, go on without long stops half way. A ground robot may stop on a ramp of 2.5 % or more. Turn a
  corner or two before a gentle one: the IMU learns its heading there, and tells the ramp by it.
- **Turn slowly** in narrow places and through doors, above all with a camera.

At each floor change the log says what it measured. Compare it with the building:

```text
floor transition ended: elevator 0->1 dz=3.955830
```

If the robot changed floor and nothing was said, tell it. `-1` is a new floor, a storey
above the one it was on (below it, with `below: true`); the number of a floor already mapped, that floor:

```bash
ros2 service call /strataslam_node/mark_floor_change strataslam_msgs/srv/MarkFloorChange \
    "{transition_type: elevator, target_floor: -1, below: false}"
```

## 6. Save

**Ctrl+C** in the launch's terminal saves the map and, with `fuse_on_save`, puts its floors together. Wait until it ends by
itself. Before that, at any time:

```bash
# save now and go on
ros2 service call /strataslam_node/save_map std_srvs/srv/Trigger
# do not save at the end
ros2 service call /strataslam_node/discard_map std_srvs/srv/Trigger
```

It also saves by itself every 5 minutes, in case the battery runs out.

## 7. If the computer could not keep up

The log and `/diagnostics` warn of it (`overloaded`), and the map has fewer details. Map the recording, where nothing is
lost:

```bash
ros2 launch strataslam_ros strataslam.launch.py profile:=profile.yaml bag:=my_building
```

## More than one LiDAR or camera, or a spare IMU

A few lines in the profile. Every sensor needs its transform, and all of them the same clock:

```yaml
sensors:
  # joined to the first one
  lidar: {topic: /front/points, extra_topics: [/rear/points]}
  # work with the first one: the motion, the places and the colours
  camera:
    rgb_topic: /front/color/image_raw
    depth_topic: /front/aligned_depth_to_color/image_raw
    info_topic: /front/color/camera_info
    extra_cameras:
      - {rgb_topic: /rear/color/image_raw, depth_topic: /rear/aligned_depth_to_color/image_raw, info_topic: /rear/color/camera_info}
  # stands in if the first one fails
  imu: {topic: /imu/data, backup_topic: /camera/imu}
```

If the main LiDAR or camera goes silent the others go on, and the log says so. [Every option](../user/profile-options.md).

## On a drone

Use the template `aerial_lidar_imu.yaml` (outdoors) or `aerial_lidar_camera_imu.yaml` (in a building), or set `robot.platform:
aerial`. It needs an IMU, starts on the ground, at rest, and with `multifloor.mode: floors`, as in the second
template, its vertical flights between floors are floor changes too.

Next: [come back to the building](localize.md), [go on with the map](continue.md) or [navigate with
it](navigate.md).
