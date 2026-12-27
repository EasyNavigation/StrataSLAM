# Map with a camera

An RGB-D camera is enough to make a 3D map in colour. With a 2D laser scanner beside it, as many indoor robots have, the
laser follows the motion with precision and the camera puts the third dimension and the colours.

[![The same office twice: flat outlines of the walls and the legs of the furniture on the left; the whole room in colour, with its tables, chairs, shelves and door, on the right](../media/docs_office.jpg)](../media/maps_3d/index.html?map=office){ .strata-3d }

*The same two-minute recording of a Tiago robot in an office, mapped without its camera and with it. The ceiling is left
out to see inside. Open it in 3D to walk around the room and change from one to the other.*

## Which one is yours?

| You have | Template | Good for |
| --- | --- | --- |
| A camera in your hand | `handheld_camera_imu.yaml` | Rooms and offices, stairs |
| A robot with a camera and wheel odometry | `ground_camera.yaml` | A floor with things to see on its walls |
| A robot with a camera and a 2D laser | `ground_scan_camera_imu.yaml` | A flat floor, long corridors too |

## 1. The camera

It has to give three topics: the colour image, the depth **aligned to it** and the colour camera's `camera_info`. With a
RealSense:

```bash
ros2 launch realsense2_camera rs_launch.py camera_namespace:=/ align_depth.enable:=true \
    enable_gyro:=true enable_accel:=true unite_imu_method:=2
```

For others, see [the cameras that have been tested](../user/profiles.md#cameras-that-have-been-tested).

## 2. The profile

=== "Camera in hand"

    ```yaml
    strataslam: {version: 1}
    robot: {platform: handheld, base_frame: camera_link}
    sensors:
      camera:
        rgb_topic: /camera/color/image_raw
        depth_topic: /camera/aligned_depth_to_color/image_raw
        info_topic: /camera/color/camera_info
      imu: {topic: /camera/imu}
    fusion: {vocabulary: default, colorize_cloud: true}
    multifloor: {mode: floors, floor_height_prior: null}
    ```

=== "Robot with a camera"

    ```yaml
    strataslam: {version: 1}
    robot: {platform: ground, base_frame: base_link}
    sensors:
      camera:
        rgb_topic: /camera/color/image_raw
        depth_topic: /camera/aligned_depth_to_color/image_raw
        info_topic: /camera/color/camera_info
      external_odometry: {topic: /odom}
    fusion: {vocabulary: default, colorize_cloud: true}
    multifloor: {mode: planar}
    ```

=== "Robot with a camera and a 2D laser"

    ```yaml
    strataslam: {version: 1}
    robot: {platform: ground, base_frame: base_link}
    sensors:
      lidar: {topic: /scan, type: 2d, min_range: 0.1, max_range: 10.0}
      camera:
        rgb_topic: /camera/color/image_raw
        depth_topic: /camera/aligned_depth_to_color/image_raw
        info_topic: /camera/color/camera_info
    fusion: {vocabulary: default, colorize_cloud: true}
    multifloor: {mode: planar}      # a flat scan sees one level
    ```

`vocabulary: default` is what lets the camera recognise a place it has seen. Do not leave it out: without it the map is not
corrected when you come back.

### More than one camera

If the robot has more RGB-D cameras, add them to the first one. They follow the motion together, so it is enough that one
of them sees something, and they all recognise places and colour the map:

```yaml
sensors:
  camera:
    rgb_topic: /front/color/image_raw
    depth_topic: /front/aligned_depth_to_color/image_raw
    info_topic: /front/color/camera_info
    extra_cameras:
      - {rgb_topic: /rear/color/image_raw, depth_topic: /rear/aligned_depth_to_color/image_raw, info_topic: /rear/color/camera_info}
```

Each one needs its place on the robot in TF, well calibrated, and all of them the same clock. On an indoor recording with
four cameras around the robot, the path's error went from 12 cm with the front one alone to 4 cm with the four. A camera
that measures badly makes the others worse, so try each one alone first: the details are in
[several cameras](../user/profile-options.md#sensorscamera).

## 3. Check it

```bash
strataslam doctor profile.yaml
```

With a camera look above all at `depth_registered`, `valid_depth` and `rgb_depth_sync`. The
checks of the second camera end in `_2`, those of the third in `_3`, and so on.

## 4. Map

```bash
ros2 launch strataslam_ros strataslam.launch.py profile:=profile.yaml viewer:=true
```

In the viewer, show `colour` and hide `floors` in the panel on the left to see the map with its real colours. The camera's
image shows how well it follows:

![The live view, with the camera's image and its keypoints at the bottom](../media/rerun_live.jpg)

*Keypoints in green are followed. With a LiDAR in charge of the motion, as here, they are cyan and only recognise places.*

- **Move slowly**, and more slowly when you turn.
- **Keep something with texture in sight**, 0.5 to 4 m away. A white wall, a window or a dark room lose the camera.
- **Come back facing the same way** as the first time: a camera does not recognise a place seen from behind.
  With another one looking back, the robot does.
- If it gets lost, go back to a place already mapped and stay still for a moment.

**Ctrl+C** saves the map.

## 5. What you get

The same files as [with a LiDAR](real-building.md#4-what-you-get). `floor_000/floor_cloud.pcd` has the colour of each point
(field `rgb`), and `floor_000/occupancy.pgm` is the plan. With a 2D laser the plan has the table tops too, which the laser
alone passes under and the camera sees.

For a finer cloud, as in the picture above, add `output: {voxel_size: 0.02}` to the profile: one point every 2 cm, not
every 5.

If the map is grey, no image saw those points; if it is doubled, it did not recognise the place on the way back: see
[troubleshooting](../user/troubleshooting.md), or [train a vocabulary](../user/vocabulary.md) of your building.
