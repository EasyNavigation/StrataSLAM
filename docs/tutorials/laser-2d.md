# With a 2D laser

The flat laser scanner that many indoor robots carry is enough to map a floor. It sees one slice of the building, at its
own height: the map is flat, a floor plan. With an RGB-D camera beside it the laser still follows the motion, with precision, and the
camera puts the third dimension and the colours.

[![The same office twice: flat outlines of the walls and the legs of the furniture on the left; the whole room in colour, with its tables, chairs, shelves and door, on the right](../media/docs_office.jpg)](../media/maps_3d/index.html?map=office){ .strata-3d }

*The same two-minute recording of a Tiago robot in an office, mapped with its laser alone and with its camera too. The
ceiling is left out to see inside; the floor is missing because neither sensor measures it, the camera being high and
looking straight ahead. Open it in 3D to walk around the room and change from one to the other: there the 2D map that
Nav2 uses is drawn where the floor would be.*

It is for **ground robots**: a flat sweep measures the motion in its own plane only. In your hand or in the air you need
[a camera](camera.md) or [a 3D LiDAR](real-building.md).

## 1. The laser

It has to give one topic, a `sensor_msgs/LaserScan`, and be mounted level. Note down the topic, and check that its place
on the robot is known:

```bash
ros2 topic hz /scan
ros2 topic echo /scan --field header.frame_id --once
ros2 run tf2_ros tf2_echo base_link <that frame>
```

## 2. The profile

`type: 2d` is what says that it is not a 3D LiDAR:

=== "Laser alone"

    ```yaml
    strataslam: {version: 1}
    robot: {platform: ground, base_frame: base_link}
    sensors:
      lidar: {topic: /scan, type: 2d, min_range: 0.1, max_range: 10.0}
    multifloor: {mode: planar}      # a flat scan sees one level
    ```

=== "Laser and wheel odometry"

    ```yaml
    strataslam: {version: 1}
    robot: {platform: ground, base_frame: base_link}
    sensors:
      lidar: {topic: /scan, type: 2d, min_range: 0.1, max_range: 10.0}
      external_odometry: {topic: /odom, prior: true}
    multifloor: {mode: planar}
    ```

=== "Laser and camera"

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
    multifloor: {mode: planar}
    ```

- `min_range` has to reach past the robot's own body, and `max_range` is the scanner's.
- **Long corridors** need the wheel odometry or the camera: two parallel walls do not tell how far along them the robot
  went.
- With a camera, `vocabulary: default` is what lets it recognise a place it has seen. The three topics it needs are in
  [the camera's tutorial](camera.md#1-the-camera).

There is a template with everything commented, `ground_scan_camera_imu.yaml`, and
[a form that writes the profile](../user/profile-builder.md#with-a-form).

## 3. Check it, and map

```bash
strataslam doctor profile.yaml
ros2 launch strataslam_ros strataslam.launch.py profile:=profile.yaml viewer:=true
```

`viewer:=true` needs Rerun, installed once ([how](../user/viewers.md#the-live-view-rerun)). Without it, leave `viewer:=true` out.

Come back to where you started before you finish: seeing that place again is what puts the map straight. **Ctrl+C** saves
it. Everything else about driving and saving is in [Map live](live.md#5-drive).

## 4. What you get

| File | With the laser alone | With the camera |
| --- | --- | --- |
| `floor_000/occupancy.pgm`, `.yaml` | the 2D map, for Nav2, at the laser's height | the table tops too, which the laser passes under |
| `floor_000/floor_cloud.pcd` | a slice | the room in 3D, with the colour of each point |

The rest of the files are the same as
[with a 3D LiDAR](real-building.md#4-what-you-get).

## More than one floor

A flat laser does not see that the robot changed floor. Only a barometer can tell it or, in an
elevator, an IMU with `floor_changes: true`: add one, and
`multifloor: {mode: floors, floor_height_prior: null}`. For buildings with elevators or ramps
[a 3D LiDAR](real-building.md) or [a camera](camera.md) is the better choice.

If something looks wrong, see [troubleshooting](../user/troubleshooting.md).
