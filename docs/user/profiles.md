# Write a profile

A profile is one YAML file that says which sensors your robot has, on which topics, and what to do with them. It is the
whole configuration: what it says is what runs, and every saved map keeps a copy (`profile.yaml`).

This page helps you write yours. For what each option does, whether it is required, the values it takes and its default,
see [every option of the profile](profile-options.md).

!!! tip "In a hurry?"
    [Make your profile](profile-builder.md): from a rosbag with one command, or with a form.

## 1. Copy the closest template

They are in `strataslam_ros/profiles/`. Each one has every option: active when that robot uses it, and otherwise
commented, with its default or, for a sensor that robot does not have, with an example. To turn a sensor on, uncomment its
lines too: `prior: true` for an odometry with a LiDAR, `vocabulary: default` for a camera.

| Template | For | Sensors |
| --- | --- | --- |
| `ground_lidar.yaml` | ground robot | 3D LiDAR |
| `ground_camera.yaml` | ground robot | RGB-D camera and wheel odometry |
| `ground_lidar_camera_imu.yaml` | ground robot | 3D LiDAR, RGB-D camera and IMU |
| `ground_lidar_camera_imu_baro.yaml` | ground robot in a building with elevators | 3D LiDAR, RGB-D camera, IMU, barometer and wheel odometry |
| `ground_scan_camera_imu.yaml` | ground robot on one flat floor | 2D laser scanner, RGB-D camera and IMU |
| `handheld_camera_imu.yaml` | carried by hand | RGB-D camera and IMU |
| `aerial_lidar_camera_imu.yaml` | drone inside a building | 3D LiDAR, RGB-D camera and IMU |
| `aerial_lidar_imu.yaml` | drone outdoors | 3D LiDAR and IMU |

## 2. Set what is yours

Go through these in order. The rest can stay as it is.

1. **`robot.platform`**: `ground` for a robot on wheels or legs, `handheld` or `aerial`. Left out, it is `handheld`.
2. **`robot.base_frame`**: your robot's frame. TF has to join it to every sensor.
3. **The topics** of each sensor. A section you delete, or with `enabled: false`, is a sensor you do not have.
4. **`multifloor.floor_height_prior`**: the height from one floor to the next if you know it, or `null` if you do not.
   Do not leave it out: that means 3 m.
5. **`multifloor.mode`**, if the place has one floor: `planar` if it is flat, `single` if it has slopes.

For a robot with a LiDAR, an IMU and wheels, it can be as short as this:

```yaml
strataslam: {version: 1}
robot: {platform: ground, base_frame: base_link}
sensors:
  lidar: {topic: /points}
  imu: {topic: /imu}
  external_odometry: {topic: /odom, prior: true}
multifloor: {floor_height_prior: null}
```

## 3. Check it

```bash
strataslam doctor my_robot.yaml                  # with the robot on
strataslam doctor my_robot.yaml --bag my_bag     # or with a recording
```

It reads the profile, looks at the topics, their rates, the clocks and the transforms, and says how to fix what is wrong
([doctor](doctor.md)). A profile with a mistake does not start: every error is listed, with the name of the option.

## Which sensors do I need?

| To | Use |
| --- | --- |
| Map anything | an RGB-D camera, a 3D LiDAR, or a 2D scanner on a ground robot |
| Ride elevators | an IMU or a barometer; best, both |
| Climb stairs with a LiDAR | an IMU; carried by hand, a barometer too; on a robot that walks, its own odometry, with `prior: true` |
| Cross long corridors where every metre looks the same | the wheel odometry, with `prior: true` |
| Have the map in colour | a camera |
| Follow the motion with cameras alone, past white walls and turns | several RGB-D cameras, looking different ways |
| Place the map on the Earth, and keep it from drifting outdoors | a GPS receiver, with part of the route outdoors |

With a camera and a LiDAR, the LiDAR follows the motion and the camera recognises places. `fusion.loop_closure_from:
both` lets the LiDAR recognise them too, which helps a robot that comes back along a corridor facing the other way.

## Cameras that have been tested

| Camera | Driver and launch | Topics | Depth range | IMU |
| --- | --- | --- | --- | --- |
| Intel RealSense D435i | `realsense2_camera` 4.x: `ros2 launch realsense2_camera rs_launch.py camera_namespace:=/ align_depth.enable:=true enable_gyro:=true enable_accel:=true unite_imu_method:=2` (left as it comes, the driver puts the topics under `/camera/camera/` and turns off the aligned depth and the IMU) | `/camera/color/image_raw`<br>`/camera/aligned_depth_to_color/image_raw`<br>`/camera/color/camera_info` | 0.3 to 6 m | `/camera/imu`, with the default noise |
| Luxonis OAK-D Lite | [oak_d_camera](https://github.com/jmguerreroh/oak_d_camera): `ros2 launch oak_d_camera camera.launch.py use_color:=true use_depth:=true use_imu:=true` (720p or lower) | `/oak/color/image`<br>`/oak/stereo/depth`<br>`/oak/color/camera_info` | 0.4 to 6 m | `/oak/imu`, with `accel_noise_density: 1.57e-3` and `gyro_noise_density: 1.22e-4`, from its datasheet. Carried by hand, `robot.base_frame: oak_base_frame` |
| Stereolabs ZED 2, on a Robotnik Summit XL | `zed_wrapper`: `ros2 launch zed_wrapper zed_camera.launch.py camera_model:=zed2 camera_name:=zed2` (its latest versions give the topics other names: see `ros2 topic list`) | `/zed2/zed_node/left/image_rect_color`<br>`/zed2/zed_node/depth/depth_registered`<br>`/zed2/zed_node/left/camera_info` | 0.3 to 8 m | The robot's |
| Orbbec Astra, on the head of a PAL Tiago | The robot's own | `/head_front_camera/rgb/image_raw`<br>`/head_front_camera/depth/image_raw`<br>`/head_front_camera/rgb/camera_info` | 0.4 to 6 m | The robot's |
| Four Intel RealSense D455, looking to the front, the left, the right and the rear | None: two [public recordings](https://github.com/seungsang07/multi-rgbd-inertial-dataset), converted to ROS 2, with the `camera_info` and the TF written from their calibration | `/camera_front/color/image_raw`<br>`/camera_front/aligned_depth_to_color/image_raw`<br>`/camera_front/color/camera_info`<br>and the same for `left`, `right` and `rear`, in [`extra_cameras`](profile-options.md#sensorscamera) | 0.3 to 6 m | A separate one, on `/imu`, with the default noise |

The first Microsoft Kinect has been tested too, with the images of the public TUM RGB-D recordings, read from their files
and not through ROS.

Any other RGB-D camera works if its driver gives the colour image, the depth aligned to it and the `camera_info`.

Next: [check your setup](doctor.md).
