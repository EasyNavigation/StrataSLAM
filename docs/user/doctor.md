# `strataslam doctor`

Run it before mapping, against the live robot or against a rosbag2:

```bash
strataslam doctor profile.yaml                 # listens for ~6 s
strataslam doctor profile.yaml --bag my_bag --json
```

## Reading it

When all is well:

```text
✔ profile         valid
✔ topics          6 topic(s) publishing
✔ lidar_rate      /front_laser/points: 10.0 Hz
✔ imu_rate        /imu/data: 100.0 Hz
✔ imu_rest        |a| = 9.64 m/s^2, up = [-0.05, 0.01, 1.0]
✔ tf_chain        static transforms for lidar, imu
✔ time            stamps monotonic
✔ disk            115.4 GB free at /home/you/strataslam_maps
```

When something is not, the line below says what to do. Here a topic is misspelt in the profile and the base frame is not
the robot's:

```text
✘ topics            no data on: /camera/colour/camera_info
                    -> check the driver and the topic names in the profile
✘ camera_info       camera_info is missing
                    -> the driver must publish camera_info with a valid K
✘ tf_chain          base_footprint -> camera_color_optical_frame (camera) is missing; base_footprint -> imu_link (imu) is missing
                    -> publish the sensor mounting transforms (robot_state_publisher / static_transform_publisher)
```

Fix the first ✘ and run it again: one cause often gives several.

Every check prints ✔ (correct), ⚠ (warning) or ✘ (error) and, when not correct, how to fix it. Exit code:
0 all ✔, 1 some ⚠, 2 some ✘, 3 the doctor itself could not run (no profile, no bag, unreadable bag).

## The checks

| Check | ✔ | ⚠ | ✘ |
| --- | --- | --- | --- |
| profile | valid (the core's own validator, as the launch) | a validation warning (e.g. aerial without IMU), or not validated because `strataslam_ros` is not installed | invalid |
| topics | all publish (with `external_odometry.frame`, the TF odom -> base exists) | | one missing |
| camera rate | >= 15 Hz | 5-15 | < 5 |
| LiDAR rate (PointCloud2, or LaserScan with `lidar.type: 2d`) | >= 5 Hz | 2-5 | < 2 |
| IMU rate | >= 100 Hz | 50-100 | < 50 |
| barometer rate | >= 5 Hz | 1-5 | < 1 |
| GNSS rate (`sensors.gnss`) | >= 1 Hz | 0.2-1 | < 0.2 |
| camera_info | valid K, size matches | non-standard distortion, or images not rectified | missing, null or NaN K, another size than the image |
| depth encoding | 16UC1 / 32FC1 | | other |
| depth registered to color | same frame | | not registered |
| valid depth pixels | >= 50 % | 20-50 % | < 20 % |
| RGB-depth offset | < 10 ms | 10-30 | > 30 |
| LiDAR-camera offset | < 20 ms | 20-50 | > 50 |
| TF base -> sensor | static transform | through moving joints (/tf): the node reads the mounting once at start; or not checked, for no sensor message came | missing |
| LiDAR-camera extrinsic | present | | missing |
| IMU at rest | \|a\| = 9.81 ± 0.3, +z up in the base frame | slightly off | wrong axis or units |
| barometer | 80-110 kPa, low noise | high noise, or not in Pa (StrataSLAM reads hPa all the same) | out of range |
| time | monotonic stamps | | zero stamps / going backwards / live, `use_sim_time` does not match them |
| disk in `map_dir` | >= 10 GB | 2-10 | < 2 |

With several cameras (`extra_cameras`), each of the others has its own rows for the rate, `camera_info`, the depth's
encoding and the RGB-depth offset, named with its number: `camera_rate_2`, `camera_info_2`... Their topics and their TF
are in the `topics` and `tf_chain` rows, with those of the other sensors.

## How to fix the usual ones

| Row | Usual cause | What to do |
| --- | --- | --- |
| `topics` | A name in the profile, or a driver that is not running | Compare it with `ros2 topic list` |
| `lidar_rate`, `camera_rate`, `imu_rate` | The network, or a driver set to a low rate | Run it on the robot's computer, raise the rate in the driver |
| `depth_registered` | The depth is in its own frame | Turn on the alignment to colour in the driver (`align_depth.enable:=true` in a RealSense) |
| `tf_chain` | No transform from the base to the sensor | `ros2 run tf2_ros static_transform_publisher --x 0.2 --z 0.5 --frame-id base_link --child-frame-id lidar` |
| `imu_rest` | The robot was moving, or the IMU's frame is turned | Repeat it with the robot still; then check the IMU's transform |
| `time`, the offsets | Two computers with different clocks | Synchronise them (chrony, PTP), or give the sensor's `time_offset` |

## The options

| Option | Default | What it does |
| --- | --- | --- |
| `--bag <folder>` | live | Checks a recording instead of the robot |
| `--seconds` | `6` | How long it listens, live |
| `--json` | off | Prints the result for a program to read |

A long recording takes a while: 1 minute for one of 19 minutes and 6 GB.

## How the offsets are measured

Streams of the same rate are paired by index for the offsets (matching to the nearest stamp would hide an offset of
one whole period). If one has a frame or two more (dropped by the driver or not recorded), every shift up to that
difference is tried and the median of the pair differences is used, so a drop does not read as a one-period offset.
Streams at different rates are matched to the nearest stamp, which only tells the offset modulo the slower period
(100 ms for a 10 Hz LiDAR): the LiDAR-camera row says so, since a whole-period offset cannot be seen from the stamps.

