# `strataslam profile`

It writes your profile from a rosbag2, or from what the robot is publishing, and checks it:

```bash
strataslam profile my_bag                 # writes my_robot.yaml
strataslam profile                        # listens to the live robot
```

It reads the first seconds of the recording: a long one takes no longer.

## What it does

1. **Looks for the sensors** it can use: LiDARs, RGB-D cameras, IMU, barometer, odometry and GPS, and the frame they hang
   from.
2. **Asks what no topic says**: what carries the sensors, and what the place is like. Enter takes what it suggests.
3. **Says what it leaves out, and why.**
4. **Writes the profile and checks it**, with the same checks as [`doctor`](doctor.md).

With a robot that has two IMUs and a camera:

```text
In the profile:
  LiDAR /front_laser/points: 3D, 10 Hz
  camera /zed2/zed_node/left/image_rect_color: with /zed2/zed_node/depth/depth_registered, 9 Hz
  IMU /imu/data: 100 Hz
  barometer /zed2/zed_node/atm_press: 9 Hz
  odometry /robotnik_base_control/odom: 50 Hz

Left out:
  IMU /zed2/zed_node/imu/data: 9 Hz, it needs 50 at least, and better 100
  IMU /imu/data_raw: /imu/data is used
```

## Read what it wrote

It is a start, not a tuned profile. Look at these, that no message says for sure:

| Option | What to look at |
| --- | --- |
| `robot.platform` | It takes a robot for one on wheels by its odometry, its wheels' frames or a `cmd_vel` or `joy` topic, and for a drone by its autopilot's topics (`mavros`, `fmu`, `px4`). Otherwise it cannot tell |
| `sensors.lidar.min_range` | It has to leave the robot's body out |
| `multifloor.floor_height_prior` | The metres from one floor to the next, if you know them |

The rest is in [every option of the profile](profile-options.md). Without a recording or a robot at hand,
[the form](profile-builder.md#with-a-form) writes the same profile from your answers.

## How it chooses

| | Which one, if there are several |
| --- | --- |
| LiDAR | The one with most points; the others go in `extra_topics`. A 2D laser, only without a 3D LiDAR and on a robot on wheels |
| Camera | Each colour image with the depth in its same frame or, without one, with another of its driver: if the check then says `depth_registered` ✘, turn on the aligned depth in the driver. Those after the first go in `extra_cameras` |
| IMU | The fastest. At least 50 Hz, with gravity in m/s^2 |
| Odometry | The wheels' before one of a LiDAR or a camera; without a topic, the TF `odom`. Only on a robot on wheels |
| GPS | One that has a position |

A sensor without a transform to the robot's base is left out: publish it, and run it again.

## The options

| Option | Default | What it does |
| --- | --- | --- |
| `bag` | live | The rosbag2 to read |
| `--out <file>` | `my_robot.yaml` | The file to write |
| `--platform` | asked | What carries the sensors: `ground`, `handheld` or `aerial` |
| `--place` | asked | `floors` (several), `planar` (one flat floor) or `single` (one level with slopes, or outdoors) |
| `--seconds` | `10` | How much of the recording it reads, or how long it listens |
| `--no-ask` | off | Asks nothing and takes what it would suggest |
| `--force` | off | Writes over a file that exists |

Exit code: 0 written, even if the check finds something to fix, 1 not written (the file exists, there is nothing to map
with, or `planar` without a robot on the ground), 3 it could not run (no bag, or
ROS 2 not sourced).
