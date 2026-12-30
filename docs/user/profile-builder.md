# Make your profile

Three ways: a command that reads it from your robot, a form, or an example to edit.

| You have | Use |
| --- | --- |
| A rosbag, or the robot on | [The command](#from-a-rosbag-or-the-robot): it finds the topics for you |
| Neither yet | [The form](#with-a-form): you write the topics |
| A robot like one of [the examples](profiles.md#1-copy-the-closest-template) | A copy of it: there are eight, for robots, hand-held rigs and drones, each with every option and what it does |

What each option does, what it accepts and its default: [every option of the profile](profile-options.md).

## From a rosbag, or the robot

```bash
strataslam profile my_bag        # from a recording
strataslam profile               # from the live robot
```

It finds the sensors, asks what no topic says, writes `my_robot.yaml` and checks it, in a few seconds:

```text
What carries the sensors?
  1. a robot on wheels or legs  [Enter]
  2. a person
  3. a drone
> 1

In the profile:
  LiDAR /front_laser/points: 3D, 10 Hz
  IMU /imu/data: 100 Hz
  odometry /robotnik_base_control/odom: 50 Hz

Left out:
  IMU /zed2/zed_node/imu/data: 9 Hz, it needs 50 at least, and better 100
```

Look at `min_range` in what it wrote: it has to leave the robot's body out.
[How it chooses, and its options](profile-command.md).

## With a form

Say what your robot has and copy the profile that comes out. It has only what you need; every other option keeps its
default. Nothing leaves this page: the profile is written in your browser.

<div id="profile-builder" markdown>

The form needs JavaScript. Without it, [start from a template](profiles.md).

</div>

## What to do with it

1. Save it as `my_robot.yaml`. The command already did.
2. Check it, with the robot on or with a recording. `doctor` looks at the topics, their rates and the transforms, and says
   how to fix what is wrong ([doctor](doctor.md)):

    ```bash
    strataslam doctor my_robot.yaml
    strataslam doctor my_robot.yaml --bag my_bag
    ```

3. [Map with it](../tutorials/live.md).

To see which topics your robot has: `ros2 topic list -t`. Its frame is the one the other sensors hang from in
`ros2 run tf2_tools view_frames`, usually `base_link`.
