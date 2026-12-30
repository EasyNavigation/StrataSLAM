# StrataSLAM user guide

StrataSLAM builds 3D maps of multi-floor buildings: one point cloud per floor and a global one, without
the floors collapsing into each other. It works with one or more RGB-D cameras, 3D LiDARs or both, or a 2D laser
scanner on a ground robot (one level at a time, with or without a camera), with an IMU, a barometer, external odometry
and a GNSS receiver as options, and is configured with a single YAML profile. Besides the clouds, a map has an occupancy grid per floor
for navigation (nav2), and [layers of what the ground is like](traversability.md) with the costmap of a robot's limits.

1. [Install and build](install.md)
2. [Write a profile](profiles.md), or [have it written from a rosbag](profile-command.md), and [every option it can have](profile-options.md)
3. [Check your setup with `strataslam doctor`](doctor.md)
4. [How a run works](mapping.md), [every option of the launch](launch-options.md), and [how to watch it](viewers.md)
5. [Using a saved map again](saved-maps.md)
6. [The tools](tools.md): [fuse](fusion.md), [export](export.md), [traversability](traversability.md), [eval](eval.md),
   [imu-noise](imu-noise.md), [vocab](vocabulary.md)
7. [Troubleshooting](troubleshooting.md)

New here? The [tutorials](../tutorials/README.md) go step by step.

A mark such as ADR-0072 is the number of a design decision: why something works the way it does, with its measurements. You
do not need them to use StrataSLAM.

Reference: [map format](../data_format.md) · [design decisions](../decisions.md) · [Pose4 mathematics](../math/pose4.md) ·
[benchmarks](../benchmarks.md) · [scenario results](../scenarios.md).
