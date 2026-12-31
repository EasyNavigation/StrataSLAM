# The tools

Everything is in one command, `strataslam`. This is what each part is for and when you need it:

| Command | What it is for | When |
| --- | --- | --- |
| [`profile`](profile-command.md) | Writes your profile from a rosbag, or from the live robot | The first time, or with new sensors |
| [`doctor`](doctor.md) | Says whether the sensors, the transforms and the clocks are right, and how to fix what is not | Before the first map, and when a map is bad |
| [`map`](mapping.md) | Maps live with a profile | The short form of the launch file |
| [`fuse`](fusion.md) | Puts the floors together into one building | After mapping several floors |
| [`export`](export.md) | Copies the clouds or makes grids in the format you want | To take the map elsewhere |
| [`traversability`](traversability.md) | Says where your robot can go, floor by floor | For Nav2, or for a NavMap |
| [`eval`](eval.md) | Measures the error against a known truth | To compare settings |
| [`imu-noise`](imu-noise.md) | Measures the noise of an IMU | If you want to know how good your IMU is |
| [`vocab`](vocabulary.md) | Trains the vocabulary with which a camera recognises places | With a camera, far from offices |

`strataslam <command> --help` lists its options. Two more, which are not ours but work with StrataSLAM's maps:
[Nav2](../tutorials/navigate.md) and [NavMap](../tutorials/navmap.md).

A usual day:

```bash
# is all well?
strataslam doctor profile.yaml
# map; Ctrl+C saves; viewer:=true needs Rerun (see Install)
ros2 launch strataslam_ros strataslam.launch.py profile:=profile.yaml viewer:=true
# one building
strataslam fuse ~/strataslam_maps/20261224_101500
# where my robot can go
strataslam traversability ~/strataslam_maps/20261224_101500 --height 0.8
```

The commands return 0 when all went well, so they can be used in scripts.
