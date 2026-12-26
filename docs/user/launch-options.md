# Every option of the launch

`strataslam.launch.py` starts StrataSLAM, live or on a recording. Its options say what it runs on and how you watch it;
what the SLAM itself does is set in the [profile](profile-options.md).

They go after the launch file as `name:=value`, in any order, and only `profile:=` is required:

```bash
ros2 launch strataslam_ros strataslam.launch.py profile:=$HOME/my_robot.yaml viewer:=true
```

## The options

| Option | Default | What it does |
| --- | --- | --- |
| `profile:=` | none, required | The [robot profile](profiles.md), a YAML file |
| `bag:=` | empty: live | [Processes this rosbag offline](mapping.md#processing-a-rosbag-offline): every message in order, then saves the map |
| `viewer:=` | `false` | `true` opens the [live view](viewers.md#the-live-view-rerun) in Rerun |
| `rviz:=` | `false` | `true` opens [RViz2](viewers.md#rviz2) with the package's configuration |
| `wait_for_viewer:=` | `false` | `true` holds the bag until a viewer started apart ([PlotJuggler](viewers.md#plotjuggler), Foxglove) listens, up to 60 s |
| `vocabulary:=` | empty: the profile's | Another [vocabulary](vocabulary.md) to recognise places with the camera |
| `namespace:=` | empty | Puts the node, its topics and its services under it, for [several instances](mapping.md#several-instances-in-one-ros-domain) |
| `use_sim_time:=` | `false` | `true` runs on the `/clock` of a bag played with `ros2 bag play --clock`; not with `bag:=` |
| `log_level:=` | `info` | `debug`, `info`, `warn`, `error` or `fatal`; [`debug` adds the traces](troubleshooting.md) |
| `features_topic:=` | empty | Keypoints already extracted (`strataslam_msgs/FeatureFrame`) in place of the camera's colour image, as in the [simulation](../tutorials/simulation.md) |

`ros2 launch strataslam_ros strataslam.launch.py --show-args` lists them too. ROS 2 ignores an option the launch file does
not have, without a word: if one seems to do nothing, check its spelling here.

## The usual launches

```bash
# Live, on a robot without a screen
ros2 launch strataslam_ros strataslam.launch.py profile:=$HOME/my_robot.yaml

# A recording, watched while it maps
ros2 launch strataslam_ros strataslam.launch.py profile:=$HOME/my_robot.yaml bag:=my_run viewer:=true

# Two robots in one ROS domain: one launch for each
ros2 launch strataslam_ros strataslam.launch.py profile:=$HOME/robot1.yaml namespace:=robot1
ros2 launch strataslam_ros strataslam.launch.py profile:=$HOME/robot2.yaml namespace:=robot2
```

To localize on a saved map without changing it there is no launch option: set `localization_only` in the profile, as in
[Use a saved map again](saved-maps.md).

## See also

- [Every option of the profile](profile-options.md).
- [How a run works](mapping.md): topics, services, saving the map.
- [Watch a run](viewers.md).
