# A first map, in simulation

The quickest way to see StrataSLAM work: no sensor, no download, a couple of minutes. The simulator writes a recording
of a two-storey building with identical floors and a staircase, as a hand-held RealSense would make it, and you map it.

![Left: the two floors of the simulated building, one above the other, with the path walked on both and up the stairs. Right: the height over time, against the ground truth](../media/docs_sim.png)

*What you will have. Two floors that look the same stay two floors, and the stairs between them measure about 2.9 m, for
3 m in the simulated building.*

You need StrataSLAM [built with ROS](../user/install.md).

## 1. The recording

```bash
source ~/strataslam_ws/install/setup.bash
P=$(ros2 pkg prefix strataslam_ros)/share/strataslam_ros/profiles/handheld_camera_imu.yaml
ros2 run strataslam_ros strataslam_sim_export_bag S03 ~/strataslam_demo --profile $P
```

`~/strataslam_demo` has the bag, its ground truth (`trajectory.tum`) and a visual vocabulary for it.

## 2. Check it

```bash
strataslam doctor $P --bag ~/strataslam_demo/bag
```

```text
✔ profile           valid
✔ topics            4 topic(s) publishing
✔ camera_rate       /camera/color/image_raw: 15.0 Hz
✔ camera_info       fx=228.5, 320x240, plumb_bob
✔ depth_encoding    32FC1
✔ depth_registered  depth in frame camera_color_optical_frame
✔ valid_depth       73 % of pixels in [0.3, 6] m
✔ rgb_depth_sync    0.0 ms
✔ imu_rate          /camera/imu: 200.0 Hz
✔ imu_rest          |a| = 9.80 m/s^2, up = [0.05, 0.0, 1.0]
✔ tf_chain          static transforms for camera, imu
✔ time              stamps monotonic
✔ disk              115.4 GB free at /home/you/strataslam_maps
```

Every row is right, so the recording and the profile agree. [What each row means](../user/doctor.md).

## 3. Map

```bash
ros2 launch strataslam_ros strataslam.launch.py profile:=$P vocabulary:=$HOME/strataslam_demo/vocab.bin \
    features_topic:=/strataslam/features bag:=$HOME/strataslam_demo/bag
```

The simulator publishes keypoints instead of images, hence `features_topic`; with a real camera you leave it out. The
log says each thing as it finds it, and ends with the folder of the map:

```text
visual loop closure accepted
floor transition started
floor transition ended: stairs 0->1 dz=2.835508
save_map: /home/you/strataslam_maps/20261224_173600 (721 keyframes, 7 loop closures accepted, ...)
```

Add `viewer:=true` to [watch it](../user/viewers.md) while it maps. It needs Rerun
([how to install it](../user/viewers.md#the-live-view-rerun)).

## 4. Use the map

```bash
# the most recent map
MAP=$(ls -dt ~/strataslam_maps/*/ | head -1)
# the floors, put together into one building
strataslam fuse $MAP
# the clouds, as PCD
strataslam export $MAP
# where a robot can go, for Nav2
strataslam traversability $MAP
# the error against the ground truth
strataslam eval $MAP --gt ~/strataslam_demo
```

`fuse` says where each floor is in the building: here the second one is 2.89 m above the first.

```text
floors:
  - floor: 0
    theta: 4.90897217444e-25
    t: [-1.43688693333e-25, 2.29370806398e-26, 0]
  - floor: 1
    theta: -0.00533873035583
    t: [22.3157174364, -0.0697392438749, 2.89156458435]
```

[![The two floors of the simulated building, one above the other, with the path walked on both and up the stairs](../media/maps_3d/simulation.jpg)](../media/maps_3d/index.html?map=simulation){ .strata-3d }

*The result. Hide a floor, or move them apart, to see the other.*

Each command has [a page of its own](../user/tools.md).

## The recording as if it were live

A robot publishes its sensors and the node listens. To see that instead of `bag:=`, start the node without a bag and
play the recording from another terminal:

```bash
ros2 launch strataslam_ros strataslam.launch.py profile:=$P vocabulary:=$HOME/strataslam_demo/vocab.bin \
    features_topic:=/strataslam/features
# another terminal
ros2 bag play ~/strataslam_demo/bag
# when it ends
ros2 service call /strataslam_node/save_map std_srvs/srv/Trigger
```

## Other buildings to simulate

`S03` is one of the [scenarios](../scenarios.md): `S05` and `S06` have an elevator, `S08` a ramp, `S15` four floors.
Without `--profile` the exporter writes the scenario's own profile beside the bag, `profile.yaml`, and its second line is
the command that maps it.

Next: [a real building](real-building.md).
