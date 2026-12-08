# Mapping

## A first map, start to finish (simulated building)

Everything below runs on a fresh install ([install](install.md)) without any sensor: the simulator writes a rosbag
of a two-storey building with identical floors and a staircase (scenario S03), as a hand-held RealSense would record it.

```bash
source ~/strataslam_ws/install/setup.bash
P=$(ros2 pkg prefix strataslam_ros)/share/strataslam_ros/profiles/handheld_camera_imu.yaml
# 1. A rosbag of the simulated building, its ground truth (trajectory.tum) and a visual vocabulary for it.
ros2 run strataslam_ros strataslam_sim_export_bag S03 ~/strataslam_demo --profile $P
# 2. Check the data against the profile: every row should be ✔ (exit code 0).
strataslam doctor $P --bag ~/strataslam_demo/bag
# 3. Map. The simulator publishes ORB keypoints instead of images, hence features_topic.
ros2 launch strataslam_ros strataslam.launch.py profile:=$P vocabulary:=$HOME/strataslam_demo/vocab.bin \
    features_topic:=/strataslam/features &
ros2 bag play ~/strataslam_demo/bag
ros2 service call /strataslam_node/save_map std_srvs/srv/Trigger   # prints the map folder
# 4. Clouds (PCD), the fusion of the two floors into one building, and the error against the ground truth.
MAP=$(ls -dt ~/strataslam_maps/*/ | head -1)   # the most recent map (the path save_map printed)
strataslam export $MAP      # -> $MAP/export/global_cloud.pcd (the building as saved), floor_000.pcd, floor_001.pcd
strataslam export $MAP --format grid   # -> $MAP/export/floor_000.pgm/.yaml, ... (occupancy grids for nav2)
strataslam fuse $MAP        # -> $MAP/fused/global_cloud.pcd, floor_transforms.yaml, fusion_report.yaml
strataslam eval $MAP --gt ~/strataslam_demo   # ATE against trajectory.tum
```

Beside the bag, the exporter writes `profile.yaml`: the profile it was given, or without `--profile` the scenario's
own settings (the tracking-loss timeout of S07, S12 and S14, the wheel odometry of S14 on `/odom`), with the topics
of the bag and the vocabulary beside it. Its first line is the command that maps the bag. The wheels'
`nav_msgs/Odometry` carries the velocity in the base frame, and the wheels' and the IMU's messages carry the
simulator's noise as their covariances, for a filter playing along (`robot_localization`).

With a real camera, step 1 is your robot or `ros2 bag record`, and step 3 drops `features_topic` (the node extracts ORB
from the colour images). The example profiles with a camera use `fusion.vocabulary: default`, the vocabulary shipped
with the package (trained on TUM RGB-D, indoor offices). Without any vocabulary the node starts and warns "no
vocabulary: visual loop closure is disabled", and says it again when it saves the map: maps still build, but drift is
not corrected.

## Reference

```bash
strataslam doctor profile.yaml
strataslam map profile.yaml --vocabulary vocab.bin        # = ros2 launch strataslam_ros strataslam.launch.py ...
ros2 service call /strataslam_node/save_map std_srvs/srv/Trigger
```

The launch file validates the profile with the core's own code first; an invalid profile prints its errors
and nothing starts.

- **Vocabulary.** Visual loop closure needs a vocabulary. `fusion.vocabulary: default` is the one shipped
  (`strataslam_ros/vocabularies/tum_rgbd.bin`: indoor offices, derived from TUM RGB-D under CC BY 4.0, attribution in
  its README). For other environments one trained on your own images can do better:
  `strataslam vocab train <image_folder> --out vocab.bin`, then `fusion.vocabulary: vocab.bin` in the profile
  (relative to it) or `vocabulary:=` at launch. Without one the system still works but visual loop closure is off;
  `save_map` reports how many loops closed and repeats the warning.
- **Topics.** `/strataslam/odometry`, `/strataslam/path`, `/strataslam/floor_state` (floor, state, transition
  type), `/strataslam/floor_cloud` (current floor), `/strataslam/map_saved` (where the last map was saved, latched:
  the live view shows its fused building from there). The whole building, latched, for any viewer
  ([other viewers](#other-viewers-rviz2-foxglove-plotjuggler)): `/strataslam/map_cloud` (every floor's cloud in
  `map`, with the floor of each point), `/strataslam/transitions` (one `strataslam_msgs/Transition` per transition
  the map records) and `/strataslam/markers` (every floor's path and the transitions, as markers). Every message
  carries the time of the data it was made from, also offline.
- **TF.** The node owns the frames above the robot's odometry, as a SLAM does in REP-105:
  `map -> floor_<k> -> odom -> base_frame`. `map` (`robot.map_frame`) is the first floor; every other floor hangs from
  it where the robot entered it, as the floor it came from had it on its corrected map, its height included
  (`strataslam fuse` refines that offline). `floor_<k> -> odom` carries the loop closures' correction of the odometry
  (heading and position), so it changes with each (ADR-0075). If nothing else
  publishes `odom -> base_frame`, the node does, from its odometry; if the robot does (wheel odometry, as the Summit and
  the Tiago), the node publishes `floor_<k> -> odom` as the correction on top of it, and its own odometry
  (`/strataslam/odometry`) is in a sibling frame `strataslam_odom`. The start-up log says which.
  **With another localizer** that owns `map -> odom` (AMCL, a navigation stack's localizer), `odom` would have two
  parents: the node warns, and `output.publish_tf: false` in the profile makes it publish only its own branch
  `floor_<k> -> strataslam_odom` (as `publish_tf` in RTAB-Map or `publish_to_tf` in Cartographer). That branch is not
  joined to `map` on purpose: its only joint would be under `odom`, and a world frame such as `floor_<k>` hanging from
  a drifting frame is against REP-105 (it would slide in `map` with the wheels' drift). RViz with the fixed frame `map`
  shows it as "No transform from [floor_0]": view it with the fixed frame `floor_0` (a second view or window), or in
  the viewer (`viewer:=true`), which draws it on its own. To let StrataSLAM localize the navigation instead, stop the
  other localizer and keep `publish_tf: true`.
- **Viewers.** Best effort and latest
  message only: `/strataslam/scan` (the current LiDAR scan), `/strataslam/depth_cloud` (the current depth image as
  points) and `/strataslam/camera_view` (the image with its keypoints coloured by use). The camera view also goes
  out as two plain images: `/strataslam/camera/keypoints_image` (`rgb8`, the keypoints painted on it) and
  `/strataslam/camera/depth_used` (`16UC1`, millimetres).
- **Several instances in one ROS domain.** Each needs its own namespace: `namespace:=robot1` puts the node, its
  topics and its services under `/robot1` (`/robot1/strataslam/odometry`, `/robot1/strataslam_node/save_map`). A
  second node with the same name is refused: it prints "another /strataslam_node is running in ROS_DOMAIN_ID ..."
  and its launch ends, while the first keeps running. With `bag:=` it is only a warning, since both would just
  publish on the same topics. The frames are not namespaced: two robots in one domain need different
  `robot.odom_frame`/`base_frame` in their profiles.
- **Services.** `~/save_map`, `~/new_session`, `~/mark_floor_change` (tell it you just changed floor, with an
  optional transition type), `~/discard_map` (do not save the map when the node stops; an explicit `~/save_map`
  still saves).
- **Floors.** The system never closes a loop between two different floors. Stairs, ramps, elevators (with
  a barometer or an IMU) and vertical flight are detected and recorded. With neither an IMU nor a
  barometer an elevator ride is unobservable: a new floor is opened when the session cannot relocalize and the
  transition is recorded as `unknown`; give anchors when fusing (see [fusion](fusion.md)).
  With a barometer, a walked climb it did not see is taken as the odometry's drift, not as stairs (ADR-0090).
  **A building of one storey, without an IMU or a barometer**: the same rule makes every tracking loss the camera
  cannot relocalize from (a blackout of several seconds, a dark room) a floor of its own, in a building that has
  only one. Say so in the profile: `multifloor.mode: planar` (a ground robot on a flat floor) or `single` (slopes,
  ramps, a hand-held camera) keep one map, and a loss there opens a session of the same level, joined by the next
  loop closure. Wheel odometry (`external_odometry`) carries the pose through the loss itself.
- **Sessions.** After a tracking loss a new session starts; it is reconnected to the floor by loop closure.
- **Stopping.** Ctrl+C saves the map of the run to `output.map_dir`, live as with `bag:=`, unless nothing was mapped
  since the last `~/save_map`. The map holds every floor in its own frame and, in `global_cloud.pcd`, the whole
  building as the live view showed it at the end: each floor where the odometry left it, with its drift.
  `strataslam fuse` refines it into `fused/global_cloud.pcd`; with `output.fuse_on_save: true` in the profile the node
  does that itself when it saves the map (the map's own files stay as the odometry left them), says what the fusion
  could not use, and the live view shows the fused building (ADR-0087).

## Processing a rosbag offline

```bash
ros2 launch strataslam_ros strataslam.launch.py profile:=profile.yaml bag:=/path/to/bag
```

With `bag:=` the node reads the rosbag2 and feeds the pipeline every message in order, one after the other, saves the
map to the profile's `output.map_dir` and exits. Ctrl+C stops it early and saves the map of what was processed so
far. Playing a bag with `ros2 bag play` instead goes through the
subscriptions' queues: when processing is slower than the sensor, scans are dropped and the result changes from run to
run (on one recording two single-thread runs received 2179 and 2376 of 5038 scans, and the climbs came out different).
If you must play the bag (to watch it in another tool), `ros2 bag play -r 0.5` halves the rate and gives the node
time for every scan; the node logs how many scans it received when it saves the map. A bag played with `--clock` for
other nodes that need its time (a `robot_localization` filter fed by it) needs `use_sim_time:=true` in the launch
too: the node and the viewer then run on the bag's `/clock` (without one, the node warns after 5 s of messages). With
`bag:=` the launch refuses it, since the node reads the bag itself.
Offline there is no loss, and the result is identical run after run whatever `runtime.threads` is: the LiDAR
registration groups its sums the same way with one thread or twenty (ADR-0048), so the map does not depend on the
machine's number of cores either. It supports LiDAR (3D point clouds, or the sweeps of a 2D scanner with
`lidar.type: 2d`), camera, IMU, barometer and external odometry. Each colour image (or feature frame
with `features_topic:=`) is paired with the depth image of the closest stamp within 25 ms and with the latest
`camera_info`. Use the colour camera's `camera_info`: some drivers publish the depth one without K, and the node then
warns and drops the frames. The log ends with the number of messages, LiDAR scans and camera frames processed.

## Watching a run live

```bash
pip install --user --break-system-packages rerun-sdk==0.22.1 pyarrow==16.0.0   # once (see below)
ros2 launch strataslam_ros strataslam.launch.py profile:=profile.yaml viewer:=true [bag:=/path/to/bag]
```

`viewer:=true` opens a [Rerun](https://rerun.io) window, live or offline, with:

- **3D**: the cloud of each floor in its own colour, the path travelled in white on the floors, in cyan across
  transitions (stairs, ramps, an elevator ride from the floor it left to the one it reached) and in grey while the
  tracking is lost (a transition, in no floor's map, takes at each end the correction the loop closures made to the
  floor's path next to it, so it leaves the one and reaches the other); where each transition joins two floors, a
  cyan marker where it left and a larger one, labelled
  with its type and height (`elevator 0→1 +3.67 m`), where it arrived (`transitions` in the panel, also in the top
  view), and
  the robot in yellow, as a map pin: a
  vertical pole from where it is up to just above the cloud mapped over it (on any floor), which finds it from any
  angle (a ball at its foot marks the robot's place), and at its top a flat arrowhead pointing where it faces (its x axis, in the horizontal; the
  last direction while it faces nearly straight up or down, an octagon before it has one), in metres like the map,
  so it keeps its shape at any zoom; in the top view, the same arrowhead with a dark border; in magenta, what the
  sensors see right now (the LiDAR scan, the camera's depth) within the extent of the map, so that far returns do
  not move the framing, under `sensor` in the entity tree. One 3D view, so that switching what it shows keeps the camera, with
  the map in layers that the eye of each in the panel shows or hides: `floors`, each floor in its colour (shown; one
  floor at a time under it), `height`, the same cloud coloured by height from blue (lowest point mapped so far) to
  red (highest), as RViz's axis colour does (the colours are spread again over the whole map when it grows by more
  than half a metre), and, with `fusion.colorize_cloud` and a camera, `colour`, the map with the camera's colours
  (grey where no image saw it), as `/strataslam/floor_cloud` carries them (an `rgb` field, as RViz and PCL read).
  `height` and `colour` start hidden: show one and hide `floors` to see it alone.
- **Top view**: the map from above, each floor in its colour.
- **Level line**: the height of the robot over time, coloured by floor (cyan while in a transition, grey while the tracking is lost), in
  one line: each stretch reaches the first pose of the next, so a ride's cyan climbs to the floor it ends on. With a
  barometer, its filtered height is a magenta line, aligned with the robot's height at its first reading: in each
  transition it shows whether the barometer agrees with the odometry, and how much it drifts on a floor.
- **Log**: the node's log (transitions with their type and height change, loop closures, relocalizations, losses),
  when a transition starts going up or down, and whether the floor it ends on is new or an already mapped one
  recognised as the same level. Floors that *could* be one level (a drift of the odometry in z split it) appear as
  warnings, `floors 2 and 3 could be the same level ...`: the node checks each floor against the others as
  `strataslam fuse` does, and only reports it; confirm a pair with `strataslam fuse --same-level 2,3`.
- **Camera** and **Depth used**, next to the log when the profile has a camera (they appear with its first frame):
  the image with its keypoints, coloured by what the tracking did with each one, and the depth image as the
  tracking uses it (black where it is invalid or outside `depth_min`..`depth_max`, so no keypoint is taken there).
  Green: matched and used for the pose; orange: matched but rejected (a PnP outlier, or the frame was lost); red:
  not matched (the strongest become landmarks at the next keyframe); cyan: the camera is not the odometry source
  (LiDAR odometry) and its keypoints only serve loop closures. Hovering a keypoint shows its class. Few greens
  among many reds is what precedes a tracking loss: a corridor without texture, reflections, walls out of range.
  With feature-frame input (`features_topic:=`) there is no image, only the keypoints and the depth.

Everything is drawn in the map frame of the node's TF: each floor where the odometry entered it (with its height
drift), the robot on the optimized map through the loop closures' correction (ADR-0075); the building as fused is
the output of `strataslam fuse`. With `output.fuse_on_save: true`, once the map is saved the fused building opens in a
3D tab of its own, **Fused building**, each floor in its colour, the live map one tab behind to compare, and the
fusion's warnings in the log (a transition it rejected, a stacking it could not decide: where that building may be
wrong). The panel on
the left lists what is drawn, with an eye to show or hide each item: every floor cloud at once (`floors`), one
floor, the path or the robot. The timeline at the bottom rewinds the robot, the level line and the log; the clouds,
the path and the camera images show their latest state (keeping every refresh of them would take gigabytes on a long run). With a bag, processing waits for the window (up to 30 s) so it sees every pose, and
the floor cloud is refreshed every second at most (it is a view's cloud: up to 1.5 million points, the voxel
growing with the floor, while the saved map keeps the profile's `voxel_size`); the map is the same as without the viewer.

The window lives with the launch. **Ctrl+C** closes it along with everything else (the SLAM saves its map). **Closing
the window while the SLAM runs** asks what to do: reopen the viewer (also when the question itself is closed; the
paths and floor clouds come back, the earlier timeline does not), stop the SLAM and save the map, or stop it without
saving (asked again, with the floors and keyframes that would be lost; the node's `~/discard_map`, after which an
explicit `~/save_map` still saves). To map without a window, launch without `viewer:=true`. **When a bag has been
processed** the window stays, to look
at the result, until you close it or press Ctrl+C. The question needs Tk (`python3-tk`, installed by
`scripts/install_deps.sh ros`); without it, closing the window closes only the viewer. A Rerun window that was
already open is reused and left open.

ROS 2 Jazzy ships numpy 1.x, and Rerun 0.23 and later need numpy 2: install 0.22.1, the last release that works
with it (installing a later one would replace the numpy that ROS's compiled packages use), with pyarrow 16.0.0, which
Rerun imports: pip would otherwise bring the latest pyarrow, which refuses to load with numpy 1.x ("pyarrow requires
NumPy 2.0 or newer"), and Rerun with it. `pip install -e "strataslam_tools[viewer]"` installs these
two. Outside ROS, with numpy 2, any recent `rerun-sdk` works.

## Other viewers: RViz2, Foxglove, PlotJuggler

The node publishes the building in standard message types, so that a viewer draws it with no code of ours. All of
it is in the node's TF tree (`map -> floor_<k> -> odom -> base`) and carries the time of the data.

| Topic | Type | What it carries |
| --- | --- | --- |
| `/strataslam/map_cloud` | `sensor_msgs/PointCloud2`, latched | Every floor's cloud as one, in `map`. Fields `x y z`, `floor` (the floor's number, as a float32) and `rgb`: each floor's colour, the live view's, or the camera's colours with `fusion.colorize_cloud`. A view's cloud, at most 1.5 million points, built only while someone listens |
| `/strataslam/markers` | `visualization_msgs/MarkerArray`, latched | In `map`: every floor's path as a white line (namespace `path`, one marker per floor) and as a white band with black borders (`path_band`), for a viewer to draw the one that suits it, and for each transition an arrow from where it left to where it arrived (`transition`) with its label, `elevator 0->1 +3.71 m` (`transition_label`) |
| `/strataslam/transitions` | `strataslam_msgs/Transition`, latched (the last 100) | One message per transition the map records, when its first keyframe on the floor reached joins the map: type, the two floors, the height measured, and its two ends, each in its floor's frame |
| `/strataslam/floor_cloud`, `/strataslam/path` | `PointCloud2` (latched), `nav_msgs/Path` | The current floor alone, in `floor_<k>` |
| `/strataslam/floor_state` | `strataslam_msgs/FloorState` | For a plot: `altitude` and, with a barometer, `baro_height` |
| `/strataslam/scan`, `/strataslam/depth_cloud` | `PointCloud2`, best effort | What the sensors see right now, in the odometry frame |
| `/strataslam/camera/keypoints_image`, `/strataslam/camera/depth_used` | `sensor_msgs/Image` | The camera view: the image with its keypoints painted by their use (the colours of the live view), and the depth the tracking uses (`16UC1`, millimetres, 0 where it is not used) |
| `/rosout` | `rcl_interfaces/Log` | The node's log: loop closures, transitions, losses |

**RViz2.** A configuration comes with the package:

```bash
rviz2 -d $(ros2 pkg prefix --share strataslam_ros)/config/strataslam.rviz
```

It shows the building with each floor in its colour, the path in white and the transitions in cyan, as the live view
draws them, the current scan in magenta and the robot as an arrow, with `map` as the fixed frame. The building is
drawn see-through (the display's `Alpha`), so that the path shows under the ceilings from above. The path's band with
black borders is hidden (the display's `Namespaces`, `path_band`): tick it for a light background. With a camera, tick the two **Camera** displays. To colour the
building by floor number or by height instead, set the display's colour transformer to `Intensity` with the channel
`floor`, or to `AxisColor`. The latched topics need the display's durability set to `Transient Local`, as the
configuration has it; a display added by hand with RViz's defaults shows nothing until the next message.

**PlotJuggler** (version 4) draws the same topics: a 3D view with `/strataslam/map_cloud` (colour mode `rgb`, or by
the field `floor`), `/strataslam/markers` and `/tf`; a plot with `/strataslam/floor_state/altitude` and
`baro_height`; its log panel with `/rosout`; a 2D view with each image. Its background is white and it draws lines
one pixel wide: there the path is the band of `path_band`, white with black borders. Its clouds are opaque, so from
above a ceiling covers the path under it. **Foxglove** reads the same types; no layout for it is shipped.

**Offline** (`bag:=`) the node processes the recording faster than the sensors made it and exits at the end. Record
what it publishes and play that into the viewer:

```bash
ros2 bag record -o run_view /strataslam/map_cloud /strataslam/markers /strataslam/transitions /strataslam/floor_cloud \
  /strataslam/path /strataslam/odometry /strataslam/floor_state /tf /tf_static /rosout    # in another terminal, first
ros2 bag play run_view
```

What these viewers do not show, and `viewer:=true` does: a floor hidden or shown on its own, the fused building
once the map is saved, and the class of a keypoint under the mouse. The floors are placed as the live estimate has
them (where the odometry entered each one); the fused building is the output of `strataslam fuse`.

With `output.publish_tf: false` the `map` frame is another node's, so `/strataslam/map_cloud` and
`/strataslam/markers` are not published; the current floor's cloud and path and the transitions still are, in
`floor_<k>`.
