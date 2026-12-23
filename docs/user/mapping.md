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
strataslam export $MAP --format grid   # -> $MAP/export/floor_000.pgm/.yaml, ... (occupancy grids for nav2; the
                                       #    node saved them with the defaults as $MAP/floor_000/occupancy.pgm)
strataslam fuse $MAP        # -> $MAP/fused/global_cloud.pcd, floor_transforms.yaml, fusion_report.yaml
strataslam traversability $MAP   # -> $MAP/traversability/floor_000/*.tif, costmap.pgm/.yaml, ... (the ground's
                                 #    layers and a robot's costmap for nav2)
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
- **What reaches the node.** Live, the node takes every message in a thread of its own (the IMU, the barometer and
  the wheel odometry in another, so that they never wait behind a cloud or an image) and processes them in the
  order they came, so that a keyframe or a loop closure that takes half a second loses nothing. `/diagnostics`
  (`diagnostic_msgs/DiagnosticArray`, once a second, for `rqt_runtime_monitor` or a diagnostic aggregator) has, per
  sensor, the messages received, those the node dropped (overloaded, below) and those that never reached it (gaps in the sensor's stamps: the driver or the transport lost them, or
  the node's own process was too short of CPU to read them in time). A
  loss is also said in the log, and the counts are in the summary of every save (ADR-0123). The node subscribes to a
  sensor reliably when every publisher of the topic is reliable (as `ros2 bag record` does), best effort otherwise;
  many scans missed with a best-effort publisher point at the network, not at the SLAM.
- **When the machine is too slow.** Once a scan or an image has waited half a second, the node drops the older ones
  waiting, evenly, and searches loops only while there is time for it, so that the pose stays on time: until it keeps up
  again, the `slam` status of `/diagnostics` warns that it is overloaded. The same status has the pose's delay since its
  frame came and what the tracking and the loop checks take. The map of a run overloaded for long has fewer keyframes
  and loops; processing the recorded bag (`bag:=`) drops nothing (ADR-0199).
- **What state it is in.** In the same `/diagnostics`, a sensor is an error when it has been silent for 2 s or never
  spoke, and a warning when the SLAM refused samples of it (frozen, saturated, stamps that go back; the reasons and
  counts are in its values). The `slam` status is an error when the tracking is lost, and a warning when it is degraded
  (a featureless corridor), the robot waits to be relocalized, or the floor's height or place was not measured.
- **How sure the odometry is.** `/strataslam/odometry` has its pose covariance in the odometry's frame: what it has
  drifted since it started. It grows with the distance, faster where the scans do not observe the motion, and with the
  time it is lost; a loop closure corrects `floor_<k> -> odom` and does not shrink it. It is the noise the
  map's own graph assumes, on the safe side. A filter that has other odometries (`robot_localization`) should take the
  velocity in the message, which has a covariance of its own that does not grow (ADR-0197).
- **TF.** The node owns the frames above the robot's odometry, as a SLAM does in REP-105:
  `map -> floor_<k> -> odom -> base_frame`. `map` (`robot.map_frame`) is the first floor; every other floor hangs from
  it where the robot entered it, as the floor it came from had it on its corrected map, its height included
  (`strataslam fuse` refines that offline). `floor_<k> -> odom` carries the loop closures' correction of the odometry
  (heading and position), so it changes with each (ADR-0075). A floor reached blind across a turn nothing measured
  (a camera lost in a ramp's turn, no IMU) has no `map -> floor_<k>` until the fusion or anchors place it: the log
  says so, and `floor_<k> -> odom` is still published (ADR-0168). If nothing else
  publishes `odom -> base_frame`, the node does, from its odometry; if the robot does (wheel odometry, as the Summit and
  the Tiago), the node publishes `floor_<k> -> odom` as the correction on top of it, and its own odometry
  (`/strataslam/odometry`) is in a sibling frame `strataslam_odom`. The start-up log says which. A robot's odometry
  that starts after the node decided (live) is seen on `/tf`: the node leaves `odom -> base_frame` to it from then on,
  publishes the correction on top of it, and says so (ADR-0124).
  **With another localizer** that owns `map -> odom` (AMCL, a navigation stack's localizer), `odom` would have two
  parents: the node warns, and `output.publish_tf: false` in the profile makes it publish only its own branch
  `floor_<k> -> strataslam_odom` (as `publish_tf` in RTAB-Map or `publish_to_tf` in Cartographer). That branch is not
  joined to `map` on purpose: its only joint would be under `odom`, and a world frame such as `floor_<k>` hanging from
  a drifting frame is against REP-105 (it would slide in `map` with the wheels' drift). RViz with the fixed frame `map`
  shows it as "No transform from [floor_0]": view it with the fixed frame `floor_0` (a second view or window), or in
  the viewer (`viewer:=true`), which draws it on its own. To let StrataSLAM localize the navigation instead, stop the
  other localizer and keep `publish_tf: true`.
  **Jumps in `map`.** `odom` does not jump with the corrections, but the robot in `map` does: a loop closure, a
  route driven again or a ride or stairs that correct where a floor is (the floors are placed by all their
  transitions, ADR-0139) moves it at once by what was corrected. A controller that works in `odom` does not see it; a planner or a costmap in `map` does. At the end of
  a run the log says how far (`output continuity: ...`: the largest jump on a floor, its 99th percentile, and the
  largest where the floor changed), and the saved map lists each jump of 0.05 m or 1 deg and more in
  `output_jumps.csv` (ADR-0137).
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
  optional transition type: `target_floor` is the floor reached, one already mapped, or -1 for a new one a
  storey above, below with `below: true`; a floor that does not exist is refused), `~/discard_map` (do not
  save the map when the node stops; an explicit `~/save_map` still saves). `~/save_map` during the run writes
  the map as it stands and leaves the run as it was: a floor change still under way (an elevator ride, stairs)
  is not in that map yet, and the node says how many keyframes it leaves out; the map saved when the node stops
  has it.
- **Floors.** The system never closes a loop between two floors it has told apart. A floor change it does not
  detect (a slow ramp, a ride it discards, a height sensor that goes silent during the ride) leaves two floors in
  one submap, and loops can then join them: see the known limitations in [troubleshooting](troubleshooting.md). Stairs, ramps, elevators (with
  a barometer or an IMU) and vertical flight are detected and recorded. With neither an IMU nor a
  barometer an elevator ride is unobservable: a new floor is opened when the session cannot relocalize and the
  transition is recorded as `unknown`; give anchors when fusing (see [fusion](fusion.md)). So is a floor change
  during a tracking loss of 6 s or more (`min_floor_change_s`) while no height sensor sent all along (none in the
  profile, or one silent at any time of the loss): the session is placed on another floor whose place alone
  verifies, but never put back on the floor it left by its place alone, as floors built alike look the same; it
  gets a floor of its own, and the log says so (ADR-0165).
  With a barometer, a walked climb it did not see is taken as the odometry's drift, not as stairs (ADR-0090).
  **A building of one storey, without an IMU or a barometer**: the same rule makes every tracking loss of 6 s or
  more (a blackout of several seconds, a dark room) a floor of its own, in a building that has only one. Say so in the profile: `multifloor.mode: planar` (a ground robot on a flat floor) or `single` (slopes,
  ramps, a hand-held camera) keep one map, and a loss there opens a session of the same level, joined by the next
  loop closure. Wheel odometry (`external_odometry`) carries the pose through the loss itself.
- **Sessions.** After a tracking loss a new session starts; it is reconnected to the floor by loop closure.
- **Stopping.** Ctrl+C saves the map of the run to `output.map_dir`, live as with `bag:=`, unless nothing was mapped
  since the last `~/save_map`. The map holds every floor in its own frame and, in `global_cloud.pcd`, the whole
  building as the live view showed it at the end: each floor where the odometry left it, with its drift.
  `strataslam fuse` refines it into `fused/global_cloud.pcd`; with `output.fuse_on_save: true` in the profile the node
  does that itself when it saves the map (the map's own files stay as the odometry left them), says what the fusion
  could not use, and the live view shows the fused building (ADR-0087). Each floor's occupancy grid is saved with the
  map (`output.grid`) and, with `output.traversability`, [what its ground is like and your robot's costmap](traversability.md).
- **Autosave.** A live run keeps its map in memory until it stops: a crash, an out-of-memory kill or a power cut
  would lose all of it. So the map as it stands is also saved every 5 minutes (`output.autosave_period_s: 300`, as
  `~/save_map` does: what is still undecided, a floor change under way, is not in it), and such a stop loses at most
  that much. The autosaves go to one folder, named by `output.map_dir` when the first one is written, and the map saved
  when the node stops replaces the last of them there; a `~/save_map` during the run goes to a folder of its own, named
  when it is asked for (the same one if `map_dir` has no `{time}`). It is made and written in a thread of its own, as
  `~/save_map` is during the run: the processing goes on, and meanwhile the node takes about twice its memory. After
  `~/discard_map` the last autosave stays where it is, and the node says where. `autosave_period_s: 0` never autosaves;
  with `bag:=` and with `localization_only` there is no autosave (ADR-0122, ADR-0202, ADR-0217).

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

## Continuing a saved map

A later run can continue a map saved before: set `output.load_map` to its folder.

```yaml
output: {load_map: "~/strataslam_maps/20261213_101500", map_dir: "~/strataslam_maps/{date}_{time}"}
```

The run starts with the saved floors, their keyframes, their transitions and their levels, and the saved keyframes keep
their poses: the map loaded is the reference the run adds to. The run is placed on it by relocalization, as after a
tracking loss: its first keyframes wait until one is recognised on a floor of the map, then join that floor. The map
saved at the end (in `map_dir`, a new folder; the loaded one is not changed) has both runs. If the run starts where the
map has no place, it is not relocalized and gets a floor of its own, unlinked to the others: not placed in `map` (no
`map -> floor_<k>`, `placed: false`) until the fusion or anchors place it (ADR-0178). On floors built alike a
place verifies on several floors and does not tell which one the robot is on: then say it, with `output.start_floor`.
Nothing checks the floor given on floors built alike: the run says so when the place also verifies on another floor,
and asks whether it is right when the place verified on another floor and never on it (ADR-0181).
The run is then placed on that floor only, and if it starts in a part of it not mapped yet, it is kept on that floor,
linked to the floor's last saved keyframe as after a short loss, until a loop places it. It supports maps made with the
LiDAR's odometry, continued with the LiDAR's odometry; a map from the camera's odometry is refused. The run is placed on
the map by the LiDAR, whatever `fusion.loop_closure_from` says: the camera's places are saved but not loaded (the map
has no intrinsics). With a camera and a LiDAR the loops are the camera's by default, and then the run's later loops with
the loaded keyframes are not searched: set `loop_closure_from: both` to have them. A map is loaded as a whole: a large
one takes as much memory as the run that made it.

## Placing the map on the Earth (GNSS)

![The walls of a building, the cars parked beside it and the robot's path, from a StrataSLAM map, over an aerial photo of the place](../media/gnss_aerial.jpg)

*A ground robot's map over an aerial photo. This robot's GPS has no RTK, so its placement was adjusted by 1.8 m to match
the photo. Aerial photo: PNOA, CC BY 4.0 [scne.es](https://www.scne.es).*

With a GNSS receiver on the robot, enable it in the profile:

```yaml
sensors:
  gnss: {enabled: true, topic: /gps/fix}   # sensor_msgs/NavSatFix; its header.frame_id is the antenna's TF frame
```

Its fixes do not move the map. When the map is saved, each fix is placed on the trajectory at its stamp (the antenna's
place on the robot from TF), and the map frame's origin and heading are fitted to them (ADR-0191): `georef.yaml` in
the map folder gives the origin's latitude, longitude and height, the heading of the map's x axis (counterclockwise
from east), their covariance, the UTM zone and the residuals; each floor's `gps.csv` lists its fixes, which were used
and how far each was from the fit. A point (x, y, z) of the map is at east, north, up
(x cos h - y sin h, x sin h + y cos h, z) of the origin ([data format](../data_format.md)):

```python
from strataslam_tools import mapio
geo = mapio.read_georef("~/strataslam_maps/20261222_101500")
enu = mapio.map_to_enu(geo, points)   # N x 3 map points -> east, north, up (m) of geo["origin"]
```

Fixes taken indoors, under bridges or among tall buildings are often metres off: those more than 2 m from the
others' fit are not used, and `residuals` tells how well the rest agree. With under 10 fixes that agree, or with the
robot within a few metres of where it started (the heading is not fixed), `georeferenced: false` says why. Only
floors placed in the map frame take part; `strataslam fuse` writes `fused/georef.yaml` with the floors as it fused
them.

The map is as well placed as your receiver: without corrections it can be a few metres off for a whole run, which its
fixes, agreeing with each other, do not show, nor do `sigma` and `residuals`. With RTK this is centimetres. Aerial
photos and official maps may use another datum: in Europe ETRS89, now about a metre from the receiver's WGS84.

## Localizing on a saved map

A robot that only needs its place on a map made before runs with `output.localization_only: true` beside
`output.load_map` (ADR-0192):

```yaml
output: {load_map: "~/strataslam_maps/20261213_101500", localization_only: true}
```

The map is frozen: nothing of the run is saved (`~/save_map` refuses, and the node saves nothing when it stops), its
floors stay where the map placed them, and no floor is added. The run is placed on the map by relocalization, on any
floor (or on `output.start_floor`); until then `floor_state.localized` is false and nothing is published in `map`. Where
the map has a keyframe within 2 m, the run adds none: it goes on from the map's (ADR-0135 over the map), so a robot on
the mapped routes keeps the memory of the map; off them it adds keyframes as it maps, held in memory only. A run that is
not placed keeps trying, holding its latest keyframes only. A floor change (stairs, ramp, elevator) ends with the robot
placed again by a place of the floor it reached; `localized` is false between floors and until then, and on a level the
map does not have, until the robot is back on one it has. One keyframe's place does not place the robot (an elevator
cabin or hall has twin spots, and nothing moves a frozen map's placement back): each keyframe's verified places vote for
where they put the robot, and it is placed where 3 keyframes voted, twice as many as anywhere else. A place that
verifies on several floors (an elevator hall alike on each) does not tell which one the robot is on: the run says so,
and then needs 5 votes, or its floor given, by `output.start_floor` or at run time by `~/mark_floor_change` with the
floor (`target_floor`), which while it is not localized only says where it is. On floors built alike all through, where
the map covers a part of one floor only, that floor alone verifies there whichever floor the robot is on: give the
floor. `map` is the map's floor 0, whichever floor the run starts on. A map written by 0.10.0 or before does not say which of
its keyframes were taken in an elevator cabin (ADR-0179): they are places to it, and a cabin looks the same on every
floor; map the building again for localization.

## Watching a run live

```bash
pip install --user --break-system-packages "rerun-sdk[numpy1]==0.45.0"   # once (see below)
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
  floor at a time under it), `height`, the same cloud coloured by height in StrataSLAM's colours, those of its videos
  and logo: blue (lowest point mapped so far), cyan, aqua green and magenta (highest); the colours are spread again
  over the whole map when it grows by more than half a metre. And, with `fusion.colorize_cloud` and a camera, `colour`, the map with the camera's colours
  (grey where no image saw it), as `/strataslam/floor_cloud` carries them (an `rgb` field, as RViz and PCL read).
  `height` and `colour` start hidden: show one and hide `floors` to see it alone.
- **Top view**: the map from above, each floor in its colour.
- **Level line**: the height of the robot over time, coloured by floor (cyan while in a transition, grey while the tracking is lost), in
  one line: each stretch reaches the first pose of the next, so a ride's cyan climbs to the floor it ends on. With a
  barometer, its filtered height is a magenta line, aligned with the robot's height at its first reading: in each
  transition it shows whether the barometer agrees with the odometry, and how much it drifts on a floor.
- **IMU angular velocity** and **IMU acceleration**, under the level line when the IMU is enabled: x, y and z (red,
  green, blue) in the IMU's frame, from `/strataslam/imu`, as means over 50 ms. Like the level line, the plots show the
  whole run from its start and widen as it goes on, so a ride's push or a turn stays in view.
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
floor, the path or the robot. The 3D view takes most of the window, the log and the camera images a narrow row under
it. The timeline at the bottom starts folded (its play controls and time bar only; unfold it to see each stream) and
rewinds the robot, the level line and the log; the clouds,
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

ROS 2 Jazzy ships numpy 1.x. The extra `numpy1` keeps pyarrow, which Rerun imports, at a release that loads with it.
`pip install -e "strataslam_tools[viewer]"` installs the same.

## Other viewers: RViz2, Foxglove, PlotJuggler

The node publishes the building in standard message types, so that a viewer draws it with no code of ours, and the
package ships a configuration for RViz2 and a layout for PlotJuggler that draw all of it. Everything is in the node's
TF tree (`map -> floor_<k> -> odom -> base`) and carries the time of the data.

| Topic | Type | What it carries |
| --- | --- | --- |
| `/strataslam/map_cloud` | `sensor_msgs/PointCloud2`, latched | Every floor's cloud as one, in `map`. Fields `x y z`, `floor` (the floor's number, as a float32) and `rgb`: each floor's colour, the live view's. A view's cloud, at most 1.5 million points, built only while someone listens |
| `/strataslam/map_cloud_camera` | `PointCloud2`, latched | The same building with the camera's colours (`fusion.colorize_cloud`; grey where no image coloured a point), built only while someone listens |
| `/strataslam/markers` | `visualization_msgs/MarkerArray`, latched | In `map`: every floor's path as a white line (namespace `path`, one marker per floor) and as a white band with black borders (`path_band`), for a viewer to draw the one that suits it; each transition as an arrow straight up or down from where it left to the height it reached (`transition`), a line from there to where it arrived (`transition_across`), a ball at each end (`transition_ends`) and its label, `elevator 0->1 +3.71 m` (`transition_label`) |
| `/strataslam/top_view` | `MarkerArray`, latched | The same paths and transitions lifted above the building, for a view from above: no floor's cloud covers them |
| `/strataslam/robot` | `MarkerArray`, latched | The robot, as the live view draws it: a ball where it is, a pole to above the building and there an arrowhead pointing where it faces, sized to the building (4 % of its side, at least 1.5 m) so that it shows with the whole building in view |
| `/strataslam/level` | `strataslam_msgs/LevelLine` | The level line, for a plot: the robot's height in the series of the floor it is on (`floors[k]`, one per floor found), in `transition` while it changes floor, and the barometer's height in the same reference |
| `/strataslam/imu` | `sensor_msgs/Imu`, best effort | The IMU the SLAM uses, as it came (also from a bag read with `bag:=`, which no topic carries), only while someone listens |
| `/strataslam/transitions` | `strataslam_msgs/Transition`, latched (the last 100) | One message per transition the map records, when its first keyframe on the floor reached joins the map: type, the two floors, the height measured, and its two ends, each in its floor's frame |
| `/strataslam/floor_cloud`, `/strataslam/path` | `PointCloud2` (latched), `nav_msgs/Path` | The current floor alone, in `floor_<k>` |
| `/strataslam/floor_state` | `strataslam_msgs/FloorState` | The floor, its state, `altitude`, whether its height was measured (`height_known`, ADR-0174), whether it is placed against the other floors (`placed`, ADR-0168, ADR-0178) and, with a barometer, `baro_height` |
| `/strataslam/scan`, `/strataslam/depth_cloud` | `PointCloud2`, best effort | What the sensors see right now, in the odometry frame |
| `/strataslam/camera/keypoints_image`, `/strataslam/camera/depth_used` | `sensor_msgs/Image` | The camera view: the image with its keypoints painted by their use (the colours of the live view), and the depth the tracking uses (`16UC1`, millimetres, 0 where it is not used) |
| `/rosout` | `rcl_interfaces/Log` | The node's log: loop closures, transitions, losses |

**At the end of a bag** (`bag:=`) with a viewer listening, the node fuses the floors (`strataslam fuse`, in memory;
written to `<map>/fused/` only with `output.fuse_on_save`) and publishes the building once more as the fusion places
it: the viewer ends on the floors aligned. The TF tree keeps the live placement (the floors placed by their
transitions as the run went, ADR-0139, without the stacking by level and the merging of floors at one height of the
saved map's fusion), and the map's own files keep where the odometry entered each floor (ADR-0064). The log says which:
`the building is shown with its N floors placed by the fusion`.

**RViz2.** With the SLAM:

```bash
ros2 launch strataslam_ros strataslam.launch.py profile:=... bag:=... rviz:=true
```

opens RViz2 with the package's configuration, and a bag starts once it listens. When the bag ends the window stays, to
look at the result; closing it ends the launch (closed while the SLAM runs, the SLAM goes on). Apart from the SLAM:
`rviz2 -d $(ros2 pkg prefix strataslam_ros)/share/strataslam_ros/config/strataslam.rviz`. It shows the building with each
floor in its colour, the paths in white, the transitions in cyan, the current scan in magenta, the robot and, with a
camera, its two images in panels of the window, with `map` as the fixed frame. The panel **Views** has two saved
views, **3D** and **Top**; for the top view tick **Top view** in Displays (the paths above the building). The building
is drawn see-through (the display's `Alpha`), so that the path shows under the ceilings. **Building (camera colours)**
draws it with the camera's colours instead. The latched topics need the display's durability set to `Transient
Local`, as the configuration has it; a display added by hand with RViz's defaults shows nothing until the next message.
RViz2 draws no plot nor log: the level line, the IMU and the log are in the PlotJuggler layout.

**PlotJuggler** (version 4) with the package's layout, in a shell with ROS 2 and StrataSLAM sourced, on the node's
`ROS_DOMAIN_ID`:

```bash
plotjuggler4 -l $(ros2 pkg prefix strataslam_ros)/share/strataslam_ros/config/strataslam.pj4.xml
ros2 launch strataslam_ros strataslam.launch.py profile:=... bag:=... wait_for_viewer:=true   # another terminal
```

Opening the layout starts its ROS 2 Topic Subscriber on the node's topics, with no dialog; `wait_for_viewer:=true`
starts the bag once a viewer listens (up to 60 s; the layout can also be opened after the launch). One tab, as the
live view: the building in 3D with its paths, transitions, the scan and the robot; a top view; the level line, each
floor in its colour and the transitions in cyan, with the barometer in magenta (only the floors found have a line);
the IMU's acceleration and angular velocity; the log; and the camera's two images (empty without a camera). Its
background is white and it draws lines one pixel wide: there the path is the band of `path_band`. Its clouds are
opaque: from above, the top view's paths are drawn above the building. PlotJuggler 4.2 shows a curve's full path in
the legend (`strataslam/imu/linear_acceleration/x`): a layout cannot rename it. The layout is written by
`strataslam_ros/scripts/make_pj4_layout.py`. **Foxglove** reads
the same standard types, but it has not been tried with this package and no layout for it is shipped.

With a namespace (`namespace:=robot1`) the topics are `/robot1/strataslam/...`: the shipped configurations name
`/strataslam/...` and need the prefix.

What these viewers do not show, and `viewer:=true` does: a floor hidden or shown on its own, the building coloured by
height, and the class of a keypoint under the mouse.

With `output.publish_tf: false` the `map` frame is another node's, so `/strataslam/map_cloud` and
`/strataslam/markers` are not published; the current floor's cloud and path and the transitions still are, in
`floor_<k>`.
