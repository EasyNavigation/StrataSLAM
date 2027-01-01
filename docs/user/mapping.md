# Mapping

How a run works, live or from a recording. To do it step by step, start with a tutorial: [in
simulation](../tutorials/simulation.md), [a recording of a real building](../tutorials/real-building.md) or [live, with
your robot](../tutorials/live.md).

```bash
strataslam doctor profile.yaml
# = ros2 launch strataslam_ros strataslam.launch.py ...
strataslam map profile.yaml --vocabulary vocab.bin
ros2 service call /strataslam_node/save_map std_srvs/srv/Trigger
```

The launch file validates the profile with the core's own code first; an invalid profile prints its errors
and nothing starts.

`strataslam map` starts the node live, with a profile and, if given, a vocabulary. The launch file takes more: a recording, a
viewer, a namespace. They are in [every option of the launch](launch-options.md).

## Topics

`/strataslam/odometry`, `/strataslam/path`, `/strataslam/floor_state` (floor, state, transition
type), `/strataslam/floor_cloud` (current floor), `/strataslam/map_saved` (where the last map was saved, latched:
the live view shows its fused building from there). The whole building, latched, for any viewer
([other viewers](viewers.md)): `/strataslam/map_cloud` (every floor's cloud in
`map`, with the floor of each point), `/strataslam/transitions` (one `strataslam_msgs/Transition` per transition
the map records) and `/strataslam/markers` (every floor's path and the transitions, as markers). Every message
carries the time of the data it was made from, also offline.

## What reaches the node

Live, the node takes every message in a thread of its own (the IMU, the barometer and
the wheel odometry in another, so that they never wait behind a cloud or an image) and processes them in the
order they came, so that a keyframe or a loop closure that takes half a second loses nothing. `/diagnostics`
(`diagnostic_msgs/DiagnosticArray`, once a second, for `rqt_runtime_monitor` or a diagnostic aggregator) has, per
sensor, the messages received, those the node dropped (overloaded, below) and those that never reached it (gaps in the sensor's stamps: the driver or the transport lost them, or
the node's own process was too short of CPU to read them in time). A
loss is also said in the log, and the counts are in the summary of every save (ADR-0123). The node subscribes to a
sensor reliably when every publisher of the topic is reliable (as `ros2 bag record` does), best effort otherwise;
many scans missed with a best-effort publisher point at the network, not at the SLAM.

## When the machine is too slow

Once a scan or an image has waited half a second, the node drops the older ones
waiting, evenly, and searches loops only while there is time for it, so that the pose stays on time: until it keeps up
again, the `slam` status of `/diagnostics` warns that it is overloaded. The same status has the pose's delay since its
frame came and what the tracking and the loop checks take. The map of a run overloaded for long has fewer keyframes
and loops; processing the recorded bag (`bag:=`) drops nothing (ADR-0199).

## What state it is in

In the same `/diagnostics`, a sensor is an error when it has been silent for 2 s (five of its periods, if longer) or never
spoke, and a warning when the SLAM refused samples of it (frozen, saturated, stamps that go back; the reasons and
counts are in its values). The `slam` status is an error when the tracking is lost, and a warning when it is degraded
(a featureless corridor), the robot waits to be relocalized, or the floor's height or place was not measured.

## How sure the odometry is

`/strataslam/odometry` has its pose covariance in the odometry's frame: what it has
drifted since it started. It grows with the distance, faster where the scans do not observe the motion, and with the
time it is lost; a loop closure corrects `floor_<k> -> odom` and does not shrink it. It is the noise the
map's own graph assumes, on the safe side. A filter that has other odometries (`robot_localization`) should take the
velocity in the message, which has a covariance of its own that does not grow (ADR-0197).

## TF

The node owns the frames above the robot's odometry, as a SLAM does in REP-105:
`map -> floor_<k> -> odom -> base_frame`. `map` (`robot.map_frame`) is the first floor; every other floor hangs from
it where the robot entered it, as the floor it came from had it on its corrected map, its height included,
and all are placed again by their transitions whenever one is recorded or a loop closes (ADR-0139; `strataslam fuse`
refines that offline). `floor_<k> -> odom` carries the loop closures' correction of the odometry
(heading and position), so it changes with each (ADR-0075). A floor reached blind across a turn nothing measured
(a camera lost in a ramp's turn, no IMU) has no `map -> floor_<k>` until the fusion or anchors place it: the log
says so, and `floor_<k> -> odom` is still published (ADR-0168). If nothing else
publishes `odom -> base_frame`, the node does, from its odometry; if the robot does (wheel odometry), the node publishes `floor_<k> -> odom` as the correction on top of it, and its own odometry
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
transitions, ADR-0139) moves it at once by what was corrected. So do a GNSS receiver's fixes, outdoors (ADR-0230), and
the walls of a floor reached with its heading lost, as by hand out of an elevator, which put it straight (ADR-0229):
these can be metres. A controller that works in `odom` does not see it; a planner or a costmap in `map` does. At the end of
a run the log says how far (`output continuity: ...`: the largest jump on a floor, its 99th percentile, and the
largest where the floor changed), and the saved map lists each jump of 0.05 m or 1 deg and more in
`output_jumps.csv` (ADR-0137).

## Viewers

Best effort and latest
message only: `/strataslam/scan` (the current LiDAR scan), `/strataslam/depth_cloud` (the current depth image as
points) and `/strataslam/camera_view` (the image with its keypoints coloured by use). The camera view also goes
out as two plain images: `/strataslam/camera/keypoints_image` (`rgb8`, the keypoints painted on it) and
`/strataslam/camera/depth_used` (`16UC1`, millimetres).

## Several instances in one ROS domain

Each needs its own namespace: `namespace:=robot1` puts the node, its
topics and its services under `/robot1` (`/robot1/strataslam/odometry`, `/robot1/strataslam_node/save_map`). A
second node with the same name is refused: it prints "another /strataslam_node is running in ROS_DOMAIN_ID ..."
and its launch ends, while the first keeps running. With `bag:=` it is only a warning, since both would just
publish on the same topics. The frames are not namespaced: two robots in one domain need different
`robot.odom_frame`/`base_frame` in their profiles.

## Services

`~/save_map`, `~/new_session`, `~/mark_floor_change` (tell it you just changed floor, with an
optional transition type: `target_floor` is the floor reached, one already mapped, or -1 for a new one a
storey above, below with `below: true`; a floor that does not exist is refused), `~/discard_map` (do not
save the map when the node stops; an explicit `~/save_map` still saves). They answer while a rosbag is processed
(`bag:=`) too. `~/save_map` during the run writes
the map as it stands and leaves the run as it was: a floor change still under way (an elevator ride, stairs)
is not in that map yet, and the node says how many keyframes it leaves out; the map saved when the node stops
has it.

## Floors

The system never closes a loop between two floors it has told apart. A floor change it does not
detect (a ramp under 1.5 %, or under 3 % without an IMU or hand-held, a ride it discards, a height sensor that goes silent during the ride)
leaves two floors in one submap, and loops can then join them: see the known limitations in [troubleshooting](troubleshooting.md). Stairs, ramps, elevators (with
a barometer or an IMU) and vertical flight are detected and recorded. With neither an IMU nor a
barometer an elevator ride is unobservable: a new floor is opened when the session cannot relocalize and the
transition is recorded as `unknown`; give anchors when fusing (see [fusion](fusion.md)). So is a floor change
during a tracking loss of 6 s or more that no height sensor measured: none in the profile, one silent at any time of
the loss, or an IMU alone for too long. The IMU tells one floor from the next through some 13 s of walking blind, and
most of a minute standing or in a cabin (ADR-0281); a barometer, always. The session is placed on another floor whose
place alone verifies, unless a second floor looks the same there, but never put back on the floor it left by its place alone, as
floors built alike look the same; it gets a floor of its own, and the log says so (ADR-0165).
With a barometer, a walked climb it did not see is taken as the odometry's drift, not as stairs (ADR-0090).
**A building of one storey, without an IMU or a barometer**: the same rule makes every tracking loss of 6 s or
more (a blackout of several seconds, a dark room) a floor of its own, in a building that has only one. Say so in the profile: `multifloor.mode: planar` (a ground robot on a flat floor) or `single` (slopes,
ramps, a hand-held camera) keep one map, and a loss there opens a session of the same level, joined by the next
loop closure. Wheel odometry (`external_odometry`) carries the pose through the loss itself.

## Sessions

After a tracking loss a new session starts; it is reconnected to the floor by loop closure.

## Stopping

Ctrl+C saves the map of the run to `output.map_dir`, live as with `bag:=`, unless nothing was mapped
since the last `~/save_map`. The map holds every floor in its own frame and, in `global_cloud.pcd`, the whole
building as the live view showed it at the end: each floor where its transitions place it.
`strataslam fuse` refines it into `fused/global_cloud.pcd`; with `output.fuse_on_save: true` in the profile the node
does that itself when it saves the map (the map's own files stay as they were), says what the fusion
could not use, and the live view shows the fused building (ADR-0087). Each floor's occupancy grid is saved with the
map (`output.grid`) and, with `output.traversability`, [what its ground is like and your robot's costmap](traversability.md).

**Wait until the launch ends by itself**: the map is written first, then the grids and the rest, which can take minutes for
a large building. The launch gives the node 10 minutes.

## Autosave

A live run keeps its map in memory until it stops: a crash, an out-of-memory kill or a power cut
would lose all of it. So the map as it stands is also saved every 5 minutes (`output.autosave_period_s: 300`, as
`~/save_map` does: what is still undecided, a floor change under way, is not in it), and such a stop loses at most
that much. An autosave is the map alone: after a crash, make its grids with `strataslam export --format grid`, and the rest
with `strataslam traversability` and `strataslam fuse`. The autosaves go to one folder, named by `output.map_dir` when the first one is written, and the map saved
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
run.
If you must play the bag (to watch it in another tool), `ros2 bag play -r 0.5` halves the rate and gives the node
time for every scan; the node logs how many scans it received when it saves the map. A bag played with `--clock` for
other nodes that need its time (a `robot_localization` filter fed by it) needs `use_sim_time:=true` in the launch
too: the node and the viewer then run on the bag's `/clock` (without one, the node warns after 5 s of messages). With
`bag:=` the launch refuses it, since the node reads the bag itself.
Offline there is no loss, and the result is identical run after run whatever `runtime.threads` is: the LiDAR
registration groups its sums the same way with one thread or twenty (ADR-0048), so the map does not depend on the
machine's number of cores either. It supports LiDAR (3D point clouds, or the sweeps of a 2D scanner with
`lidar.type: 2d`), camera, IMU, barometer, GNSS and external odometry. Each colour image (or feature frame
with `features_topic:=`) is paired with the depth image of the closest stamp within 25 ms and with the latest
`camera_info`. Use the colour camera's `camera_info`: some drivers publish the depth one without K, and the node then
warns and drops the frames. The log ends with the number of messages, LiDAR scans and camera frames processed.

## See also

- [Watching a run](viewers.md): the live view, RViz2 and PlotJuggler.
- [Continuing a saved map, or localizing on it](saved-maps.md).
- [Placing the map on the Earth](../tutorials/gnss.md) with a GNSS receiver.
