# Troubleshooting

| Symptom | Likely cause |
| --- | --- |
| `strataslam: command not found`, or `ros2` does not know `strataslam_ros` | the workspace is not sourced in this terminal: `source ~/strataslam_ws/install/setup.bash` (each new terminal, or once in `~/.bashrc`) |
| `strataslam: cannot find 'strataslam_fuse'` | the command line was installed with pip but the C++ build is not found: source the colcon workspace, or build the core (`cmake -S superbuild -B build`) in the same checkout, or put the folder holding `strataslam_fuse` on `PATH` |
| `strataslam doctor needs ROS 2` | doctor reads topics and rosbags through rclpy and rosbag2_py: source ROS 2 and the workspace |
| `config error: ...` at launch | the profile is wrong; the message names the key |
| "waiting for TF base_link -> ..." | the sensor mounting transforms are not published; run the doctor |
| "waiting for the IMU on ... (sensors.imu.enabled)" | the IMU's topic has no messages: check the remapping and that its driver runs, or set `sensors.imu.enabled: false` |
| "IMU: the motion puts its mounting N deg from the TF ... the TF is kept" | the gyroscope's turns do not match the odometry's with the IMU's TF: check the TF `base -> imu` (and the LiDAR's or camera's). The motion may see only part of the error; the map is written with the TF |
| "IMU: its gravity is N deg from the floors the LiDAR sees ... a TF is off" | the turns put the IMU off the LiDAR too: one of the two TFs is wrong, not the accelerometer. "an accelerometer offset, more likely": calibrate `sensors.imu.accel_bias` (or leave `auto`) |
| "IMU: its vertical noise is ... vibration included" | the IMU shakes (a motor, a loose mount): the height of a ride measured by it is that uncertain. Damp the mount, or rely on a barometer or the LiDAR for floor changes |
| RViz: "No transform from [floor_0]" / "TF: odom also has the parent 'map'" | another node (a localizer such as AMCL) publishes `map -> odom`: set `output.publish_tf: false` and use the fixed frame `floor_0`, or stop the other localizer |
| Odometry stops, "tracking lost: new session" | featureless view (blank wall, door closing) or fast motion; the session reconnects by loop closure |
| Two floors merged / a floor missing | identical floors with no IMU or barometer: add one, or fuse with anchors |
| Map is flat | an elevator with no height sensor; check `floor_state` and the fusion report warnings |
| A ramp climbed slowly (about 0.4 m/s or less) is one floor with the floor it leads to, without a message | known limitation (audit 2026-12-08, MULTI-17, open): from the odometry alone a slow climb cannot be told from its slow vertical drift, and the climb is not seen. Mark the change with `~/mark_floor_change` when the ramp ends, drive the ramp faster, or fuse with anchors |
| Floors climbed by elevator 0.3 to 0.6 m farther apart (or closer) than the building's storeys; `fuse` warns that a storey is off `floor_height_prior` | the barometer measured the rides. Inside a building the air pressure is not that of still air: the stack effect and the ventilation shift it between storeys, and a robot's barometer read its rides up 0.4 to 0.6 m long in one building (ADR-0131, ADR-0133). A base station (`barometer.reference_topic`) cancels the weather, not this. Set `multifloor.floor_height_prior` to the real storey height: `fuse` then holds the floors to it and names the storey it finds off |
| "no vocabulary: visual loop closure is disabled" | set `fusion.vocabulary: default` in the profile (the one shipped), or train your own with `strataslam vocab train` and give its path (or pass `vocabulary:=`) |
| Camera only: few or no loop closures with a vocabulary | the camera recognises a place only when it sees it again facing the same way; a route that comes back the other way gives it nothing (`save_map` reports the count). A 360-degree LiDAR does not have this limit |
| LiDAR drifts in a corridor/stairwell | geometric degeneracy; the frontend reports `Degraded` and the backend widens its covariance (along the direction no surface faces, when one does not; all round otherwise); add the camera or use more beams |
| 3D LiDAR `Lost` in a long featureless corridor or turning in a round room | no surface in view faces that direction of the motion (`facing_t`/`facing_r` below `min_facing_points` in the debug log, ADR-0103): without the robot's odometry (or, for the turn, the IMU's gyroscope) the constant velocity carries it for `unobserved_carry_s` (1 s), then the loss is said and the session restarts where the scans see every direction. Give the node the wheel odometry or the IMU |
| `libCppUnitLite.a` missing at CMake time | Ubuntu's `libgtsam-dev` without the placeholder: run `scripts/install_deps.sh core`, or use `ros-jazzy-gtsam` (ADR-0007) |
| colcon builds only one package called `strataslam` | an old checkout with a `CMakeLists.txt` at the root; the superbuild is in `superbuild/` now (ADR-0041) |
| The node drops frames when a bag is played at 2x | the subscriptions keep 5 messages (sensor QoS); a run that cannot keep up loses frames. Process the bag offline (`bag:=`), which never drops one |
| Few or no LiDAR loop closures outdoors | Scan Context is tuned for buildings (rooms of a few metres, 50 m range); on the KITTI drive no loop was accepted (docs/results.md) |
| Few LiDAR loop closures, or a lost session not reconnecting, in a corridor of repeated doors or pilasters, or a symmetric room | the place repeats: the scan fits as well at another copy of it, or turned round, so the loop is refused (ADR-0104; the `LOOPS` debug channel logs "ambiguous"). The loop is taken where the place differs (a corner, an open door, furniture) |
| LiDAR timestamps | provide a per-point `t`/`time` field (s or ns) for deskew; without it the scan is used as is. A 2D scanner's LaserScan gives it with `time_increment` (0: no deskew) |
| 2D scanner: `"2d" requires robot.platform: ground` | a planar sweep measures the motion in its plane only (x, y, heading): hand-held and aerial platforms need a camera or a 3D LiDAR |
| 2D scanner drifts along a long corridor | a sweep of two parallel walls does not see the motion along them; the frontend reports `Degraded` and the acceleration bound holds the estimate. Add the camera, or keep something across the corridor in view |
| 2D scanner: the map is a thin slice | without a camera it is the plane of the sweep, at the scanner's height; enable the camera for the 3D (its depth placed by the scan, ADR-0068). For navigation export the occupancy grid (`strataslam export --format grid`) |
| LiDAR and camera: most of the map grey | the camera sees a part of what a 360-degree LiDAR sees; the rest is coloured from other images only where the LiDAR point lies on the surface the camera's depth measured (within 0.3 m). Few colours with many keyframes near each other mean the two disagree: check the camera-LiDAR extrinsic and that the depth is registered to the colour image (`strataslam doctor`) |
| The map has no colour | `fusion.colorize_cloud: true` and a camera whose colour image reaches the node (with `features_topic:=`, the simulator's keypoints, there is none). Points the camera never saw stay grey |
| "camera: colour image and depth N ms apart (more than 25): frames dropped" | live, the camera's colour and depth streams do not come together: one drops frames (USB bandwidth, a too high resolution or rate), or they are stamped by two clocks. Check `ros2 topic hz` and the stamps of both topics, and align the depth to the colour in the driver |
| Occupancy grid: obstacles missing or the floor marked | adjust the band above the robot's base with `--min-height` / `--max-height` (default 0.05-2.0 m): a 2D scanner's sweep must lie inside it |
| `export --format grid`: "clouds are in the sensor's frame" | the map was written before `cloud_frame` (ADR-0062); map the bag again with this version |

Diagnostics for developers: `STRATASLAM_DEBUG_<CHANNEL>=1` enables per-frame traces of a channel (`TRACK`, `FLOORS`,
`ALT` (=n: every n-th sample), `BACKEND`, `LOOPS`, `IMU`). They go to the Logger at Debug level: launch the node with
`log_level:=debug` (for example `STRATASLAM_DEBUG_TRACK=1 ros2 launch strataslam_ros strataslam.launch.py profile:=... log_level:=debug`); the scenario tools print them to stderr (also with
`STRATASLAM_VERBOSE=1` for the info messages).
