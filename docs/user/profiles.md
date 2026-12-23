# Robot profile

One YAML file describes the robot. Start from a file in `strataslam_ros/profiles/`: they are templates, one per kind
of robot, that hold every option, active when the example uses it and commented with its default otherwise, so you
uncomment what you need (a test keeps them complete). For your robot, copy the closest one and set its topics and
frames.

| Template | Platform | Sensors |
| --- | --- | --- |
| `ground_camera.yaml` | ground robot | RGB-D camera (RealSense D435i topics), the wheel odometry as its motion prior (TF `odom -> base_link`); no LiDAR, no IMU |
| `ground_lidar.yaml` | ground robot | 3D LiDAR only |
| `ground_lidar_camera_imu.yaml` | ground robot | 3D LiDAR (odometry), RGB-D camera (loop closures, colours), IMU (gravity and the elevator rides); camera and LiDAR loop closures |
| `ground_lidar_camera_imu_baro.yaml` | ground robot | every sensor, for a building with elevators (a Summit XL): 3D LiDAR (odometry), RGB-D camera (loop closures, colours), IMU (gravity and the elevator rides), barometer (the height of rides and floors), wheel odometry (the LiDAR's motion prior); the floors fused when the map is saved |
| `ground_scan_camera_imu.yaml` | ground robot | 2D laser scanner (odometry), RGB-D camera (loop closures verified by the scans, colours), IMU (gravity only); one flat map |
| `handheld_camera_imu.yaml` | hand-held | RealSense D435i (RGB-D camera + its IMU) |
| `aerial_lidar_camera_imu.yaml` | drone, inside a building | RealSense D435i (RGB-D camera + its IMU) and a 3D LiDAR |
| `aerial_lidar_imu.yaml` | drone, outdoors | 3D LiDAR (odometry, loop closures) and IMU (gravity, the turns within a sweep), no camera; one 3D map |

```yaml
strataslam: {version: 1}
robot:   {platform: handheld, base_frame: base_link, odom_frame: odom, map_frame: map}
sensors:
  camera: {enabled: true, time_offset: 0.0, rgb_topic: /camera/color/image_raw, depth_topic: /camera/aligned_depth_to_color/image_raw,
           info_topic: /camera/color/camera_info, depth_min: 0.3, depth_max: 6.0, features: orb, max_features: 1000}
  lidar:  {enabled: false, time_offset: 0.0, topic: /points, type: 3d, min_range: 0.5, max_range: 50.0, deskew: auto, max_tilt_deg: auto,
           keyframe_voxel: auto, extra_topics: []}
  imu:    {enabled: true, time_offset: 0.0, topic: /camera/imu, backup_topic: "", floor_changes: true, gravity_priors: auto, gyro_deskew: auto,
           noise: {accel_noise_density: 2.0e-3, gyro_noise_density: 1.7e-4, accel_random_walk: 3.0e-3, gyro_random_walk: 2.0e-5}}
  barometer: {enabled: false, time_offset: 0.0, topic: /pressure, reference_topic: "", temperature_k: 288.15, settle_time_s: 2.0, max_vertical_speed: 5.0, jump_margin_m: 0.6, step_confirm_s: 0.5}
  external_odometry: {enabled: false, time_offset: 0.0, topic: /odom}   # or frame: odom (TF odom -> base_frame)
  gnss:   {enabled: false, time_offset: 0.0, topic: /gps/fix}
fusion:     {odometry_from: auto, loop_closure_from: auto, colorize_cloud: true, colorize_views: 8, colorize_image_scale: 1.0, colorize_memory_mb: 1024, vocabulary: ""}
multifloor: {mode: floors, floor_height_prior: 3.0, split_on_tracking_loss: true, tracking_loss_timeout: 2.0, min_vertical_change: 1.5}
output:     {map_dir: "~/strataslam_maps/{date}_{time}", voxel_size: 0.05, keyframe_translation: 0.25, keyframe_rotation_deg: 10.0, publish_tf: true, fuse_on_save: false, grid: true,
             traversability: {enabled: false, max_step: 0.08, max_slope_deg: 15, max_roughness: 0.05, height: 0.5},
             autosave_period_s: 300, load_map: "", start_floor: -1, localization_only: false}
runtime:    {seed: 42, threads: 0}
```

The profile is the whole configuration: what it says is what runs, and a saved map keeps it (`profile.yaml` in the
map folder). There are no camera presets any more (ADR-0053); a profile that still has `preset:` or `noise_preset:` is
refused with what to write instead. The values of the cameras that have been tested, with their drivers:

| Camera | Driver and launch | Topics | Depth range | IMU (`imu.topic`, `imu.noise`) |
| --- | --- | --- | --- | --- |
| Intel RealSense D435i | `realsense2_camera` 4.x: `ros2 launch realsense2_camera rs_launch.py camera_namespace:=/ align_depth.enable:=true enable_gyro:=true enable_accel:=true unite_imu_method:=2` (its defaults put the topics under `/camera/camera/` and leave the aligned depth and the IMU off) | `/camera/color/image_raw`, `/camera/aligned_depth_to_color/image_raw`, `/camera/color/camera_info` | 0.3-6.0 m | `/camera/imu`; nominal BMI055 noise (`handheld_camera_imu.yaml`) |
| Luxonis OAK-D Lite | [oak_d_camera](https://github.com/jmguerreroh/oak_d_camera): `ros2 launch oak_d_camera camera.launch.py use_color:=true use_depth:=true use_imu:=true` (720p or lower) | `/oak/color/image`, `/oak/stereo/depth` (16UC1, aligned to colour), `/oak/color/camera_info` | 0.4-6.0 m | `/oak/imu` (raw BMI270); BMI270 datasheet: `accel_noise_density: 1.57e-3`, `gyro_noise_density: 1.22e-4` (random walks not in the datasheet: the nominal ones); `robot.base_frame: oak_base_frame` when hand-held (the IMU's mounting comes from the TF) |

Measure the IMU noise of your own unit with `strataslam imu-noise` ([imu-noise.md](imu-noise.md)); without `noise:` the
nominal values above are used.

Rules (validated before anything starts, all errors reported at once as `config error: <key.path>: <message>`):

- At least one of `camera` or `lidar` must be active. A present sensor section is enabled unless it says
  `enabled: false`.
- A camera needs `rgb_topic`, `depth_topic` and `info_topic`.
- `lidar.type: 2d` is a planar laser scanner (sensor_msgs/LaserScan), mounted level: its sweeps are registered in
  their plane, x, y and heading, and the rest of the pose is held (ADR-0066). Ground robots only
  (`robot.platform: ground`). Alone it maps one slice, at the scanner's height; with a camera, each keyframe also
  keeps the camera's depth, placed by the scan's pose, and the map is 3D (ADR-0068). It sees one level, so `multifloor.mode: planar` is its natural mode; with `floors`, a
  floor change can only come from the barometer (an elevator), since the scan never measures a height. Loop
  closures: with a camera, `auto` lets the camera propose them and the scans verify and refine them; without one,
  `lidar` finds them from the scans alone (a forward scanner of 190 deg recognises a place seen facing the same way).
- `lidar.extra_topics` (a list, empty by default): more 3D LiDARs (sensor_msgs/PointCloud2), each placed by the TF of
  its clouds' `frame_id` on the primary's (`lidar.topic`). Their sweeps join the primary's: each point keeps its own
  time, a sweep is cut at the end of the primary's and the rest goes with the next, and a primary's sweep waits until
  every extra speaking has reached its end (at most until the primary's next sweep). The range limits apply to each
  LiDAR from its own origin, and they share the primary's `time_offset`. If the primary falls silent (three of its
  periods, at least 0.3 s), the extras lead: each sweep of the first one speaking is a scan, until the primary is back;
  the node says both in the log. The primary must speak once for the pipeline to start, since the others are placed on
  its frame. 3D LiDARs only (ADR-0195).
- `imu.backup_topic` (empty by default): another IMU (sensor_msgs/Imu), placed by the TF of its messages' `frame_id`
  on the primary's (`imu.topic`). While the primary is silent (five of its periods, at least 20 ms), frozen (the
  same sample again and again) or at its accelerometer's full scale, the backup's samples stand in for its own, as
  the primary would have read them: turned into its axes (the TF's, or those their readings show when the TF is
  over 10 deg off them), with the centripetal acceleration of the lever arm between the two, and less the gyroscope
  and accelerometer offsets learned while both were healthy, best from the moments the robot stands (half-second
  windows). The primary leads again after a second healthy; the node says both in the log. The primary must speak
  once for the pipeline to start, since the backup is placed on its frame. The backup shares the
  primary's `time_offset` and `noise`, and the run is as good as the backup while it leads: under 50 Hz it aliases
  the wheels' shaking, and an elevator ride it measures alone may be missed or mismeasured (the node warns; a
  barometer measures it) (ADR-0196).
- `external_odometry` needs a `topic` (nav_msgs/Odometry) or a `frame` (the TF `frame -> base_frame`, what the
  wheel odometry of most ROS robots publishes), not both; `odometry_from: camera|lidar` needs that sensor. The TF may
  move a frame above the base (`odom -> base_footprint`, with `base_footprint -> base_link` fixed in the URDF and
  `base_frame: base_link`): it is composed with that fixed chain (ADR-0063). If no odometry arrives the node says so
  after 2 s of frames (camera frames, or scans when it is the LiDAR's prior), with the frames TF has under `frame`.
- `barometer.reference_topic`: the sensor_msgs/FluidPressure of a fixed base station; the robot's height becomes the
  difference between the two, which cancels the weather (a front moving through changes the pressure by about 1 hPa,
  8 m, in an hour). `settle_time_s` is how long the low-pass filter of the barometric height takes to settle within
  1 % after a step (2 s by default). A height change between two samples faster than `max_vertical_speed` (5 m/s)
  plus `jump_margin_m` (0.6 m) is no motion: a spike that comes back is held, and a jump that stays
  `step_confirm_s` (0.5 s) is a step of the air pressure (a door, the ventilation), taken into the reference so that
  it draws no floor (ADR-0155). A noisy sensor needs a larger margin; a barometer read once a second catches only
  steps larger than the speed allows in that second. `max_vertical_speed: 0` turns the gate off.
  Indoors the stack effect and the ventilation shift the pressure between storeys too, by an amount no base
  station sees: a ride can read a few tenths of a metre long or short. Give `multifloor.floor_height_prior` the
  building's real storey height so that `fuse` holds the floors to it (see the troubleshooting page).
- Every sensor takes a `time_offset` (s, default 0, at most 1 either way): added to its stamps, it puts a sensor
  whose clock is off on the others' (ADR-0126). A LiDAR whose scans are stamped 50 ms late against its IMU takes
  `time_offset: -0.05`; uncorrected, such an offset doubled the trajectory's error in simulation. The LiDAR's per-point
  times are read in whatever convention its driver writes (seconds, microseconds or nanoseconds; from the message's
  stamp, before it for a sweep stamped at its end, or on a clock): the node says at the first scan what it found,
  and does not deskew with times that fit no convention (ADR-0125). The camera's images are taken as rectified and its
  depth aligned to the colour image at its resolution, in millimetres for `16UC1` (REP 118): the node warns about a
  `camera_info` with distortion and drops frames whose sizes disagree, saying why (ADR-0127).
- `external_odometry` is the robot's own odometry (wheels) as the motion prior of the tracking: it predicts each
  frame or scan, carries the pose through a tracking loss, which then opens no new session, and vetoes motions it
  could not have made (ADR-0043, ADR-0071). `prior` says which tracking uses it: `auto` (the default) the camera's,
  not a LiDAR's; `true` either, the LiDAR's too (it also deskews the scans; a LiDAR's registration is vetoed only
  when it is degraded, since wheels slip); `false` none. It is not an odometry source (`odometry_from: external` is
  an error). With a LiDAR it helps where the scan holds little (an elevator cabin, a long corridor) and on fast
  turns in place.
- `gnss` is a GNSS receiver (sensor_msgs/NavSatFix). Its fixes do not move the map: when the map is saved they place
  it on the Earth, `georef.yaml` (the map frame's origin in latitude, longitude and height, its heading, their
  covariance and the UTM zone) and each floor's `gps.csv` (every fix, where the antenna was on the floor, its residual
  and whether it was used; [data format](../data_format.md), ADR-0191). The fix's `header.frame_id` is the antenna's
  frame: its place on the robot is read from TF against `base_frame` (the base itself when TF has no such frame).
  Fixes that disagree with the others by more than 2 m (multipath, a fix taken indoors) are not used; with under 10
  that agree, or a heading they do not fix to 5 degrees (the robot standing still), `georef.yaml` says
  `georeferenced: false` and why.
- The IMU is used however it is mounted: its rotation and sign convention are learned from the motion when the TF or
  the driver are wrong (ADR-0044). It bounds the camera tracking's roll and pitch by gravity. `imu.floor_changes:
  false` keeps it to that (no elevator detection by vertical acceleration). On a ground robot that rides elevators,
  `true` measures the rides: a cabin carries the robot standing still, so the IMU measures a ride only while the base
  does not travel, and its vibration while driving is ignored (ADR-0070). On a ground robot, the
  centripetal acceleration of a turn sustained for 3 s, from the odometry's rate and speed, is taken out of its
  gravity: a car round a spiral ramp feels 2 m/s² sideways for as long as the spiral lasts, which would lean the
  vertical 12 degrees (ADR-0089).
- `imu.accel_bias` is the accelerometer's offset: `[x, y, z]` (m/s², in the IMU's own frame) subtracted from every
  sample, `auto` (the default) or `false`. An uncalibrated MEMS accelerometer (an OAK-D Lite's BMI270: 0.3 m/s²)
  gives a gravity tilted by 1-2 deg, and since the IMU bounds the LiDAR's roll and pitch, every metre walked then
  climbs 2-3 cm: a metre per floor, false ramps that open floors that are not there, and a floor reached again no
  longer at its level. With a LiDAR the node measures it: once it has seen the floor below at all headings (a
  minute), it compares the IMU's gravity with the floors (ADR-0072). A sloping floor turns with the heading and
  cancels out over headings all round; the accelerometer's offset does not. With `auto` it applies what it
  measured from then on and says it in the log with the list to set, so that the next run has it from the start
  (ADR-0074); beyond 3 deg it is no accelerometer's offset but a TF to fix, and it is only said. `false` only says
  it. With the offset known (given or measured), the IMU's gravity also holds the roll and pitch of every keyframe
  in the graph, not only of those taken at rest (ADR-0073).
- `imu.gravity_priors` (`auto`, `true` or `false`): whether the IMU's gravity holds the roll and pitch of the keyframes
  in the graph (ADR-0073), and `lidar.max_tilt_deg` (`auto` or degrees, more than 0 and at most 90): how far the
  LiDAR's roll and pitch may stray from that gravity (ADR-0058). `auto` is `true` and 1 deg, except on an aerial
  platform: no priors and 4 deg (ADR-0189). A flying robot seldom has the floor within the LiDAR's reach, so its
  accelerometer's offset is not measured against it, and on NTU VIRAL's flights a body-fixed 1.3-1.8 deg between the
  IMU's gravity and the LiDAR tilted the map. A drone whose IMU is calibrated may set them back.
- `lidar.keyframe_voxel` (`auto` or m, from 0.02 to 1): the cell each keyframe's cloud is kept at, which is the density
  of the LiDAR's map and most of its memory and disk (ADR-0203). `auto` is 0.3 m, 0.05 m with a planar scanner. A finer
  cell draws a denser map (0.1 m: twice the memory on a Summit XL's run); the tracking works at its own cell and does
  not need it. The floors' clouds are saved at `output.voxel_size`, so a cell finer than that shows only in the
  keyframes' own clouds.
- `imu.gyro_deskew` (`auto`, `true` or `false`): the gyroscope turns each point of a LiDAR sweep back to the sweep's
  start, instead of the velocity of the scans before (ADR-0188). A drone's turns change within a sweep: on NTU VIRAL's
  flights the poses came out 20-40 ms late without it. `auto` is `true` on an aerial platform only: on the recorded
  ground and hand-held data (Summit, Odyssey, GEODE, Elevator-VIGS) it did not help. The node then holds a scan until
  the IMU covers its sweep, a sweep's delay in the live outputs.
- Without `floor_height_prior` a level is matched within 0.6 m (0.4 x `min_vertical_change`), with one within 0.4
  priors. A floor reached by other stairs often comes back farther off: up to `min_vertical_change` (or half the
  prior) away, the node looks for the place on the level near it and, if the LiDAR or the camera finds it there at
  the same height, the arrival is that level (ADR-0073); otherwise a new level, which `strataslam fuse --same-level`
  can still join.
- Without `floor_height_prior` the landing half-way up a storey's stairs is as high as `min_vertical_change`: a
  climb walked to that height is a level once the robot walks `plateau_travel_m` (10 m) on it, or leaves it the
  other way (back down after a short corridor), not while it waits there (ADR-0136). A robot that stops at the top
  of the stairs keeps its transition open until it moves on; the end of the run closes it. A ride by elevator is a
  level when it settles, as before. With a prior this does not apply: half a storey is no whole number of floors.
- `fusion.colorize_cloud` gives the map the camera's colours: a LiDAR's points take the colour of the pixel they
  project to in the image taken with the scan, a camera's depth points the colour of their own pixel (ADR-0068).
  When the map is saved, a LiDAR's points that image did not see are coloured from the images of the keyframes
  around (up to 8 within 6 m), where they lie on the surface that image measured (ADR-0069). Points no image saw
  stay grey: a 360-degree LiDAR sees much more than a camera. The live view shows the colours in its layer
  `colour` (its eye in the panel). Two options trade colour for resources, never the map's geometry: `colorize_views` (8; 0 uses each
  keyframe's own image only) sets how many images are tried at save time, and `colorize_image_scale` (1.0; 0.5,
  0.333 or 0.25) the scale of the images kept for them. A keyframe keeps its RGB-D image while mapping, about 2 MB
  at 640x480 (800 MB for 400 keyframes); at 0.5 a quarter of it. Its own colours come from the full image anyway.
  `colorize_memory_mb` (1024) bounds that memory: over it, an image whose view a newer image repeats (same floor,
  cameras within 0.5 m and 20 degrees) is dropped first, then the oldest, and the points only those images saw
  stay grey (ADR-0134).
- `platform: aerial` without an IMU is a strong warning.
- Every sensor section is a map: `imu: true` or `imu: 5` is an error (`expected a map`).
- `multifloor.mode` says how the levels are mapped:
  - `floors` (default): every level is a map of its own; `strataslam fuse` stacks them into the building.
  - `single`: one map in 3D, heights kept: a level with slopes or ramps, or an outdoor run. Ramps and climbs open no
    floor, and a tracking loss opens a new session of that level, never a new floor (its keyframes join the level
    when a loop closure reconnects them). `enabled: false`, from before `mode`, means this.
  - `planar`: one map on one plane, for a floor you know is flat (a corridor, a warehouse, an office): the base keeps
    the height where the run started and its roll and pitch come from the IMU's gravity (level without an IMU), so
    the odometry's drift in height never reaches the map. Ground robots only (`robot.platform: ground`). A real ramp
    is flattened, and what is seen from it lands at the wrong height: use `single` there (ADR-0045).
- Unknown keys are errors with a suggestion (`sensors.camra: unknown key; did you mean "camera"?`).

Which odometry is used (`auto`): camera only -> camera; LiDAR only -> LiDAR; both -> LiDAR, with camera loop
closure verified by LiDAR registration; the external odometry never (ADR-0043). With both sensors, `loop_closure_from: both`
also closes LiDAR loops: a ground robot that comes back along a corridor facing the other way is recognised by a
360-degree LiDAR, not by a camera.

`fusion.vocabulary` is the visual vocabulary of the camera loop closures: `default` is the one shipped with the
package (trained on TUM RGB-D offices, ADR-0054), or the path of your own (`strataslam vocab train`), relative to the
profile's folder so that a profile and its vocabulary travel together; `vocabulary:=` at launch overrides it. Without one, camera loop closure is off: the node warns at start-up and again when it saves the map.
A forward camera only recognises a place seen again in the same direction; a route that only comes back the other
way (along a corridor and back) gives it nothing to close.

`floor_height_prior` is your statement that floors are about that far apart. It is used weakly to place
floors whose height change nothing could measure, and it also corrects the height bias of a LiDAR climbing
a stairwell (ADR-0015). Set it to `null` if you do not know it.
