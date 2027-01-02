# Changelog

## [Unreleased]

### Fixed

- Two floors were merged into one, without a word, when the stairs between them were climbed in the dark with an IMU, when
  the elevator was slow (0.35 m/s or less) or started gently, or when the IMU had a gap during the ride. Slow elevators
  are measured again, as in 0.9.2; where nothing measured the change, the floor is said to be unknown (ADR-0281).
- Lost between floors built alike, without a height sensor, a run could go on on a third floor.
- A barometer that froze, sent invalid values or came back after a floor change merged two floors or added one.
- With a barometer, a hand-held LiDAR's odometry drift on a level corridor was taken for ramps.
- A run that went on with a saved map was placed by the first place that fitted: on the wrong side of a ring of corridors,
  or on the floor below the one it was on. The map must have the walls that it sees, over some metres, and floors that
  cannot be told apart ask for `output.start_floor` (ADR-0283).
- A run that went on with a saved map where the one before stopped was not recognised there: the map's last places were not
  searched.
- A run that took the stairs or an elevator before it was placed on the map loaded was joined to the wrong floor.
- A map that had lost some of its clouds, edges or transitions was read as a whole one. It is refused, and what is missing
  is said (ADR-0284).

### Changed

- Walking blind for longer than some 13 s on one floor, with an IMU and no barometer or wheel odometry, can make that floor
  appear twice, the second with its height unknown: nothing tells it from the next floor, and the two are no longer merged
  on a guess (ADR-0281).
- A run that goes on with a saved map may wait longer before it is placed on it; `output.start_floor` says the floor.

## [1.5.0] - 2026-12-31

### Changed

- `strataslam fuse` and `output.fuse_on_save` hold the building to the `multifloor.floor_height_prior` written in the profile,
  as mapping does. `--floor-height-prior none` fuses without it (ADR-0280).

### Fixed

Sensors that fail or are mounted elsewhere:

- One IMU sample stamped some seconds ahead, or a clock set back, made the LiDAR go on without the gyroscope for those
  seconds, with metres of error (ADR-0268).
- An IMU whose vibration, scale or unit hides gravity measured no elevator, in silence, and a tracking loss in a cabin
  could merge two floors. It is said, and such a loss may be another floor (ADR-0269).
- With a camera, a slow elevator (0.25 m/s) was not seen by the barometer (ADR-0270).
- What was mapped before an accelerometer's offset, or an IMU, LiDAR or camera a few degrees off its TF, was measured stayed
  tilted, and the next floor was placed 1 to 3 m off. It is levelled too, and the odometry with it (ADR-0274, ADR-0279).
  With that, an IMU mounted 5 degrees off its TF draws no false floor.
- A ground robot recorded from a start in motion could draw a stair and a floor that are not there (ADR-0273).
- An IMU whose stamps are 0.15 s off could be taken for one mounted 70 to 90 degrees off its TF, or one 15 degrees off for a
  right one.
- A wheel odometry whose quaternion is not unit, or whose position is too far to be on the Earth, bent the map or stopped it.
- A sensor that moves on the robot while it maps, a map loaded with its sensors mounted elsewhere, and a wheel odometry
  whose poses are not the base's, are said; the last is taken to the base by TF.
- A 2D scanner's sweep whose first rays meet nothing, or that turns clockwise, was corrected for the motion from the wrong
  instant.
- A LiDAR that spins faster than its scans can follow says that its odometry is `Degraded`.

Loops and places:

- With a LiDAR alone, a session lost in a corridor of equal bays could be joined to the map a bay off. It waits for a place
  that does not repeat (ADR-0272).
- A LiDAR mounted tilted did not recognise a place seen facing the other way (ADR-0278).

Floors:

- A drone that climbed 1 to 2 m over its floor opened another one (ADR-0277).
- The height of a ride through vibration, or of a stair climbed with the camera blind, was said to be better known than it
  is (ADR-0270, ADR-0271).
- Two stairs at the ends of a long floor: the floor's own drift between them made `fuse` reject one (ADR-0276).

Maps:

- The occupancy grid of a rig carried in the hand took lamps and ceilings for obstacles, and missed low furniture. Its
  heights are taken from the ground (ADR-0275).
- `strataslam fuse` cut short left half a result beside the old one. It is replaced whole, and says the map it was made from.
- A map continued with `load_map` lost the camera's keypoints of the keyframes loaded.
- One point at infinity, or a thousand kilometres away, in a cloud made `strataslam fuse` fail or use up the memory.
- `strataslam fuse --floor-height-prior` took 0, a negative number or `nan`.
- A ride whose height was measured, but not the way through it, was fused without its height.
- A map with a number that is not finite, an unknown type of edge, or a transition to a keyframe that is not there, is refused
  and says why, instead of failing later.
- The services answer while a rosbag is processed.
- `fusion.colorize_image_scale: 0.333`, the value the guide gives, was refused.
- With the robot's own odometry on TF, `/strataslam/scan` and `/strataslam/depth_cloud` were drawn off by what the wheels had
  drifted.
- With `namespace:=`, the live view did not show the node's log.
- `strataslam doctor` counted topics that the profile does not name, and says when a camera's images are not rectified.
- The search for the floors that could be one level uses every core, and the memory of a save is given back after it.

## [1.4.1] - 2026-12-30

### Fixed

- With `platform: handheld` and no barometer, the steps of a legged robot, or of a person, followed by a long stand could be
  taken for an elevator ride of several metres (ADR-0263).
- The height that a robot with legs climbs in a stair as narrow as an elevator's cabin was lost, and with it whole floors
  (ADR-0264).
- A legged robot whose odometry is given with `prior: true` could measure its flights of stairs up to a quarter short: on
  stairs the height is now its odometry's (ADR-0265).
- A robot that came back to a floor with parts at different heights was put at the height of the first one it had mapped,
  up to 1 m off. It takes the height of the place it comes back to (ADR-0266), and going down from there to the lower part
  no longer opens a level (ADR-0267).
- The notice that a plateau is drift and not a level was logged at every scan. It is said once per floor change.

## [1.4.0] - 2026-12-30

### Added

- `strataslam profile` writes a robot's profile from a rosbag, or from what the live robot publishes: it finds the sensors
  that can be used, asks what no topic says, tells what it leaves out and why, and checks the result (ADR-0260).

### Fixed

- `strataslam doctor` took a frame written with a slash before its name (`/zed2_link`) for another one, and said that the
  transform was missing; TF takes them for the same.
- A hand-held LiDAR without an IMU, or once its IMU has gone silent, keeps its map upright by the walls it sees: level
  corridors after a stair went down some 14 m that were not (ADR-0253).
- LiDAR scans or images that arrive over 2 s late, from a driver, a network or a recorder that stalls, took the IMU's
  data of the scans after them. A walk could be measured as an elevator ride and a climb lost, with warnings of an IMU
  without data that had it all (ADR-0255).
- LiDAR scans that arrive seconds late were held upright, and their height carried, with the IMU's data of a later
  moment or with none: the map could go down a metre as a hand-held rig was tilted or put down (ADR-0257).
- On a hand-held rig, the height climbed in a stair as narrow as an elevator's cabin was lost, and the floor above was
  taken for a new one (ADR-0258).
- A hand-held LiDAR with an IMU could still slip by almost a metre on a stair's landing (ADR-0250): the IMU's height tells
  the slips too small to be told by their speed (ADR-0259).
- A hand-held LiDAR without an IMU could close a floor at half a flight, in a stairwell too narrow to see its height
  (ADR-0254).
- An IMU whose gyroscope reads every turn short or long bent the map in elevators and narrow stairwells, where the heading
  is the gyroscope's: up to 7 m in a recording of a legged robot. Its scale is now measured against the LiDAR's turns,
  corrected and said (ADR-0261).
- A LiDAR that sends half a sweep in each scan (a Livox at 20 Hz) was taken to be in an elevator's cabin in the open, each
  time the half that looks at the floor came (ADR-0262).
- The floor's slope against the walls of a hand-held LiDAR (ADR-0248) takes about a quarter of the time (ADR-0256).

## [1.3.2] - 2026-12-29

### Fixed

- A hand-held 3D LiDAR without a barometer takes fewer long corridors for a ramp. The odometry's height drifts by a few
  centimetres a metre walked; where the walls show that the floor is level, that drift is taken out of the height. It
  takes 4 to 25 ms more per keyframe with the LiDARs recorded, 45 with 64 beams. A bare corridor, or outdoors, stays
  as it was (ADR-0248).
- Without a barometer, the movement of the hand could be measured as an elevator ride of tens or hundreds of metres. It
  is no ride if the bearer walks 30 m through it, if the odometry climbs a storey the other way, or if the recording
  ends before it brakes, and the stairs climbed just before it count (ADR-0249).
- A hand-held LiDAR with an IMU could slip by almost a metre on a stair's landing, where a new flight comes into sight at
  once, and the climb came out short (ADR-0250).
- An IMU that goes silent was taken for one that had not turned. If a hand-held LiDAR was then lost, its map went on
  tilted, and level corridors climbed tens of metres. It restarts level by the floor it sees (ADR-0251).
- Without a barometer, the steps of a walk could pass for a short elevator ride, and add a floor (ADR-0252).

## [1.3.1] - 2026-12-28

### Fixed

- An accelerometer that a vibration keeps at its full scale made the map worse than no IMU: two floors joined by an
  elevator were drawn as one, or metres off. It counts as silent now while that lasts, and the log says so (ADR-0244).
- Several cameras without another odometry: one that measured short through a glass wall shortened the way, a wrong
  match could move the robot metres at once, and a moment without matches left it behind. In the dark beside a glass
  wall, the path's error went from 2.0 to 0.7 m (ADR-0245).
- A camera alone on a gentle ramp: it was lost turning close to a bare wall, where it sees little, and the floor above
  could come out half a metre off. Few matches are enough now when nearly all agree, and each point of the local map is
  placed by its best measurements (ADR-0246, ADR-0247). A real ramp still takes the wheel odometry or a LiDAR.

## [1.3.0] - 2026-12-27

### Added

- Several RGB-D cameras: `sensors.camera.extra_cameras` lists the topics of the ones besides the first. They follow the
  motion together (it is enough that one of them sees something), recognize places whichever of them sees them, and
  colour the map (ADR-0242). The form that makes your profile asks for them, and for several LiDARs.
- A floor reached with its heading lost (a hand-held rig out of an elevator, by up to some 18 degrees) is put straight by
  the direction of its walls while it is being mapped, not only by `strataslam fuse`. The robot's place in `map` jumps
  when that happens; the odometry's does not (ADR-0229).
- With a GNSS receiver, the fixes correct the map's drift outdoors as it is made, as far as the receiver says they are
  good. A fix far from where the one before puts it, as a reflected one, is left out (ADR-0234).
  `sensors.gnss.correct_map: false` keeps the map as the other sensors make it (ADR-0230).
- `strataslam traversability` says where a GNSS receiver can be trusted, along the route and on the cells around it: the
  error to expect and the probability of it being under 2 m (ADR-0231).
- `sensors.lidar.drop_moving` (off by default) leaves out of the LiDAR's odometry what goes along with the robot: the cars
  around it on a motorway, a group walking beside it. They held the odometry back, and the map in the making jumped
  forward by metres when a loop closed (ADR-0232).

### Changed

- The troubleshooting page's known limitations are checked against this version, one by one: a ramp climbed slowly is no
  longer one, a ground robot's false ramps without a barometer are rare, and what a camera and an IMU do in a corridor is
  said as it is.
- The launch file no longer takes `mode:=`, whose only value was `map`; a script that still gives it works as before.
  Every launch option is on [one page](docs/user/launch-options.md).

### Fixed

- A recording that starts as a ground robot speeds up: the IMU's first vertical, leaned by that acceleration, pitched the
  odometry by several degrees, and a floor change opened that was not there. A robot levelled on the floor it sees keeps
  its attitude until the IMU agrees (ADR-0243).
- Back on a level less than a storey from another (two ramps down and up again), the robot was put on a new one each
  time: five floors for three. The place it sees now decides which of the two it is (ADR-0236).
- A robot whose LiDAR does not see behind it, driving back the way it came, found no loop: the second pass was mapped
  beside the first. The place is now looked for where the map puts it (ADR-0237).
- LiDAR scans that turned a few degrees too far each, one after another, left the rest of the map turned (16 degrees on a
  recording), and the loops that said so were refused. The gyroscope's heading is taken once they add up (ADR-0238).
- Hand-held, a climb the odometry had measured was dropped when the IMU then felt what looked like an elevator starting,
  and the floor reached was mapped as the one left. A recording that ended with the IMU cutting out got a floor that is not
  there (ADR-0239).
- Hand-held, a ride could go unseen when the last steps into the cabin gained some height, and a climb whose first metre
  was gentle fell short of the floor it led back to, which was mapped twice (ADR-0240).
- An elevator ride the IMU had measured well was dropped when the odometry had drifted a metre or two on the way to the
  cabin, and the drift was taken for the change of floor (ADR-0241).
- An IMU mounted more than 3 degrees off its TF made each corridor climb or drop, and drew false floors. It is found at
  the first corner and corrected from there on, and the log gives the angles to put in the TF (ADR-0233).
- A robot that stops now and then on a ramp (people by, a door) mapped the two floors as one, at any speed; a hand-held
  rig could reach the upper floor more than a metre low. It is one floor change now, of the whole ramp on a ground robot
  (ADR-0228).
- A ramp driven at under 0.1 m/s, or one of under 2.5 %, was one floor with the one it leads to. A ground robot sees them
  now from 3 cm/s up, and with an IMU from about 1.5 % (ADR-0235).
- `strataslam traversability`: the costmap leaves free the cells the robot stood on along its route, as wide as
  `output.traversability.width` (new, 0.6 m; `--width`). A LiDAR does not see the ground at its feet, and up to half of the
  route came out as unknown.
- `scripts/check_before_push.sh` checks the sources of the core added after its compile database was made; it skipped
  them without a word.

## [1.2.1] - 2026-12-25

### Fixed

- `strataslam traversability`: a gentle ramp down beside the route is ground, not an opening, and the costmap leaves it
  free (ADR-0226).
- `strataslam traversability`: the stairs up beside the route are told tread by tread, and the costmap has all of them
  lethal, not only the first ones, for a robot that cannot climb them (ADR-0227).

## [1.2.0] - 2026-12-25

### Added

- The scenarios' page shows each one in 3D: the building, the path walked and the one StrataSLAM found.
- The documentation site makes your profile from a form, and its tutorials' maps open in 3D: hide or move the floors apart,
  compare before and after `strataslam fuse`, a 2D laser with and without a camera.

### Changed

- A ground robot with a LiDAR, an IMU and its own odometry (`external_odometry.prior: true`) takes the turn between two
  floors of an elevator from the gyroscope, whose errors it learns on the way: the floors are up to a degree or so
  better turned in the live view, before `strataslam fuse`. A map's floors, heights and `fuse` are as before (ADR-0224).
- `strataslam fuse` takes the heading of the walls when an elevator or a stairwell turned a floor off them, up to some 20
  degrees carrying the sensors by hand, and says so. Only when the walls have a clear direction and the floors fit
  clearly better along it (ADR-0225).

## [1.1.0] - 2026-12-24

### Added

- `fusion_report.yaml` (`source`) and `transitions.yaml` (`height_source`) say what measured an elevator's height,
  `barometer` or `imu`.

### Changed

- **`fusion_report.yaml`: the constraint `baro_height` is now `elevator_height`**, as the IMU can measure it too. A script
  that looks for the old name has to be changed; maps of 1.0.0 are read as before.
- The profile's documentation is two pages: how to write one, and every option with whether it is required, the values it
  takes and its default (a test keeps it complete).
- Several floors saved without fusing them: the node, and `strataslam export`, say that `global_cloud.pcd` has them where
  the odometry left them, and that `strataslam fuse` aligns them.
- Clearer messages: a rejected elevator's height names its sensor, and a ride that does not fit `floor_height_prior` says
  what to set. The troubleshooting page no longer cites the project's internal audits.
- The user guide says that a profile without `floor_height_prior` has 3.0 m (write `null` for none), and no longer names
  internal thresholds as if a profile could set them.
- The CI skips the builds, the tests and the C++ checks of a pull request that only changes documentation.

### Fixed

- A run that continued a saved map (`output.load_map`) could be placed on it by a single false loop, and the whole second
  run was then saved turned over the first. It is placed now where three of its keyframes agree (ADR-0223).
- With `floor_height_prior: null`, an elevator ride measured by the barometer could close late, with the robot already
  metres down the corridor, and those metres were missing from the floor's map. It closes as soon as with a storey height
  (ADR-0221).
- The floor reached by an elevator could come out turned by 2 to 4 degrees in the live map: the LiDAR's heading swings
  while the robot manoeuvres, and the swing of the moment it entered the cabin stayed; by the door on the way out, small
  steps added up. Both start now from the heading the scans had settled at (ADR-0222).
- The error of a profile that cannot be opened was in Spanish.
- A robot that waited by an elevator's door after leaving it could have that whole floor turned by several degrees in the
  live map (10 deg on a recorded ride; `strataslam fuse` corrected it). The gyroscope's tight bound on each scan's turn
  now holds until the robot is away from the door, not for 10 s (ADR-0220).

## [1.0.0] - 2026-12-24

### Added

- A profile template for a drone outdoors, `aerial_lidar_imu.yaml`: a 3D LiDAR and an IMU, no camera, one 3D map.
- The documentation as a site, https://easynavigation.github.io/StrataSLAM/, with tutorials on a public recording (map a
  building, come back to it, navigate with the map) and questions and answers.
- `output.traversability` in the profile, with your robot's limits: each map is saved with what its floors' ground is
  like and the costmap of your robot, as `strataslam traversability` makes them (ADR-0219).
- `sensors.lidar.keyframe_voxel` (`auto` or m, from 0.02 to 1): the cell each keyframe's cloud is kept at, the density
  of the LiDAR's map (ADR-0203).
- Overloaded, the node keeps its pose on time: once a scan has waited half a second the older ones are thinned and loops
  are searched only as they fit, where up to 100 scans waited and the pose came 10 s late. `/diagnostics` says so, and
  has the pose's delay and what each stage takes (ADR-0199).
- `/strataslam/odometry` carries its pose covariance (what the odometry has drifted since it started, more where the
  scans do not observe the motion and while it is lost) and the base's velocity with its own. `/diagnostics` has each
  sensor's state (an error when it stops or never speaks, a warning when the SLAM refuses its samples, with the
  reasons) and a `slam` status: tracking, floor, localization, keyframes and loops (ADR-0197).
- `sensors.imu.backup_topic`: a second IMU, placed by its TF on the primary's. While the primary is silent, frozen or
  saturated, the backup's samples stand in for its own as it would have read them: turned (by the TF, or as their
  readings show when the TF is wrong), with the lever arm's centripetal term, less the offsets learned while both were
  healthy. The node says when it takes over and when the primary is back (ADR-0196).
- `sensors.lidar.extra_topics`: more 3D LiDARs, each placed by its TF on the primary's. Their sweeps are merged into
  the primary's, each point at its own time, and while the primary is silent they lead, so the scans go on; the node
  says when it stops and when it is back (ADR-0195).
- `strataslam traversability <map>` (ADR-0194): what each floor's ground is like, for any robot (`ground_height`,
  `step`, `slope`, `roughness`, `clearance`, `no_ground` for the openings seen down into, `driven`, `transient`,
  `observed_free`; float32 TIFFs in `<map>/traversability/floor_<k>/`), the costmap of a robot's limits for nav2's
  map_server (`--max-step`, `--max-slope`, `--max-roughness`, `--height`; `--reuse` for another robot from the same
  layers) and each stairs' and ramp's rise, run and slope. The tools now depend on SciPy.
- The map says more of what it holds (ADR-0193): its PCDs carry each point's LiDAR `intensity` and, in the floor and
  global clouds, the keyframe that saw it nearest, how many saw it, from how far and its floor; `transitions.yaml`
  places each transition on its floors' plans (`at_from`, `at_to`) with the keyframes on the stairs or ramp
  (`transit`); `floor_<k>/unreliable.csv` lists the keyframes tracked degraded or lost; and with `output.grid` (on by
  default) each floor's occupancy grid is saved beside it for nav2's map_server (`occupancy.pgm` + `.yaml`), made in
  C++ (`strataslam_grid`), the same as `strataslam export --format grid`. PCD readers take any binary PCD by field name, and
  `strataslam export` keeps every field of a PCD.
- `output.localization_only` (with `output.load_map`): the run localizes on a saved map it does not change. Nothing is
  saved, no floor is added, the map's floors stay where it placed them; the robot is placed by relocalization once
  three keyframes' places agree (five where floors are alike), again after each floor change, and a scan near one of the
  map's keyframes is anchored on it. `localized` in `/strataslam/floor_state` and `SlamSystem::FloorStatus`; the node
  says at the end when the run was placed and how much of it was localized (ADR-0192).
- `sensors.imu.gravity_priors` (`auto`, `true`, `false`) and `sensors.lidar.max_tilt_deg` (`auto` or degrees, in
  (0, 90]): whether the IMU's gravity holds the keyframes' roll and pitch, and how far the LiDAR's may stray from it.
  `auto` keeps a ground robot's and a hand-held rig's priors and 1 deg; an aerial platform, whose accelerometer offset
  is seldom measured against the floors, has no priors and 4 deg. On NTU VIRAL's flights a body-fixed 1.3-1.8 deg
  between the IMU's gravity and the LiDAR had tilted the map (ADR-0189).
- `sensors.imu.gyro_deskew` (`auto`, `true`, `false`): the gyroscope turns each point of a LiDAR sweep back to its
  start, instead of the scans' velocity; `auto`: on an aerial platform. The node then holds a scan until the IMU covers
  its sweep, the rest of the data behind it in the order it came, and `SlamSystem::preview_imu` takes the gyroscope's
  rates ahead. On NTU VIRAL's flights the poses had come out 20-40 ms late (ADR-0188).
- With `sensors.imu.enabled: false` the node still reads `sensors.imu.topic`, only to warn once when the IMU's gravity
  puts the TF's base z more than 90 deg from up: without the IMU the map's up is the TF's, and a z-down `base_link`
  (an FRD IMU's frame) drew the map upside down in silence (ADR-0184).
- `placed` in `/strataslam/floor_state` and `SlamSystem::FloorStatus`: whether the active floor is placed against the
  others (ADR-0168, ADR-0178).
- A floor whose height above floor 0 nothing measured (opened a storey up by a guess after a loss nothing measured,
  or reached from such a floor) is marked: a warning when it opens, `height_known: false` in its `metadata.yaml`,
  `height_known` in `/strataslam/floor_state` and `SlamSystem::floor_status()`, and in `strataslam fuse`'s
  `floor_transforms.yaml` and report while no transition, barometer or anchor with `use_z` measures it (re-audit C9,
  ADR-0174).
- With the wheels as the LiDAR's prior, a warning when the LiDAR's motion over each second leaves the wheels' by more
  than `odom_veto_m` plus `odom_veto_ratio` of their distance for 5 s on end: people walking with the robot, which the
  scans register against, or the wheels slipping. Counted in `SlamSystem::odometry_disagreements()` (re-audit B-5,
  ADR-0190).
- GNSS georeferencing (`sensors.gnss`, sensor_msgs/NavSatFix): the saved map is placed on the Earth by its fixes,
  without moving it. `georef.yaml` gives the map frame's origin on WGS84, its heading, their covariance and the UTM
  zone; each floor's `gps.csv` every fix on its trajectory with the antenna's place (from TF), its residual and
  whether it was used. Fixes more than 2 m off the others are not used; with under 10 that agree, or a heading they
  do not fix, `georeferenced: false` says why. `strataslam fuse` writes `fused/georef.yaml` with the floors as fused,
  a continued map places its saved fixes again, `strataslam doctor` checks the receiver's rate, and
  `strataslam_tools.mapio` reads both files (ADR-0191).

### Changed

- The template `ground_lidar_camera_imu.yaml` measures elevator rides with the IMU (`floor_changes: true`), as the one
  with a barometer did.
- The hand-held and drone templates no longer state a storey height (`floor_height_prior` 3.0 and 3.5 m), which was
  wrong in most buildings: set yours if you know it.
- A live run is autosaved every 5 minutes: `output.autosave_period_s` is 300 by default, it was 0 (never). 0 turns it
  off; bags and `localization_only` runs have none (ADR-0217).
- `/diagnostics` has a status for each extra LiDAR (`extra lidar <topic>`), and warns of an IMU whose place its backup
  takes, of a second sensor on another clock, which is not used, and of a SLAM no scan or image reaches (ADR-0212).
- The saved grids' `free_thresh` is 0.196, it was 0.25: nav2 read what was never seen as free. In the YAML of a grid
  written before, change it by hand (ADR-0216).
- A profile's options that are not used are said when it is loaded, and `load_map` with a camera's odometry is refused
  there (ADR-0217).
- A save during the run (`~/save_map`, the autosave) no longer pauses the processing: the map is made and written in a
  thread of its own, and the service answers once it is written (0.8 s of pause with 3000 keyframes before, 2 ms now;
  ADR-0202). The end of a run says how long its scans or images took.
- The Rerun viewer's `height` layer is coloured as StrataSLAM's videos and logo are, blue low through cyan and aqua
  green to magenta high, instead of the Turbo colour map's blue to red.

### Fixed

- The live viewer's top view drew the map at half the size of its panel, as if seen from afar: the map fills it now.
- After Ctrl+C the launch file ended the node a minute later whether it had finished or not: on a large building the
  occupancy grids were left half written, without a word. It waits ten minutes.
- A ground robot whose LiDAR odometry leaned by a degree or two as it drove off, before its IMU's heading was learned,
  drew a flat corridor as a ramp to another floor. What the IMU does not see of the odometry's tilt is no
  longer taken for a slope (ADR-0218).
- A map saved with the disk full could take the place of the one before, cut short, and say it had gone well. Every file
  is now checked, and the map before stays. A `map_dir` that is a link or a mount point (a container's volume) is saved
  into (ADR-0214).
- `~/save_map` during a floor change, then Ctrl+C: the floor reached last was not saved. An autosave over a map of
  `~/save_map` took its grids away (ADR-0214).
- One corrupt stamp, a clock set back or a second sensor on another clock could silence the primary LiDAR or both IMUs
  for the rest of the run; two healthy IMUs a few hundredths of a second apart changed hands once a second (ADR-0212).
- A ride through a gap of the IMU could end on the wrong one of several floors built alike, and on a frozen map lose
  the robot for good (ADR-0213).
- A GNSS receiver several metres off placed the map with a sigma many times under its error, and a continued map could
  swap the fixes of its runs (ADR-0215).
- `strataslam traversability`: openings were misplaced with a LiDAR away from the base's vertical, low obstacles were
  lost with a high base, and a robot under 0.3 m had no walls (ADR-0216).
- Back on a floor by elevator, the first loop could be closed from inside the cabin, which looks alike everywhere: the
  pose jumped 2.7 m and back. Loops now wait until the robot is out of it (ADR-0209), and the first one has to agree
  with where the ride left the robot, or with two others (ADR-0210).
- A ride the IMU measured through a gap of its samples, 2.1 m read for 3.9 with 0.6 s lost in the brake, drew its floor
  at that height as if measured. The floor is now one of unknown height, and the ride's uncertainty says how far it may
  be off (ADR-0208).
- An elevator ride a few seconds after the IMU's mounting was learned could stay open for good, and both floors were
  mapped as one: with the scale learned, the IMU's rest is measured anew (ADR-0211).
- An IMU mounted half around from its TF could pass for right when it, or the odometry's frame, leaned a degree or two,
  and the map lost its elevator rides (ADR-0207).
- At an elevator, the LiDAR odometry followed the doors as they slid open, 0.6 to 1.4 m with the robot parked, and the
  next floor was placed as much aside. A ground robot stays, or in a confined space goes, as its wheels say, unless the
  scans clearly show otherwise; and anywhere, a registration that jumps farther than a body moves in one scan is not
  taken if the wheels' pose fits as well (ADR-0206).
- A gyroscope that reads the turns wrong but is right between them is no longer said to have a bias that tilts the map:
  a bias has to show in both (ADR-0205).
- After a tracking loss in one of two rooms built alike, the first loop closure could put the rest of the run in the other
  one. A session that no relocalization placed is placed by its loops only where they agree (ADR-0204).
- Lost while driving a route again, a session was looked for no farther than 2 m from there, as if it had been
  standing: its speed is now that of its scans.
- A ride whose barometer went silent for a moment read short: what the sensor caught up after the gap was taken out as a
  step of the air pressure (a Summit XL's ride of 3.9 m read 2.4 m, since 0.10.0; ADR-0201).
- A keyframe's graph update takes the poses it changed, not the whole floor: 1.2 ms for 6.2 at 20000 keyframes on one
  floor, the same map (ADR-0200).
- Live, an elevator ride could read short or be lost with the machine busy: the IMU's samples went to the first frame
  processed after they came. Each frame now takes the samples up to its own stamp, and waits for them (ADR-0198).
- On a loaded map `map` is the map's floor 0: a run that started on another floor published that floor as `map`, and
  the node published in `map` before the run was placed on it (ADR-0192).
- The simulator delivers a LiDAR scan at the end of its sweep, stamped at its start, as a driver does, and the bags it
  writes record it then: it came at its stamp, before the IMU samples of its sweep (ADR-0188).
- An accelerometer at its full scale is told by its largest value read ten times in a second over 1.1 g: the samples at
  it are counted in `InputRejections::imu_saturated` and their force is not read for the mounting, the gravity nor the
  rides (the gyroscope still is), its scale is no longer learned, and a warning says so. A +-11 m/s^2 accelerometer
  under a 3 m/s^2 vibration drew three floors for two, one 8.7-54 m off (re-audit FUS-22, ADR-0187).
- A frozen IMU driver, repeating its last sample with new stamps, is taken as a missing IMU: ten exact repeats from a
  source that showed noise in its first samples are dropped until one changes, with a warning and
  `InputRejections::imu_frozen`. Before, the frozen rate was integrated as a turn: a floor 6.2 m off its height, or
  lost (re-audit FUS-21, ADR-0186).
- An external odometry's jump is held: a pose further from its own track than any motion is dropped if the odometry
  comes back (a spike), and re-anchored if it goes on from there for 0.5 s (a driver restarted), with a warning and
  `InputRejections::odom_jump`. A 10 m reset of a wheel odometry put the pose 9.7 m off in silence (re-audit
  CIERRE-03, ADR-0185).
- A multirotor's own accelerations no longer lean its gravity nor pass for rest: it tilts into every change of
  speed, its accelerometer along its own z, and the base's acceleration by the odometry now holds the gravity tracker
  and the priors back on a flying robot as on a ground one (NTU VIRAL with the IMU: spms_01 2.50 -> 0.94 m, rtp_01
  0.379 -> 0.288 m ATE) (ADR-0183).
- The LiDAR's constant-velocity prediction is per second, not per scan: with scans dropped (0.8 s gaps in a merge of
  two LiDARs) it predicted an eighth of each turn and a drone's map ended 80 deg off (NTU VIRAL eee_01: 8.1 -> 0.72 m
  ATE). A degraded registration's step is bounded by `max_acceleration` in every direction, not along its weakest only:
  a drone 20 m up without an IMU ran away upwards and upside down (spms_01: 24.2 -> 4.7 m) (ADR-0182).
- After a restart of the odometry (a tracking loss, a ride the odometry did not see), `floor_<k> -> odom` is the
  floor's own until a keyframe of the new session joins it: the old session's correction was applied again to an
  odometry that already carried it, and a run continuing a loaded map was published 22 m off through an elevator ride.
  The output jumps (`output_jumps.csv`) now measure across a restart, as the output reads: a ride the odometry did not
  see shows at its floor change as the ride's height, the published robot holding its height through the cabin
  (re-audit ROB-08, ADR-0180).
- A map continued keeps its keyframes that are no place (an elevator cabin's, a climb's) as none: `not_places` in
  `metadata.yaml`; `load_map` made them places again (re-audit CIERRE-14, ADR-0179).
- A `start_floor` the place cannot check is said: on floors built alike the place verifies on the floor given and on
  others, and a wrong one was taken in silence (re-audit ROB-12, ADR-0181).
- A run on a loaded map whose first session is not relocalized gets a floor that is not placed (`placed: false`, no
  `map -> floor_<k>`): nothing ties it to the map's floors, and it was placed with the run's odometry as the map's
  frame, 20 m off (re-audit B-1, ARQ-01, ADR-0178).
- A lost session whose place verifies at two places of its floor (two rooms built alike) is not placed by either:
  every candidate is verified, not the first on each floor, and the session is left unplaced, said, as when its place
  verifies on two floors; it was placed in the twin room 22 m away, and loops joined it there (re-audit C3,
  ADR-0177).
- A loop closure that turns the graph by more than 90 deg (`BackendConfig::loop_max_turn_deg`) is refused before the
  Mahalanobis gate, linear in the error, judges it: in a corridor with pilasters, with the heading of its `Degraded`
  keyframes known to 40 deg after 110 m, a loop turned by 180 deg and 108 m off passed it (re-audit C2, ADR-0176).
- With the robot's odometry as the LiDAR's prior (`external_odometry.prior: true`), what a scan observes of its
  translation is judged against the map's normals, not its own: with a sparse LiDAR (16 rings, 50 m) the points where
  its rings meet the floor and the walls seemed to face a featureless corridor's axis, and the pose froze while the
  wheels drove on (41 m off after 60 m; now 0.4 m). Without the robot's odometry such a corridor still freezes the
  pose, `Degraded` (re-audit C1, ADR-0175).
- The last view at the end of a bag, after the saved map's optimization, is stamped with the time of the last data,
  not the last keyframe's: the odometry, the transforms and the floor's cloud went back in time by up to a keyframe's
  interval (it failed the Lyrical CI on the 0.10.0 tag, when a periodic cloud had been sent after that keyframe).

### Known issues

- A group of people walking with the robot, a few metres ahead at its speed, drags the LiDAR's odometry with it (8
  people on a 60 m corridor: 35 m short); with the wheels as the prior it is said, not corrected (re-audit B-5,
  ADR-0190).

## [0.10.0] - 2026-12-20

### Added

- The simulator injects sensor faults, from `SimConfig` or the scenario runner's command line: a pressure step or
  spike (`--baro-fault`), a frozen IMU (`--imu-freeze`), a clipped IMU (`--imu-saturate`) and an accelerometer
  vibration (`--imu-vibration`), builds a scenario's floors at another height (`--floor-height`; its stairs and ramp
  climb the whole storey, steeper) and starts a run moving, partway through its trajectory (`--start-at`, ADR-0157).
  All are off by default, and a run without them is bit-identical (ADR-0154, re-audit G0-4).
- The simulator also silences the IMU (`--imu-gap`), holds a gyroscope bias (`--gyro-bias`), mounts the IMU off its
  TF (`--imu-mount-error`) and walks at another speed (`--walk-speed`), and each CRITICAL defect of the 2026-12-15
  re-audit not fixed yet is a test that fails today, run with `WILL_FAIL` (`known_critical_test.cpp`; ADR-0159,
  re-audit G0-3).
- A ROS test runs the node on a simulated bag and compares the pose it puts in the TF tree and the floor it says with
  the simulator's truth (ADR-0160, re-audit G0-5).
- The scenario runner blinds the camera for a while (`--camera-blackout t0:t1`).
- A hand-held rig without a barometer is warned at start that its odometry's height drift looks like a gentle ramp,
  so that after a walked climb the floor change may stay open or the level reached be misplaced (known limitation
  B-4, documented in `docs/user/troubleshooting.md`).
- An IMU whose TF is tilted a few degrees off it is a known limitation (re-audit C10): its gravity holds the walks
  to a wrong up and they slope into false floors. Documented in `docs/user/troubleshooting.md` (ADR-0172).

### Changed

- A barometric height that changes faster than any vertical motion is no longer taken as one: a spike is held and a
  step of the air pressure (a door, the ventilation) is taken into the reference, so neither draws a floor or bends
  one. New `sensors.barometer` options `max_vertical_speed` (5 m/s; 0 turns the gate off), `jump_margin_m` (0.6 m) and
  `step_confirm_s` (0.5 s); held samples are counted as input rejections (ADR-0155, re-audit CIERRE-02, FUS-06).
- The multi-seed acceptance judges each floor placed by a measured ride, even when the run has a ride no sensor saw
  (before, one such ride exempted every floor), and the nightly fails on a severe run (a crash, a wrong floor count, a
  false loop, a floor over 5 m or 10 deg off) that `docs/known_failures.json` does not list, whatever the scenario's
  pass rate (ADR-0153, re-audit CIERRE-16/17). Every push also runs five seeds of S05, S06, S11, S15 and S17 under the
  same severity check, not seed 42 alone (re-audit G0-2).
- A gyroscope bias that the integration does not take off (it is measured only at a start at rest) is now said as a
  warning once the turns show it, and the IMU's mounting is no longer "confirmed" while it is left in (ADR-0156,
  re-audit CIERRE-12). What the system does is unchanged.
- A run that does not start at rest measures its elevator rides from its second second, along the IMU's provisional
  vertical, instead of after 31 s, when its gravity has settled; a ride in that half minute was missed and its two
  floors merged in silence (ADR-0157, re-audit VERIFY-01). Runs that start at rest are unchanged.
- An elevator ride whose height is not a whole number of floors of `floor_height_prior` is a level at its measured
  height, with a warning to check the prior, instead of being dropped as no floor change (one floor for two) or, with
  a barometer, never closing. A transition whose height settles off every level closes by force within three times
  `max_transition_s` (ADR-0158, re-audit MULTI-01, MULTI-12). The fusion no longer pulls such a level to the prior: no
  height prior is put between two floors whose gap is off a whole number of storeys, and the measured height is kept
  (it was published up to 1.5 m off; also MULTI-08, a 3.6 m storey placed at 3.0 m).
- Height the odometry gains while walking at a floor's slope, with a transition open, no longer makes a level: a
  hand-held rig a few steps up and then along a corridor where the LiDAR odometry crept 0.73 m closed a false level
  1.19 m up, and the stairwell that followed was measured from it (GEODE Stairs_Beta: 4 levels for 2, ATE 3.95 m; now
  2 levels, 1.56 m) (ADR-0161). Drift against the climb is no longer added to it either: it made a 0.90 m plateau a
  third floor.
- A ramp walked slowly is a floor change: at 0.25-0.4 m/s the slope windows never held their run, no transition
  opened, and two floors were drawn as one with 38-44 false loops. The windows now reach back until they hold it. With
  a prior, a climb that measures nearer half a storey than a whole one (a landing the odometry over-read) is a level
  once walked on, not when it settles; and a keyframe within 5 m of path in its own session (new tuning
  `bow_exclude_recent_m`), not only within 10 s, is no visual loop candidate (ADR-0162, re-audit C7, MULTI-02,
  MULTI-17). Nothing changes at 1 m/s and over.

### Fixed

- `scripts/check_before_push.sh` checks the worktree a push is made from: the pre-push hook, which every worktree
  of the repository shares, checked the checkout that installed it with the other worktree's file list and failed on
  any file only that worktree has. Each checkout has its own clang-tidy compile database; `--where` prints both.
- The map no longer depends on when the node starts to receive while the robot is moving: a Summit XL recording
  replayed from 2-5 s after its start drew a false ramp or stairs 2.6-8.7 m down on one floor. Until the IMU's gravity
  has settled (31 s after a start that moves), a ground robot's roll and pitch are bounded by its provisional
  vertical (not in a turn, where it leans), its gravity learns the gyroscope's bias in that time, and the floor manager
  allows that vertical's error in the slopes that make a climb (ADR-0164, re-audit A18, V2-02). A start at rest, and a
  hand-held or aerial one, are unchanged.
- A tracking loss during which a floor change could go unseen (no height sensor sending all along, blind for 6 s or
  more) is no longer put back on the floor it left because its place verifies there alone: floors built alike look
  the same, and an elevator ride with the IMU silent drew one floor for two, with 38 loops between them. Its floor is
  unknown, a floor of its own, and the log says so. A height sensor silent at any time of the loss, not only at its
  start or end, leaves the change unobservable (ADR-0165, re-audit C4, MULTI-05, FUS-04).
- A ground robot's own accelerations no longer lean its gravity or scale its accelerometer: a car driven in CARLA with
  its IMU drew maps that climbed (Town05 400 m, ATE 112 m; now 1.46 m) and learned a perfect accelerometer 4 % off.
  The gravity tracker is held back while the odometry shows the base speeding up or braking, and catches up quickly
  once it is quiet; the scale is measured against gravity plus the base's acceleration; and the gravity priors wait
  until the base is not accelerating. Hand-held and aerial runs are unchanged (ADR-0166).
- A floor opened after a loss that could hide a floor change (no height sensor) is assumed a storey up, and that
  guess is no longer taken as exact: stairs down from it landed on the floor the session had really been on, and the
  floor below was drawn there with 16-17 loops across floors. An arrival from it that could as well be the next
  level is a floor of its own (ADR-0167, re-audit C9).
- A floor reached across a turn nothing measured (a camera blind in a ramp's U-turn, no IMU) is no longer placed in
  `map` by the odometry as if the body had not turned (43 m and 90 deg off, published so, its heading declared known
  to 8.6 deg). The transition says its heading is unknown, the floor gets no `map -> floor_<k>` until the fusion or
  anchors place it, and the log says so (ADR-0168, re-audit C8, MULTI-18).
- Such a floor is saved `placed: false`, out of the map's `global_cloud.pcd`, with the point where the body was blind
  (`blind_point`, `blind_reach_m` in `transitions.yaml`). `strataslam fuse` turns it about that point and places it
  by its structure when that fits unambiguously; otherwise `floor_transforms.yaml` says `placed: false`, the fused
  global cloud leaves it out and the report asks for anchors. The sixteen known severe runs of the nightly are none
  now, and `docs/known_failures.json` is empty (ADR-0170, MULTI-18).
- An elevator ride with the odometry blind at its doors (a camera dark from 2 s before the ride to 3 s after it) is no
  longer recorded as tracked throughout, its place known to 5 cm, while the floor reached was 1.06 m off: the walk not
  seen makes it no continuous transition, its place known to as far as the body may have walked, a warning says so,
  and the fusion places the floor by its structure (0.11 m off; ADR-0171, re-audit C4).
- Frames far apart (a node short of CPU dropping scans) no longer average an elevator ride's push and brake away:
  the floor manager is stepped through the IMU in between, 0.1 s at a time. A ride between scans 5-20 s apart went
  unseen or was measured +5.4 m for +3.7 m. The node reads the IMU, the barometer and the wheel odometry in a thread
  of their own, and a warning says when over 10 % of the IMU's last 10 s is missing in gaps over 0.1 s (ADR-0169,
  re-audit C13, V2-01).
- The README and `docs/user/mapping.md` said that no loop is ever closed between two floors. That holds for two
  floors the system tells apart; a floor change it misses (a slow ramp, a discarded ride, a height sensor silent
  during the ride) leaves two floors in one submap, and loops can join them (re-audit 2026-12-15). The
  troubleshooting entry of the slow ramp now says that a barometer does not prevent it.
- A hand-held rig that starts moving with a gyroscope bias no longer draws a false floor: its IMU's gravity, which
  from 31 s bounded the odometry with only half of the bias learned (0.02 rad/s: a false ramp of 1.9 m and a third
  floor), bounds it once the integration has learned the bias the turns show, within 0.005 rad/s; the log says
  when (ADR-0173, re-audit C11).

## [0.9.2] - 2026-12-15

### Fixed

- A hand-held rig put down or picked up at the top of a walked climb no longer closes the level there, at the last
  keyframe before it (ADR-0150): its floor was reached up to 1 m off. Bisected from 0.6.0: a regression of 0.7.0
  (ADR-0136). On Elevator-VIGS Station2 the round trip's error went from 1.21 to 0.25 m, the real sequences' mean
  error from 0.37 to 0.31 m.
- A run that ends during an elevator ride measured by the IMU alone, before the cabin brakes, no longer counts a floor
  change from the unbraked height (ADR-0152): a hand-held recording ended with a 7.9 m ride that was never there.

## [0.9.1] - 2026-12-14

### Fixed

- The core builds with GCC 15 (ROS 2 Lyrical): a test of 0.9.0 (`map_load_test.cpp`) filled a cloud from an initializer
  list, which GCC 15 takes for a maybe-uninitialized read, an error under `-Werror`. No change to the library.

## [0.9.0] - 2026-12-14

### Added

- A run can continue a saved map (`output.load_map`; `output.start_floor` for floors built alike): the run starts
  with its floors, keyframes, transitions and levels, is placed on it by relocalization, and the map it saves has both
  runs (ADR-0146). Maps of the LiDAR's odometry.

### Changed

- The save takes about a third less memory at its peak: the floor cloud is built voxel by voxel as the keyframes
  come, not from all the floor's points held at once (ADR-0147; on a simulated floor of 1.2 M points, 52 MB on top of
  the run where it took 79). The map saved is the same.

### Fixed

- Offline, a bag compressed file by file (`ros2 bag record --compression-mode file`, its files `*.mcap.zstd`) is read
  as `ros2 bag play` reads it: the node could not open it. Bags compressed message by message were read already. As
  with `ros2 bag play`, rosbag2 leaves each file decompressed next to it (`*.mcap`): it needs that disk space
  (ADR-0148).
- Offline, a sensor's mounting the bag lacks (the Summit XL's 2024 recordings have no IMU frame in their TF) can be
  given by a static publisher run alongside: the node took the TF from the bag alone and waited for it forever
  (ADR-0149).

### Known issues

- A route driven back the other way adds its keyframes as the first time (ADR-0145, considered and rejected): the
  Summit XL, which returns along the corridors it came by, anchors few of its scans, and the memory grows with the time
  driven both ways. Keyframes are not pruned yet (audit ARQ-05).
- On the Summit XL's recordings the barometer measures the rides up 0.4-0.6 m longer than the rides down, and the
  maps show a pitch of about 1.3 degrees along the floors; both are under study.
- Still open from 0.8.0: a ramp climbed slowly without a barometer (MULTI-17).

## [0.8.0] - 2026-12-13

### Changed

- Live, the floors are placed in `map` by all their transitions, as in the saved map (ADR-0139). Each floor was
  placed once, by the ride or the stairs that first reached it, and kept there: a ride whose odometry drifted left the
  floor off by that drift for the whole run (up to 3 m in the simulated two-building run, now 0.1 m). A later
  transition that corrects a floor now moves it in `map`, which shows as a jump where the floor changes. A floor the
  fusion places by the height prior alone, having rejected its transitions, keeps where the odometry placed it.

### Fixed

- A floor's height in the fusion no longer counts the keyframes of the rides and stairs it is in: those of an
  elevator cabin or of the steps of a ramp put the floor at the height of the ride, and its height was rejected
  (ADR-0139).
- A transition whose odometry restarts while the robot turns keeps the turn: the gyroscope's turn in the blind time
  was taken for a change of the odometry's frame, and the floor reached was placed off by it (9.9 deg in a simulated
  flight; ADR-0140).
- A loss shortly before a floor change, on a floor a height sensor says the robot kept, no longer puts the change into
  the floor reached: the session's keyframes are the floor's it left, the climb is the transition's (ADR-0141).
- With a barometer, an odometry drifting slowly on one floor no longer opens a ramp to a floor that is not there: the
  odometry's height is taken for drift when it differs from the barometer's by more than the two sensors' uncertainties
  explain, not by a fixed 1.5 m plus a quarter (1.83 m of drift on a Summit XL corridor made six levels for three;
  ADR-0142).
- A split level reached from a floor high above the start is a level of its own again: the floor's uncertainty,
  accumulated on the way up, was counted twice against the arrival, and a 1 m split level 12 m up a car park was taken
  for the floor it left (ADR-0143).

### Added

- The simulated scenarios hold the floor placement the node publishes at the end to the bounds of the live map's
  (1 m, 5 deg, the scenario's height bound).
- The live viewer plots the IMU's angular velocity and acceleration (x, y, z) under the level line. The plots show the
  whole run from its start; the timeline starts folded and the log and camera row is narrower, so the 3D view is
  larger.

### Known issues

- Two levels a few tenths of a metre apart (a mezzanine reached again after several climbs) can be mapped as three: an
  arrival that could be either is a level of its own (ADR-0108). `strataslam fuse --same-level` joins them
  ([troubleshooting](docs/user/troubleshooting.md)).
- Without a barometer, a slow vertical drift of the odometry while a floor change is open can close as a ramp of 1.5-2 m
  that is not there (a hand-held rig's basement: the IMU opened the change on a false push).
- A hand-held LiDAR without a working IMU or barometer can climb tens of metres in a stairwell from its odometry alone.
- Still open from 0.7.0: a ramp climbed slowly without a barometer can stay one floor with the floor it leads to
  (MULTI-17).

## [0.7.0] - 2026-12-12

### Added

- How far the robot published in `map` jumps without moving (ADR-0137). A loop closure, a route driven again or a
  floor reached again moves it at once; `odom` does not jump, but a planner in `map` sees it. The node logs the
  largest jump on a floor and where the floor changed at the end of a run, and writes each jump of 0.05 m or 1 deg
  and more to `output_jumps.csv` in the map. Every simulated scenario reports the same (`output_jump_max_m`,
  `output_jump_p99_m`, `output_floor_change_jump_m`, ...), and `scripts/run_seeds.py` lists them, so that a change
  that makes the published robot jump more shows on the seeds even when the map's error does not.
- The whole building for any ROS viewer (ADR-0096). `/strataslam/map_cloud` (`PointCloud2`, latched) is every
  floor's cloud as one, in `map`, with the floor of each point (`floor`) and its floor's colour (`rgb`);
  `/strataslam/map_cloud_camera`, the same with the camera's colours (`fusion.colorize_cloud`). `/strataslam/transitions` (`strataslam_msgs/Transition`, latched) is one
  message per transition the map records, and `/strataslam/markers` (`MarkerArray`, latched) draws every floor's path
  and the transitions. `/strataslam/camera/keypoints_image` and `/strataslam/camera/depth_used` are the camera view as
  plain images. An RViz2 configuration comes with the package (`config/strataslam.rviz`), and the user guide has a
  section on [other viewers](docs/user/viewers.md). Until now RViz2, Foxglove
  or PlotJuggler showed the current floor and its path only.
- RViz2 and PlotJuggler show what the live view shows (ADR-0097). `rviz:=true` opens RViz2 with the package's
  configuration; `config/strataslam.pj4.xml` is a PlotJuggler 4 layout that starts its ROS 2 subscriber when opened,
  and `wait_for_viewer:=true` starts a bag once a viewer started apart listens. New topics for them:
  `/strataslam/robot` (the robot, its pole and arrowhead above the building), `/strataslam/top_view` (the paths and
  transitions above the building), `/strataslam/level` (`strataslam_msgs/LevelLine`, the level line by floor and the
  barometer) and `/strataslam/imu` (the IMU the SLAM uses). At the end of a bag with a viewer, the building is shown
  as the fusion places the floors; the TF tree keeps the live placement. A transition is drawn going up or down,
  then across.
- Autosave of a live run (ADR-0122): with `output.autosave_period_s` (0, never, by default) the map as it stands is
  saved every so many seconds, into one folder per run where the map is also saved when the node stops. A crash, an
  out-of-memory kill or a power cut loses at most that much of the run; before, it lost all of it.
- `/diagnostics` (ADR-0123): per sensor, the messages the node received, dropped and never got (gaps in the stamps),
  once a second; a loss is also said in the log and the counts are in the summary of a save.
- `time_offset` for every sensor (ADR-0126): added to its stamps, it puts a sensor whose clock is off on the others'.

### Changed

- The live view uses Rerun 0.45 (`rerun-sdk[numpy1]==0.45.0`, the optional extra `viewer`), which works with the numpy
  1.x of ROS 2 Jazzy. Rerun's pin moves from 0.22.1 to 0.45.0; the pin on `pyarrow==16.0.0` is gone (the extra
  `numpy1` brings a pyarrow that loads with numpy 1.x), and so is the code for Rerun 0.22.
- The loop gate takes the two poses' covariance from iSAM2's Bayes tree instead of building the whole floor's
  marginals for every candidate (ADR-0129): 6 ms instead of 83 ms per candidate at 8000 keyframes. A loop candidate's
  clouds are prepared once for its starts and the search for a rival (ADR-0130), with the same results.
- The simulated scenarios judge the building, not only its floors one by one (ADR-0099). Every scenario measures
  where the live map places each floor against the building, how far each loop's relative pose is from the true
  one, and how many levels the trajectory stands on; it requires one floor per level, no loop 1 m or 10 degrees off,
  and each floor within 1 m, 5 degrees and 0.5 m in height. Before, the ATE aligned each floor on its own and passed
  a floor 3 m off or 90 degrees round, and a wrong loop within one floor went unseen. Runs that passed before fail
  now where a floor opened after a tracking loss is misplaced (see the ADR). New unit tests cover the LiDAR loop's
  acceptance (`lidar_loop_accepted`), the loops' weight and robust kernel, the stacking's heading in the fusion and
  the deskew. The nightly baseline records the new pass rates.
- `strataslam eval` checks each loop of the map against the ground truth's relative pose of its ends, and reports
  `false_loops`, `loops_checked` and the worst loop's error (ADR-0099). It counted loops by the floor labels of their
  ends only, so a loop between the wrong places of one floor went unseen.
- `/strataslam/floor_cloud` carries the time of the data, as the path and the transforms do. It carried the wall
  clock: a recording processed offline had its cloud days or years after its transforms, and a viewer that places a
  cloud with the transform of its instant could not.
- The live view's level line has no gap where the floor changes: each stretch reaches the first pose of the next
  one, so a ride's line climbs to the floor it ends on.
- The live view (`viewer:=true`) marks the transitions from `/strataslam/transitions`. It read them from the node's
  log with a regular expression, which made the text of a log line an interface.
- The user guide says that a barometer indoors can read an elevator ride a few tenths of a metre off (the stack
  effect, the ventilation), which a base station does not cancel, and that `floor_height_prior` set to the real
  storey height corrects it in `fuse` (troubleshooting, profiles).

### Fixed

- Live, a colour image and a depth image more than 25 ms apart are no longer one frame (ADR-0138): the synchronizer
  paired the closest it had, however far apart, and a camera whose streams came apart (frames dropped, two clocks)
  lifted its keypoints with the depth of another instant. Such a pair is dropped, and the node says it every 5 s.
- Without `floor_height_prior`, a wait of 10 s on the landing half-way up a storey's stairs opened a level there,
  and the storey was mapped as two (ADR-0136). A climb walked to a level's height is a level once the robot walks
  `plateau_travel_m` (10 m) on it or leaves it the other way (back down after a short corridor); the end of the
  run closes it too. A ride by elevator is decided as before. With a prior nothing changes.
- A route driven again added LiDAR keyframes as the first time, so the memory and the loop search grew with the time
  driven (ADR-0135). Where a keyframe of the map already stands and the scan registers on it, none is added: the chain
  goes on from that keyframe, and the scan is saved in the floor's new `revisits.csv`, so the trajectory stays whole.
- With a camera, every keyframe kept its RGB-D image until the map was saved, 2.2 MB each at 640x480, with no bound:
  a long run ran out of memory (ADR-0134). `fusion.colorize_memory_mb` (1024 MB) bounds them now; over it an image a
  newer one repeats is dropped first, then the oldest, and only the saved map's colours depend on it.
- `fuse` held two floors less than half a storey apart (a level mapped twice, a mezzanine) a whole storey apart, and
  said nothing when the measured storey heights were far from `floor_height_prior` (ADR-0133). Such floors get no
  height prior now, and a storey a tenth off the prior is warned about.
- A ground robot standing in an elevator cabin rose 0.5 m in one LiDAR scan called Good, and the floors above kept it
  (ADR-0131). With its floor and ceiling barely seen, its base no longer moves along its own z axis between scans;
  on a ramp the climb follows the forward motion.
- On a stair landing the LiDAR height slid down 1 m within ADR-0061's bound (ADR-0132). With an IMU, a scan that does
  not observe the vertical takes its height from the accelerometer, fitted to the last second of scans that did, for
  up to 3 s. In an elevator cabin whose scan does not observe the vertical the height is held: it drifted up to 0.3 m
  over a ride and placed the next floor that much off. Storeys climbed by the stairs still read about 0.2 m short in
  the simulator (see the ADR).
- In `mode: single` or `planar`, the IMU samples kept for the floor manager were never taken and grew by 39 MB an hour
  (ADR-0128). They are kept only where the floor manager takes them, and 10 minutes at most.
- A robot's odometry that started after the node's first pose left `odom -> base` with two publishers, the node's and
  the robot's, and the base jumped between them (ADR-0124). The node sees a transform from `odom` it did not send
  and leaves `odom -> base` to the robot from then on, with the correction on top of it.
- Live, every IMU sample, scan or frame that came while the node was busy (a keyframe, a loop closure, a save) beyond
  the 5 its subscription queues held was dropped unseen: about 190 IMU samples and 5 scans per save, 1.7 % of the IMU
  at 1x and 29 % at 4x (ADR-0123). The node now takes every message in a thread of its own and processes them in
  the order they came; what it still loses is counted and said. Its subscriptions are reliable when every publisher
  of the topic is, as `ros2 bag record` does.
- A LiDAR's per-point times were taken as seconds from a float field and nanoseconds from an integer one, always
  counted from the message's stamp: a driver writing nanoseconds in a float made the deskew move points by 10^8 s,
  and a sweep stamped at its end was placed a sweep late (ADR-0125). The convention is now read from the times
  themselves, said at the first scan, and times that fit none are not used.
- A camera_info with distortion was taken as rectified without a word, a colour image larger than its depth read
  each keypoint's depth at another pixel, and a depth of another size than its camera_info was dropped silently
  (ADR-0127). The node warns about the distortion and drops mismatched frames saying why.
- `~/mark_floor_change` ignored `target_floor`: every mark opened a new floor above the current one, a ride
  back to a floor already mapped included, which then shared no loop with its first visit (ADR-0110). The floor named
  is now the floor reached; a floor that does not exist, or the current one, is refused (`success: false`). The new
  request field `below` opens the new floor under the current one.
- A transition was closed by force 120 s after it opened: a wait on a stair landing closed it half-way as no floor
  change, and the two floors were mapped as one (ADR-0111). The limit now counts from the last time the height settled
  or moved.
- `strataslam fuse --floor-height-prior` put a floor reached by elevator 2.9 m off and rejected the barometer's right
  height (ADR-0114): the prior held between the floors' frame origins, and a floor's frame begins where its first
  keyframe was, in a cabin still below the level. It now holds between the levels, where the robot stands.
- `strataslam fuse` reported the floors better known than they are (ADR-0115): their covariances counted the
  constraints it had rejected as outliers. They now count what was kept.
- `strataslam fuse` rejected right transitions that arrive far from the origin of the floor they reach (ADR-0116):
  the transition's uncertainty, between its keyframes, was used as it is between the floors' origins, where its yaw
  is a horizontal error of the lever arm. It is now carried there.
- `strataslam fuse` stacked two floors whose common structure is a straight corridor at an arbitrary point along it
  (ADR-0117): the corridor's stretch fits anywhere along the longer one, and one end of that ridge was taken as the
  answer, "not ambiguous", up to 20 m off. A match that fits as well slid farther than `exclusion_m` is now
  ambiguous, and no constraint.
- `strataslam fuse` said nothing when it put a floor far from where the live map had placed it (ADR-0118): one of
  the two is wrong. It now warns when they differ by more than three times the fused pose's uncertainty (and more
  than 0.2 m in height or 0.5 m across).
- `strataslam fuse` said two floors a storey apart "could be the same level" when one was reached by elevator
  (ADR-0119): it compared the heights of their frame origins, and the frame of a floor reached by elevator begins in
  the cabin, at the height of the floor left. It now compares their levels.
- A map saved where another was kept the other's floors, clouds and `fused/` folder, read back as part of it, and a
  run killed while it saved left half a map under the old manifest (ADR-0120). A map is now written into a hidden
  directory beside its own, flushed, and put in its place whole; files of the user's in it are kept, and a
  directory that holds something else is not written into.
- A map damaged after it was saved (a copy cut short, two saves mixed, an edit) was read as a valid one: a lost row,
  a keyframe twice, a NaN pose, clouds of keyframes that were not there (ADR-0121). The C++ reader and
  `validate_map` (used by `export` and `eval`) now refuse it and name the file.
- Two elevator rides with a stop of a few seconds between them, measured by the IMU: the second was dropped and the
  robot left on the floor of the stop (ADR-0112). It now measures from the first one's rest.
- An elevator ride back down that the barometer read a few tenths of a metre short of the floor it had left opened
  a level of its own (ADR-0109). A ride the barometer measures was taken as exact; on recorded rides it is 0.01-0.60 m
  off. It now adds 0.3 m to the uncertainty of the level it reaches, as an IMU-measured ride adds its share.
- In a tall building climbed by the stairs, an elevator ride down could put the robot on the floor below the one it
  reached, and draw the two floors as one (ADR-0108). Each level's height carried the stairs' errors unseen. A climb
  the odometry measures now has an uncertainty (7 %), and an arrival that could be either of two levels is a level
  of its own, with a warning.
- An elevator ride there and back with a camera and a barometer joined the cabin upstairs to the cabin downstairs by
  a loop a storey off (ADR-0107). The keyframes taken in the cabin before a ride the odometry did not see were places
  of the floor reached, and the session lost in the cabin on the way back was relocalized onto them; `strataslam fuse`
  then had two contradictory measures of the floor's height. They are no longer places: no loop or relocalization
  finds them.
- A LiDAR-only walk up the stairs of floors built alike drew two floors as one (ADR-0106). With 16 rings the
  registration loses the height on a stair landing (it jumps metres a second) and, out on the floor above, takes it
  for the copy of the floor it left: the transition ended back at the height it left, no floor change, and loops
  joined the two floors a storey off. A transition that comes back to its height by jumps faster than a body climbs
  (`max_body_vz`, 2 m/s) now leaves the floor unknown: without a height sensor the session after it is a floor of
  its own, with a warning. A lost session whose place verifies on two floors is a floor of its own at once; it
  waited for a place of one floor, which on floors built alike placed it a storey off.
- A LiDAR-only session lost for a few seconds on one of several floors built alike was placed on another floor,
  the first where its place verified, and the rest of its floor was drawn in that floor's map (ADR-0105). A
  session blind for less than a floor change takes (6 s) is now kept on the floor it left; after a longer loss a
  place that verifies on two floors leaves the session unplaced, and it becomes a floor of its own. A session
  kept on its floor is relocalized no farther from where it was lost than it could go blind, its keyframe before
  the loss tried first: a corridor bay 16 m along and a ring building's side across it, both after 4 s blind, are
  no longer taken for where it was. The time blind counts from the last keyframe before the loss: a ride the
  odometry tracked still, then a short loss at the cabin's doors, may be a floor change.
- A LiDAR loop or relocalization in a place that repeats was accepted at the wrong copy of it (ADR-0104). Scans of
  a corridor with pilasters every 4 m registered to the candidate 4, 8 or 12 m away, or turned round, fitted as
  well as at the right place, and the verification only asked whether the scan fitted: a session relocalized
  after a blackout 17-64 m off and turned round, and a loop left the path 4 m off. A registration that passes is
  now repeated from seeds along the place and turned round; another solution that fits the overlap as well, and
  that what the candidate saw does not contradict more, refuses the loop. A room's walls, floor and ceiling fit a
  scan slid along them too; its furniture and its end, where the candidate saw through, tell it apart.
- The floors' fusion (`strataslam fuse`, `output.fuse_on_save`) placed the floor reached by a ride the odometry did
  not see a whole ride over its level, with no warning (ADR-0098). The tracking is lost in the cabin, and the
  keyframes taken there before the climb became the floor's first ones. The transition was closed on the first of
  them, at the height measured for the whole ride, and the floor's frame counted the climb again. On a simulated
  elevator between floors 3 m apart, the upper floor was fused at 5.9 m. The transition now closes on the first
  keyframe after the ride. The live placement and the TF tree were right.
- The live view drew the end of a ride on the floor it had not reached yet when it ran behind the node (a recording
  processed faster than it is drawn): the floor state is published less often than the odometry, each topic is read
  at its own pace, and the states were read ahead of the poses they belong to. In the level line the floor reached
  drew the climb, from the height the ride left. Each state is now applied once the odometry has reached its time.
- One bad sample could ruin a whole session (ADR-0100). A NaN IMU sample left the pose NaN for good; a barometer
  reading of 0 Pa or NaN made every later keyframe and `finalize` throw, so no map was written; an update the
  optimizer threw on left the floor's graph half changed and every later update of that floor threw too; a NaN loop
  passed the gate; a camera frame shorter than its size was read past its end; and an IMU or barometer that stopped
  left its last gravity and height in use. Every input is now checked where it enters (finite, physically possible,
  a stamp after the previous one) and a refused one is dropped and counted by cause
  (`SlamSystem::input_rejections()`); a floor graph changes in one step or not at all; gravity and height are used
  only while their sensor is sending; and the node publishes no pose that is not finite. A barometer's pressure is
  read in any decimal unit (hPa, kPa, the ZED 2's 1e4 Pa), found from its first sample and said: a height is a ratio
  of pressures; `strataslam doctor` warns of a unit other than Pa instead of failing.
- Saving the map during the run changed the run (ADR-0101). `~/save_map` decided whatever floor change was still
  open and optimized the live floors: a save in an elevator left a ghost floor and the floor reached at the wrong
  height, a save on the stairs mapped the rest on the floor left, and periodic saves left keyframes out of the map.
  A save during the run now writes a copy (`SlamSystem::snapshot()`): the run, and the map saved at its end, are the
  same with saves as without, to the last bit. A floor change still open is not in a map saved during it; the node
  says how many keyframes it leaves out.
- The IMU's mounting was trusted too easily (ADR-0102). A TF 5 degrees off was "confirmed"; a gyroscope's bias over
  turns mostly one way read as a tilt of the mounting, and a robot learned its IMU 27 degrees off; on a recorded run
  a right TF was replaced by a mounting 48 degrees off, and the map got four false floor changes. The gyroscope's
  bias is now estimated with the mounting; the TF is replaced only if it explains the turns, or the accelerations
  for the heading, clearly worse; "confirmed" means within 1 degree, and a TF further off is said, kept, with what
  the motion sees of it. When the IMU's gravity disagrees with the floors, the log says whether the turns point to
  a TF or to the accelerometer. A vibrating IMU is said (its vertical noise against the profile's). The node waits
  for the first IMU message when the IMU is enabled, and says when its messages carry no `frame_id`. The map keeps
  the calibration the run used (`calibration.yaml`).
- A LiDAR in a featureless corridor longer than its range froze: the map stopped at 12.8 m while the robot drove on
  to 53 m, `Good`, even with the wheels' odometry; turning in a round room held the heading still (ADR-0103). Each
  scan now counts the points on surfaces facing each direction of its motion; along a direction none face the motion
  is the robot's odometry, the gyroscope's for a turn, else the constant velocity for at most one second, then the
  scan is `Lost` and the session restarts once the scans see every direction again. The backend's odometry step is
  uncertain along those directions only (it was 10 times wider in every direction); a step whose scans faced
  every direction keeps the 10 times of a `Degraded` keyframe.

### Known issues

- A ramp climbed slowly (about 0.4 m/s or less) without a barometer or another sensor of the climb can stay one floor
  with the floor it leads to, without a message (audit 2026-12-08, MULTI-17): from the odometry alone a slow climb is
  not told from a slow vertical drift. Mark the change with `~/mark_floor_change`, or fuse with anchors
  ([troubleshooting](docs/user/troubleshooting.md)).
- The robot published in `map` jumps where a floor is reached again (it keeps its first placement) and with large
  loop closures: up to 2-4 m on the Summit XL's elevator recordings (ADR-0137). `odom` does not jump; a planner in
  `map` sees it. The live placement is to follow the floors' corrections in a later release.

## [0.6.0] - 2026-12-05

### Changed

- A ride the barometer measured and the odometry did not see closed as stairs when the odometry drifted during it:
  the drift taken out (ADR-0090) left the odometry's height equal to the barometer's, which no longer told a ride, and
  the frontend kept the drifted height. Such a ride is now an elevator and restarts the frontend at the barometer's
  height (ADR-0095). A Summit XL's 3D LiDAR without its IMU mapped the floors of an elevator recording tens of metres
  off; now within a few.

### Fixed

- `strataslam eval` on a map with several floors that was not fused evaluated every floor's keyframes in its own
  frame, on top of each other. It now places each floor where the odometry left it (`placement`, ADR-0064), and
  refuses a floor with neither a fused transform nor a placement.

## [0.5.1] - 2026-12-04

### Fixed

- The floor stacking search of 0.5.0 failed the C++ lint (clang-tidy: two vectors filled in a loop without reserving
  them, and a narrowing of the slice count). Same behaviour: the maps are identical.

## [0.5.0] - 2026-12-04

### Added

- `ground_lidar_camera_imu_baro`, the template with every sensor for a ground robot in a building with elevators (a
  Summit XL): 3D LiDAR, RGB-D camera, IMU measuring the rides, barometer and the wheel odometry as the LiDAR's prior,
  the floors fused when the map is saved.

### Changed

- The live view draws the robot as one arrowhead pointing where it faces, all of it in metres like the map: in 3D at
  the top of a pole that rises from the robot to just above the cloud over it (a map pin, its head not hidden by the
  clouds, a ball at its foot), in the top view the same shape with a dark border. The ball and arrow before mixed
  sizes on screen with lengths in the scene, and the arrow grew long and thin up close and short and fat from afar,
  and in the top view dwarfed the ball; the pole crossed the whole building.
- The live view's transitions take the correction of the floors' paths they join: each end of a stairway, ramp or
  ride is moved by what the floor's loop closures corrected next to it, shared out along it. On a recorded ramp round
  trip the way up hung in the air with its markers, 3.7 m over the floor reached, whose loop closures had put the
  robot back on its level; stairs whose lower half joined the floor showed a step at the cut.

### Fixed

- The live view's camera froze now and then: `strataslam/camera_view` took 537 KB with its depth in 32-bit metres,
  more than a Fast DDS shared-memory segment (512 KB), and as a best-effort message split over UDP it was lost whole
  whenever a piece was. Its depth is now in millimetres (`16UC1`), 384 KB.
- With a barometer, the odometry's height drift is no longer taken for stairs: a walked transition whose odometry
  height exceeds the barometer's by more than its noise and the odometry's own drift explain takes the barometer's
  (ADR-0090). A Summit XL's 3D LiDAR without its IMU opened 8 and 5 levels for 2 on the campaign's elevator recordings.
- A ride the IMU suspected and the odometry did not see restarted the frontend without a session of its own: when the
  ride proved false, the graph's correction at the restart entered the map as motion (a hand-held rig jumped 4.4 m in
  0.2 s). It now starts a session, like every restart (ADR-0091).
- A floor reached again kept the odometry's height, with the drift it gathered on the other floors, held to the floor
  only by a soft bridge: on a ramp round trip through a mezzanine the mezzanine came back 2.5 m over itself and the
  floors' fusion rejected the ramps. Arriving on a floor's level (its place seen, or the transition's height within
  the level tolerance) now puts the keyframes on that level (ADR-0092).
- A floor reached again after a long way on other floors was held by a bridge as tight as after a short one: the
  odometry put a robot 27 m from the elevator it rode down after 450 m of corridors on two other floors, the loop
  closures at the arrival were refused and the fusion turned the floor 15 deg. A bridge now loosens across the floor
  with the distance the odometry went, 0.05 m per metre (`bridge_drift`); its heading and height do not (ADR-0093).
- The floors' structural stacking took the side of its own best match for another pose and refused it as ambiguous:
  turned a step about the floor's origin (where it was reached, an elevator, 100 m from the far end of a corridor),
  the structure swings metres sideways, and the best translation of that heading lay beyond the 3 m that tell one
  pose from another. A pose now competes only from a peak of its own, with a valley between it and the best one. The
  search windows of every heading turn about the structure's centre (the fine one could not turn the far end into
  place before), and a heading's score counts the structure's cells at that heading. On two Summit XL recordings the
  ground floor lay 5 and 6 deg turned under the others (ADR-0094).

## [0.4.0] - 2026-12-02

### Added

- `output.fuse_on_save` (false by default): when the map is saved the node also fuses its floors into `<map>/fused/`,
  as `strataslam fuse` does, and logs the fusion's warnings; the live view shows the fused building in a 3D tab of its
  own, the live map one tab behind. The node says where it saved each map on `strataslam/map_saved` (ADR-0087).

### Changed

- `strataslam fuse` stacks floors whose structure fits elsewhere too (identical floors along a long corridor fit slid
  by a bay) when the transitions rule those other poses out: they carry their uncertainty to the registration, which
  judges the ambiguity among the poses they allow (ADR-0088).

### Fixed

- A ground robot turning for long at speed (a car up a spiral ramp: 25 deg/s at 5 m/s) leaned the IMU's gravity
  11-13 degrees into the turn, and the LiDAR, bounded by it, climbed 21 m for 14 on a recorded car park. A turn
  sustained for 3 s now has its centripetal acceleration, from the odometry's mean rate and velocity, taken out of
  it; while the IMU's heading on the base is not learned yet, a fast turn holds the accelerometer back instead.
  Hand-held and flying sensors are unchanged (ADR-0089).
- `strataslam.launch.py` included in another launch that ends with a Shutdown event: the exit of the SLAM container
  (or of the viewer) emitted a second one, launch_ros shut its ROS adapter down twice and `ros2 launch` ended with
  "Cannot shutdown a ROS adapter that is not running" and exit code 1. The launch no longer acts on those exits when
  it is already ending.

## [0.3.1] - 2026-11-30

### Fixed

- An elevator ride's relative pose took the keyframe before it in the odometry's frame of then and the first one after
  it in the frame the restarts left, carrying the graph's correction (1.45 m on a recorded ride): `strataslam fuse`
  rejected the ride and turned the floor reached. Both are now read in one frame (ADR-0086).
- A ground robot's floor reached by an elevator inherited the cabin's height error of its LiDAR registration (0.45 m
  on a recorded ride: floors 4.34 m apart instead of 3.92 m); it now arrives the measured ride above the floor it left
  (ADR-0086).
- Back on a floor after an elevator round trip, the link to that floor's earlier keyframes counted the time spent on
  the other floor as blind (ADR-0085, 0.3.0): a wrong loop closure turned the whole return by 100 degrees on a recorded
  run, and hand-held elevator rides lost their heights too. Only the time the odometry was blind loosens it now
  (ADR-0086).

## [0.3.0] - 2026-11-29

### Removed

- The fusion's ablation formulations `se3soft` and `euler`: `strataslam fuse` optimizes `Pose4` only, its
  `--formulation` option is gone, and the fusion's YAML files no longer carry a `formulation` key. With them go
  `strataslam_fusion_ablation`, `strataslam_fusion_ablation_synthetic`, `strataslam_tools/bench/fusion_ablation.py`
  and the nightly's ablation step; `scripts/make_results.sh` has six steps (ADR-0079).
- Scenario S04, the negative control without the floor gate, and `BackendConfig::debug_disable_floor_gating`, which it
  set: the backend always keeps one graph per floor. The other scenarios keep their numbers (ADR-0079).
- The profiles of particular robots (`summit_lidar`, `summit_lidar_sim`, `tiago_lidar_camera`, `tiago_camera_only`): the
  templates cover them with their topics and frames (`ground_lidar` or `ground_lidar_camera_imu`), and an
  IMU whose TF is turned about the vertical is learned from the motion (ADR-0058). The ADRs that name them record the
  configuration their results were measured with.
- The profile of a particular camera, `handheld_oak_d_lite`: `handheld_camera_imu` covers it with its topics, frames and
  IMU noise, which `docs/user/profiles.md` lists with its driver.
- The example profiles `handheld_rgbd`, `lidar_only` and `combined_aerial`: replaced by one template per kind of robot
  (see Added).
- Camera presets (`camera: {preset: ...}`, `imu: {noise_preset: ...}`, `strataslam_ros/presets/`): the profile is the
  whole configuration and a saved map keeps all of it (ADR-0053). A profile with `preset:` is refused with what to
  write instead; the values of the tested cameras are in the example profiles and in `docs/user/profiles.md`.
  `strataslam doctor --preset-dir` and the node's `preset_dir` parameter are gone.

### Added

- ROS 2 Lyrical (Ubuntu 26.04) besides Jazzy, both built and tested by the CI; the scenarios' acceptance is measured
  on Jazzy, since Lyrical's OpenCV, Eigen and compiler move a run's numbers (over seeds 1001-1020 the same rates but
  for S16, 18 of 20). The core builds with GTSAM 4.2 and 4.3, which passes a factor's optional Jacobians and its
  pointers with the standard library instead of Boost (`strataslam/common/gtsam_compat.hpp`); the node links the
  packages' exported targets (`ament_target_dependencies` is gone in Lyrical) and subscribes its synchronized images
  with the QoS each `message_filters` takes; the viewer logs with `warning` (`warn` is gone from Lyrical's rclpy, and
  stopping without saving failed). The tools declare their `test` extra in `pyproject.toml` too: Lyrical's setuptools
  overrides `setup.py`'s with it, and colcon ran their tests with unittest, which found none. `scripts/install_deps.sh ros` installs the packages of the sourced distribution
  (`$ROS_DISTRO`), and `scripts/check_install.sh` checks Lyrical with `STRATASLAM_ROS_IMAGE=ros:lyrical`.
- `strataslam_sim_export_bag` writes `profile.yaml` beside the bag: the profile given, or the scenario's own
  settings (a tracking-loss timeout, wheel odometry, the platform), with the bag's topics, the vocabulary beside it and
  the command that maps it. The wheels' `nav_msgs/Odometry` carries its velocity in the base frame, and the wheels'
  and the IMU's messages the simulator's noise as covariances (the IMU without an orientation, `-1`), for a filter
  playing along. `profile_to_yaml` (core) writes any configuration as a profile that reads back as itself.
- `use_sim_time:=true` in `strataslam.launch.py`: the node and the viewer run on the `/clock` of a bag played with
  `ros2 bag play --clock`, as the other nodes playing along must (a `robot_localization` filter). With `bag:=` the
  launch refuses it. A node announces its start on `~/instance` in wall-clock time, so that a node on simulated time
  does not look older than one started before it. With no `/clock` after 5 s of messages (a bag played without
  `--clock`) it says so once, since everything it publishes is stamped 0 until then.
- The live view shows where the robot faces: an arrow from its ball along its x axis in the horizontal, in 3D and in
  the top view, from the odometry's orientation.
- The node takes colour images in `rgba8` and `bgra8` (a ZED publishes `bgra8`), besides `mono8`, `rgb8` and `bgr8`,
  and rows padded past their width (`step`). An image it cannot read is said in the log with the encodings it takes.
- The node reads the per-point time of a LiDAR cloud (for its deskewing) from a field named `timestamp` too, besides
  `t` and `time`.
- Core tests of the RGB-D pipeline (`RgbdSystem.*`): a walk round a room seen at the feature level, tracked by the
  camera alone and closed by a visual loop, and a session after a blind second relocalized on its floor. The visual
  frontend, visual loop closure and relocalization were exercised only by the simulator's scenarios, which the coverage
  job does not run; the core's line coverage goes from 87.3 % to 90.5 %.
- Two scenarios with a ramp between identical floors, S16 (11.3 degrees) and S17 (2.9 degrees) (ADR-0078).
  `scripts/run_seeds.py` runs S01-S17 by default (it stopped at S15), and `docs/seeds_baseline.json` holds the rates
  of S16 (20 of 20) and S17 (15 of 20).
- The IMU and the barometer are watched: one that falls silent for 2 s is said in the log (and when it comes back),
  and a tracking loss while no height sensor sends is an unobservable change, not a stay on the floor (ADR-0077).
- A hand-held rig picked up or put down (from a table, the floor) is told from a floor change by the floor the LiDAR
  sees under it staying, and opens no transition: a hand-held rig's walk on its first floor stayed minutes in a
  transition, and a surveying rig is put down at every stop. A carried rig's stairs end when its bearer walks on, and a
  ride the IMU detects must brake as it pushed. Recorded rides with pick-ups measure closer, with no false level; the
  simulated rides and the scenarios over seeds 1001-1020 are unchanged (ADR-0076).
- The live view marks where each transition joins two floors: a cyan marker where it left (the foot of an elevator
  ride, the top or foot of stairs and ramps) and a larger one where it arrived, labelled with the type and height the
  node measured (`elevator 0→1 +14.77 m`), in the 3D and the top view (`transitions` in the panel).
- `imu.accel_bias: auto | false | [x, y, z]` (ADR-0072, ADR-0074): the accelerometer's offset in its own frame,
  subtracted from every sample. With a LiDAR the node compares the IMU's gravity with the floors it sees at all
  headings: an uncalibrated accelerometer tilts the map and every metre walked climbs (a hand-held OAK-D Lite's: about 3
  cm per metre), which opened false ramps. `auto` (the default) applies the offset it measures, up to 3 deg, and says
  the list to set; `false` only says it. Known, the IMU's gravity also holds the roll and pitch of every keyframe in the
  graph (ADR-0073).
- `external_odometry.prior: auto | true | false` (ADR-0071): with `true` the robot's wheel odometry is the LiDAR's
  motion prior too: it predicts and deskews each scan, carries the pose through a scan the registration loses (no new
  session) and vetoes a degraded registration that leaves it; `auto` keeps it the camera's only, as before. On the
  Summit XL's elevator bag it removes every tracking loss and brings the floor reached onto the one below.
- `scripts/check_before_push.sh`: the CI's quick checks before a push (clang-format, clang-tidy on the changed
  sources of the core, ruff, mypy, links, licences), also as a git `pre-push` hook (`--install-hook`).
- More of a LiDAR's map takes the camera's colours: at save time, the points a keyframe's own image did not see are
  coloured from the images of up to 8 keyframes within 6 m, where the point lies on the surface the image measured.
  The live view shows the colours in a third tab, **3D: colour**, and `/strataslam/floor_cloud` carries them (`rgb`)
  with `colorize_cloud`. `fusion.colorize_views` (8; 0: each keyframe's own image only) and
  `fusion.colorize_image_scale` (1.0; 0.5 keeps the keyframes' images at a quarter of the memory) trade colour for
  time and memory, never the geometry (ADR-0069).
- A planar scanner with a camera maps in 3D: each keyframe also keeps the camera's depth nearest in time, placed by
  the scan's pose (moved to the image's time along the scan's motion), in the map's new optional `depth_clouds/`;
  the floor and global clouds and the live view hold it. The floor metadata records where the sensors sit
  (`cloud_origin`, `depth_origin`), and the occupancy grid casts its rays from them in layers of 0.1 m, so a table
  top the camera saw stays an obstacle (ADR-0068).
- `strataslam export --format grid`: an occupancy grid per floor (PGM + YAML, nav2's map_server), its obstacles the
  points between `--min-height` and `--max-height` above the robot's base, its free space the rays from each
  keyframe's base to them; from any ground robot's map (planar scanner, 3D LiDAR or camera) (ADR-0067).
- Planar laser scanners: `lidar.type: 2d` reads sensor_msgs/LaserScan and registers each sweep in its plane (x, y,
  heading), ground robots only; with a camera, its loop closures are verified and refined by the scans. New template
  `ground_scan_camera_imu.yaml`; `strataslam doctor` expects a LaserScan on that topic. A per-scan trace on
  `STRATASLAM_DEBUG_TRACK` for the LiDAR, as the camera has (ADR-0066).
- A saved map holds the whole building as the live view showed it: every floor's `metadata.yaml` records where the
  odometry left it (`placement`) and the map root has `global_cloud.pcd`, the floor clouds placed by it.
  `strataslam export` takes it when the map was not fused. `strataslam fuse` places a floor that no measurement
  links to the others where the odometry left it (`odometry_placement`, the weakest constraint, with a warning)
  instead of at the origin (ADR-0064).
- `log_level:=` for the launch file (default `info`): `log_level:=debug` shows the traces of the
  `STRATASLAM_DEBUG_<CHANNEL>` channels. The troubleshooting guide told to pass `--ros-args --log-level`, which never
  reached the node in its container.
- Live view: a second 3D tab, **3D: height**, with the map coloured by height (blue low, red high) next to
  **3D: floors**, each floor in its colour.
- README: how to run it with ROS 2 (a real robot, a recorded rosbag, next to a navigation stack). The project logo and the CI, coverage (Codecov), licence, ROS 2 and C++ badges in the README (`docs/media/logo.png`); `scripts/check_links.py` also checks the `src` and `href` of HTML tags.
- One template profile per kind of robot (ADR-0056): `ground_camera`, `ground_lidar`, `ground_lidar_camera_imu`,
  `handheld_camera_imu`, `aerial_lidar_camera_imu`. The simulator bag exporter writes the
  wheel odometry when the profile enables it.
- A visual vocabulary ships with `strataslam_ros` (`vocabularies/tum_rgbd.bin`, trained on TUM RGB-D, CC BY 4.0):
  `fusion.vocabulary: default`, used by the example profiles with a camera (ADR-0054); `fusion.vocabulary` in the profile;
  `save_map` reports the loop closures and repeats that visual loop closure was off without a vocabulary.
- `output.publish_tf` and `map -> floor_<k>` (ADR-0052); profiles as templates with every option.
- `namespace:=` for the launch file; a duplicate node in the same domain refuses to run (`strataslam_msgs/Instance`).
- The node completes the TF tree: `odom -> base` when the robot has no odometry of its own, otherwise
  `floor_<k> -> odom` as a correction on top of the robot's (its own odometry in `strataslam_odom`).
- `sensors.barometer.reference_topic` (a fixed base station) is used; `sensors.barometer.settle_time_s`.
- Ctrl+C on a live run saves the map, as with `bag:=`.
- `strataslam::image_io` (libpng, libjpeg) for the TUM runner and the vocabulary trainer, which no longer load OpenCV's
  imgcodecs and with it GPL code (ADR-0047).
- Tests for every mutant the audit found surviving in the barometer, gravity, floor gate and ablation code.
- Live view of a run in Rerun (`viewer:=true`, online or offline): 3D with each floor in its colour, top view, level line
  and the log (transitions going up or down, new floors and floors recognised as already mapped). Offline, the
  node publishes the floor cloud from the bag loop and waits for the viewer; the map is unchanged by it. What the
  sensors see right now is published on `/strataslam/scan` and `/strataslam/depth_cloud` (odometry frame).
- Same-level candidates while mapping: the node checks each floor against the others as `fuse` does
  (`same_level_candidate()`, ADR-0031) in a background thread and logs the pairs that could be one level; nothing is
  applied and the map is unchanged. On a Summit XL recording it reports the same pairs as the fusion. The height between
  two floors comes from the floor manager (`SlamSystem::floor_altitude()`), not from the odometry frame, which misses an
  elevator.
- The node says at start which sensor tracks the motion and which closes loops, with `auto` resolved
  (`pipeline started: odometry from the lidar (auto), loop closures from the camera and lidar`).
- Profiles of the PAL Tiago: `tiago_lidar_camera.yaml` (the profile of the corridor rosbag) and
  `tiago_camera_only.yaml` (to study the visual tracking).
- `multifloor.mode: floors | single | planar` (ADR-0045). `planar` keeps a ground robot on one plane: no drift in height
  reaches the map (on a Tiago corridor recording the camera, wheels and IMU came closer to the LiDAR map in xy and much
  closer in z). `enabled: false` still means `single`.
- `multifloor: {enabled: false}` also holds through a tracking loss: a session that relocalization cannot place stays
  on the only level instead of opening a floor (ADR-0042).
- The IMU is used however it is mounted (ADR-0044): its rotation, sign convention and scale are learned from the
  motion when the TF or the driver are wrong (the Tiago's base IMU is upside down, missing from its TF); its gravity
  (a Mahony filter with gyro bias) bounds the camera tracking's roll and pitch. `imu.floor_changes: false` uses it for
  gravity only. The Tiago without its LiDAR: 1 floor, 1.1 m xy and 0.43 m z from the LiDAR map (was 6 floors).
- The external odometry (`sensors.external_odometry`, from TF with `frame: odom` or from a topic) is the motion
  prior of the camera tracking: it predicts each frame and carries the pose through tracking losses, which open no
  session (ADR-0043). Before, it was parsed and chosen by `auto` but nothing used it. `odometry_from: external` is
  now an error. It also vetoes camera motions it could not have made. Scenario S14; `tiago_camera_only.yaml` uses
  the Tiago's wheel odometry (24 losses became 0).
- Ctrl+C in the offline mode (`bag:=`) stops reading the bag and saves the map of what was processed; before, the
  node ignored it until launch killed it, with nothing saved.
- Closing the Rerun window ends the viewer node, so the launch ends with the SLAM node instead of waiting forever.
- Camera and barometer in the live view. `/strataslam/camera_view` (`strataslam_msgs/CameraView`, at most 5 Hz,
  320 px wide) carries the image, the depth used and each keypoint with what the tracking did with it (used,
  rejected, unmatched, or kept for loop closures under LiDAR odometry; `VisualTracker::last_keypoint_use()`,
  `SlamSystem::keypoint_use()`); the viewer shows them next to the log. `FloorState` gains `has_baro` and
  `baro_height` (`SlamSystem::baro_height()`), drawn as a line of its own in the level line.
- The offline mode (`bag:=`) processes cameras: colour (or feature frames) paired with depth by stamp.
- ORB keypoints are detected only where the depth is valid (RGB-D): on the Tiago corridor bag the camera-only
  tracking lost 18 % of the frames instead of 42 %; TUM fr1/xyz 0.0143 m (was 0.0137), fr2/xyz 0.0152 m (0.0150).
- Layer 3 of the floor gate is a graph-membership check with its own test; the 30-inlier PnP threshold of visual loops has a test (ADR-0040).
- `scripts/run_seeds.py` and `strataslam_scenario_runner`: every scenario on many seeds, with a regression gate (ADR-0035); `floor_accuracy_all` reported next to `floor_accuracy`.
- `scripts/make_results.sh`: every published result regenerated with one command (nightly CI); `docs/results.md`.
- Real data: TUM fr2/xyz and KITTI raw 2011_09_30_drive_0027 (`strataslam_kitti_run`, full LiDAR pipeline) next to TUM fr1/xyz.
- Synthetic fusion ablation (`strataslam_fusion_ablation_synthetic`): the Euler formulation fails at the yaw wrap without GNC (ADR-0040).
- Camera-noise study (1 px at 640x480 and at 320x240) through `--pixel-sigma` / `--image` of the scenario runner.
- `scripts/install_deps.sh` and `scripts/check_install.sh` (install guide tested in clean containers), `.clang-tidy` with a CI job (ADR-0037), the `ldd` check of linked libraries in `license_audit.py` (ADR-0036).

### Changed
- The CI is four workflows, one badge each, so that a break shows where it is: `core` (core, simulator and tools
  without ROS, coverage, sanitizers), `ROS 2 Jazzy` and `ROS 2 Lyrical` (the install guide in a ROS 2 container,
  one reusable workflow) and `lint` (format, clang-tidy, ruff, mypy, licences, links). A newer push to a pull request
  cancels its older runs.
- Out of confined spaces the gyroscope vetoes the LiDAR's turns it did not see: a scan turned about the vertical 10 deg
  and half the turn away from it takes the gyroscope's rotation and registers the translation only (2 deg and a fifth
  of the turn for 10 s after a confined space). A ground robot's IMU gives its turn about the vertical before its
  heading is learned. The gyroscope's heading drift survives a frontend restart, and a learned IMU mounting turns the
  gyroscope's record instead of clearing it. A ground robot backing into an elevator cabin had turned the floor it
  reached by 21 deg; the floors of its elevator recordings now lie square with each other. Recorded round trips by
  elevator leave fewer open, and S15's worst ATE goes from 0.089 to 0.062 m; one run of S15 with camera
  noise at 320x240 (of five) now fails, by the stairwell slide of ADR-0061's Limits (ADR-0080).
- A LiDAR keyframe's image is the one nearest in time that the LiDAR's motion places (older, between the poses of the
  scans around it; up to 150 ms newer), with the camera where it was then: a camera whose images arrive late (a ZED's, 130-150 ms) left most
  keyframes of a 3D LiDAR without an image, and the map without colour. Relocalization tries the LiDAR first and then
  the camera, as `loop_closure_from` says, a camera's candidate verified by the LiDAR (ADR-0081).
- The IMU's gravity is no longer tilted by a person's gait. The gravity tracker corrects the gyroscope with the specific
  force low-passed over 1 s in the turning body, where it took single samples near 1 g, only some phases of each step:
  walking, its up went 5-8 deg off the floor and the LiDAR's attitude, bounded within 1 deg of it, followed. The
  keyframes' gravity in motion (ADR-0073) is corrected by what the accelerometer has differed from the floors the
  LiDAR sees in motion over the last minutes, at headings all round (`TiltOffset`), also when the profile sets
  `accel_bias`. A hand-held rig's corridors, which went down 2-3 cm a metre and opened false ramps and floors, are
  level; simulated walks without a ride lose their false floor. Over seeds 1001-1020 S11 and S15
  pass on 19 of 20 (fragile seeds: both pass all of 1021-1040, with the tracker as before and as now) (ADR-0083).
- Closing the live view's window while the SLAM runs offers to reopen it, to stop the SLAM and save the map, or to
  stop it without saving (asked again, with the floors and keyframes that would be lost). "Close only the viewer"
  is gone: launch without `viewer:=true` to map without a window. The node has `~/discard_map` for it: no save when
  it stops; an explicit `~/save_map` still saves (ADR-0065).
- Published results regenerated (`docs/results.md`, `docs/scenarios.md`, `docs/benchmarks.md`) at fa5b931, with S15
  in the 20-seed table and the regression baseline (`run_seeds.py` stopped at S14). Against the previous run no
  scenario passes on fewer seeds; S11 goes from 17 to 19 of 20, S06's height error from 0.060 to 0.022 m mean; TUM
  and KITTI are unchanged. `make_results.sh` refuses to start when one of its binaries cannot load its libraries
  (each step goes on past a failed run, so that published zero passes everywhere).
- The pixel thresholds of the visual tracking (matching windows, RANSAC, the reprojection weight) are for a VGA focal
  length (525 px) and grow with a longer one: the same motion and calibration errors cover more pixels. A hand-held
  OAK-D Lite at 720p (1000 px) lost tracking in 46 % of its frames, now 25 %, as at 360p; VGA cameras and the
  simulator are unchanged.
- With an IMU, the LiDAR odometry keeps its roll and pitch within 1 deg of gravity (`max_tilt_error_deg` of the LiDAR
  frontend), as the visual one did: its pitch drift no longer turns a flat drive into a climb (ADR-0058). On a ground
  robot this waits until the IMU's heading is learned from the accelerations. With the Summit XL's IMU, a false floor
  under floor 0 is gone.
- A LiDAR loop closure whose GICP residual is above the fixed bound (`loop_max_mean_error`, tuned indoors) is accepted
  when the residual is at most four times that of the scan registered against its own predecessors (ADR-0057). Outdoors
  most right loops were rejected: KITTI 07 now closes its loop (ATE 0.81 to 0.41 m), 05 gains 12 loops; 06 and 09 are
  unchanged, and on the Summit bags the 10 new loops leave the fit to GPS unchanged.
- The project is now **StrataSLAM** (it was easyslam): packages `strataslam_core`, `strataslam_sim`, `strataslam_msgs`,
  `strataslam_ros`, `strataslam_tools`; the C++ namespace and headers `strataslam`; the `strataslam` command; topics
  `/strataslam/...`; environment and CMake variables `STRATASLAM_*`; default map folder `~/strataslam_maps`.
  Profiles with the old `easyslam:` header still load, with a warning; maps whose manifest has `easyslam_version`
  still read. The binary magic numbers (`ESLM`, `ESVB`) are unchanged, so saved maps and vocabularies keep loading.
- `strataslam_sim` is optional for `strataslam_ros` (a test dependency): `colcon build --packages-ignore strataslam_sim`
  builds the node, launch files and tools without the simulator; only the bag exporter and the tests on simulated
  bags need it.
- Simulated anchors are marked on the estimated map with 5 cm of error, building corners included; the reference placement of a floor uses the keyframes on its level (ADR-0034).
- Validation messages are in English (ADR-0038).
- Developer traces (`STRATASLAM_DEBUG_*`) go through the Logger (ADR-0042).
- `-Wall -Wextra -Werror` on the ROS node and tools.
- `THIRD_PARTY.md` registers the transitive libraries; `planned` rows removed; matplotlib is the optional extra `plot` (ADR-0036).
- `docs/user/install.md` rewritten and tested; `docs/data_format.md` documents `fused/`, the optional payload folders and the integrity checks.
- The live view's 3D map is one view instead of three tabs: switching between the floors in their colour, the
  height colours and the camera's colours keeps the camera, since each tab had a camera of its own (Rerun 0.22 cannot
  share one). The three are layers (`floors`, `height`, `colour`) that the eye in the panel shows or hides; `height` and
  `colour` start hidden.
- The nightly results run as five jobs side by side (seed 42 with the real data and benchmarks, and four groups of
  scenarios) and a sixth that joins them and applies the regression gates: in one job they took 2.6-4.5 h and went
  past the 6 h a job may run on a slow runner. `scripts/make_results.sh` takes `STRATASLAM_RESULTS_STEPS` and
  `STRATASLAM_RESULTS_SCENARIOS`, and `scripts/run_seeds.py --input` summarizes runs already made.
### Fixed

- A session started after a tracking loss was linked to its floor with a fixed 1 m and 0.2 rad, however long the
  frontend was blind: after a 10 s camera blackout the body was 12 m and 47 deg away, and the loop gate refused every
  right loop back to the earlier session, leaving the floor in two pieces. The link across a restart now loosens with
  the blind time, at the speed before the loss (at least 1.4 m/s) and 0.3 rad/s. The scenarios over seeds 1001-1020
  are unchanged (ADR-0085).
- `strataslam fuse` applied an elevator's barometric height between the floor frames with the keyframes' heights
  in them reversed: a floor left at a keyframe above its origin, or reached at one below its own, was placed twice
  that difference off, against the ride's relative pose, which then rejected it as an outlier. The map a run saves
  was not affected.
- A hand-held rig picked up slowly while its bearer walked off, which the lift detection does not trigger on, kept
  its transition open for the walk and the stairs that followed, which closed minutes later as one ramp. A plateau is
  now the height kept, not uninterrupted calm (a carried rig's odometry bobs with each step), and one lived on decides:
  under `plateau_min_change`, on a hand-held rig, the device's height (the floor seen under it unchanged, or a rise
  steeper than any ramp), else a landing on the way (ADR-0082).
- A ride the IMU opened late (a robot still rolling into the cabin, a person still settling) was counted from a second
  before its acceleration crossed the threshold, half its push lost: the brake never matched it and a 19 m ride read
  3 m. The push is now found back where the acceleration left its rest level (ADR-0084).
- A session relocalized after a tracking loss entered its floor where the restarted odometry put it, not where the
  relocalization did. The frontend restarts at the pose before the loss, wrong by whatever the body did blind: after
  a turn with no gyroscope, a quarter turn off. The relocalizing loop, measured against that, failed the consistency
  check without a word in the log, and the session stayed rotated, with every later loop refused against it. The
  relocalization now corrects the session's odometry frame (`Backend::correct_session`). Its keyframes, those
  already recorded and those to come, enter the floor from there. A rejected relocalizing loop is logged. Covered by
  `RgbdSystem.ASessionAfterABlindTurnIsRelocalizedWhereTheWalkBegan`; the LiDAR relocalization takes the same path.
- A ground robot's keyframes took the IMU's quasi-static gravity as an attitude prior before the IMU's mounting was
  learned: with a TF that has the IMU turned half around, every tilt was read backwards and the floor those keyframes
  were on tilted (0.6 deg, a 2.5 m drop over 120 m that the odometry did not have). They wait for the mounting, as
  every other use of that IMU already did (ADR-0058).
- The live view's floor cloud lagged a loop closure by up to 20 s on a long drive (KITTI 06): the node built it from
  every keyframe point at the map's voxel (9 million points, 2.3 s), and its 10 % budget spaced the refreshes 25 s
  apart. The published floor cloud is now a view's: built from at most 3 million keyframe points, its voxel grown to
  keep it under the 1.5 million a viewer draws; refreshed every 3-5 s on KITTI 06, the saved map unchanged.
- The robot's height jumped where it reached a new floor (by up to more than a metre on a Summit XL recording, in the
  live view as in RViz): the correction in `floor_<k> -> odom` carried the latest keyframe's roll and pitch (degrees on
  a ramp), which tilted the whole odometry frame, and each new floor was placed in `map` by its anchor, with the
  odometry's drift since the start. The correction is level now (heading and position), and a new floor is placed where
  the floor the robot came from had it on its corrected map (ADR-0075). The saved maps do not change.
- The live view's path broke at an elevator: in the cabin the odometry stays at the floor it left and the ride's height
  comes at once with the next floor, which started a new piece of path. The pieces are joined where the floor changed,
  to the floors' optimized paths and the transitions' trail as drawn, nearest in time (the floor state and the
  odometry's jump do not arrive together: on a Summit XL recording the first pose on the new floor was still at the old
  height, on a hand-held recording the ride's height came while the transition was open). Where a floor's path took
  over part of a transition's trail (stairs whose lower half joined the floor reached), the trail is joined to it at the
  cut: the step there is what that floor's loop closures corrected (metres on a hand-held recording's stairs down,
  and on a Summit XL recording where a floor's map came out tilted). Transitions are drawn in cyan and lost tracking in
  grey, each with its own name in the level line (they were white like the rest on the path, and both "transition /
  lost" in grey in the level line).
- The live view drew the floors in the odometry frame, each with its `floor_<k> -> odom`: since that TF carries the
  correction (ADR-0075), each floor sat where the odometry was on its last visit, and on the Summit XL's elevator
  recording floor 0 turned by degrees against floor 1. It draws in `map` now: the floors with `map -> floor_<k>` (their
  anchors), the robot and the sensors through `map -> floor_<k> -> odom` (on the optimized map).
- The TF `floor_<k> -> odom` was the floor's fixed anchor: the loop closures corrected the map but never the TF, so the
  live view, RViz and a navigation stack showed the robot off the optimized map by the drift corrected so far (metres
  after the ride on the Summit XL's elevator recording). It now carries the graph's correction at the floor's latest
  keyframe; `map -> floor_<k>` keeps the anchors (ADR-0075).
- The install steps: the README cloned into `strataslam` and then ran `src/StrataSLAM/scripts/install_deps.sh`; both the
  README and `docs/user/install.md` now clone into the repository's own folder, `StrataSLAM`, with its URL. Both say
  that every new terminal must source `~/strataslam_ws/install/setup.bash` (or `~/.bashrc` once) before `strataslam`,
  and the troubleshooting table lists `strataslam: command not found`. `docs/user/install.md` no longer says `fuse`
  runs without the C++ build.
- `strataslam doctor` without ROS sourced printed a traceback (`No module named 'rclpy'`); it now says what to source
  (exit code 3), as do `map` and `imu-noise` on a rosbag. A missing `strataslam_fuse` names the command that makes it
  found, and the command line also finds it in the repository's CMake build (`build/strataslam_core/`).
- `strataslam fuse` ended its output without a newline; it now ends with the folder it wrote. `strataslam doctor`
  with no sensor data said "static transforms for" with an empty list: it says the chain was not checked.
- `scripts/install_deps.sh` installs `make` and `ca-certificates`: since it skips apt's recommended packages, a clean
  Ubuntu 24.04 had no build tool and could not fetch small_gicp over https (`check_install.sh core` failed; the CI's
  runners have both).
- `scripts/check_install.sh ros` runs the first-map tutorial of `docs/user/mapping.md` (simulator bag, doctor, the
  node, save_map, export, grid, fuse, eval) in a shell that sources only the workspace, not just `strataslam --help`.
- A level reached again identified at the end of the run (ADR-0073) left the climb's keyframes on the level it had
  withdrawn, without recording the transition (ADR-0074).
- The live view drew a stretch of path twice: grey while a transition was open, and again in the floor's colour
  once its keyframes joined a floor (a sensor lifted before an elevator, the part of a climb that joins a floor). A
  floor's optimized path now takes over the transition's trail over the time its keyframes cover; what no floor
  takes (a cabin) stays grey.
- A floor bent by the graph and a floor reached again opening a level (ADR-0073). With a calibrated accelerometer
  (`imu.accel_bias`) every keyframe now carries the IMU's gravity (in motion, the accelerometer's 2 s mean, 0.05 rad),
  so a loop that does not close in height is no longer closed by tilting the floor (a hand-held rig's floor 0 sank by
  metres across it). A new level nearer an existing one than a whole level's change is that level when its place is
  found there at the same height by the registration (a mezzanine registers a metre or more above the floor it overlooks
  and stays a level).
- A ground robot's elevator rides (ADR-0070): with `imu.floor_changes: true` the IMU measures a ride only while the
  base stands still, drops one the robot drives out of before it brakes, and no longer keeps a ramp the odometry
  measured from ending (a driving base vibrates); until the IMU's heading is learned, the LiDAR's tilt is bounded by
  the size of the IMU's. On the Summit XL's elevator bag the floor reached was mapped into floor 0 (or, with the IMU,
  a false third floor followed); now it has its two rides and nothing else.
- The CI's Python job installs only the shared libraries the downloaded binaries and Open3D load
  (`scripts/install_deps.sh runtime`, 66 MB on a clean Ubuntu) instead of the build's -dev packages (241 MB on the
  runner): an Azure mirror serving 142 kB/s held it past its 30 minutes twice.
- `fusion.colorize_cloud` did nothing with camera odometry: a camera's map is now coloured with the pixels of its
  depth points (ADR-0068). Per-keyframe clouds keep their colours too.
- The wheel odometry from TF (`external_odometry.frame`) reached the node only as a transform to `robot.base_frame`
  itself: a robot whose odometry moves a frame above it (`odom -> base_footprint`, with `base_footprint -> base_link`
  fixed and `base_frame: base_link`, the Kobuki) mapped without it, silently, and in the simulated Kobuki every
  tracking loss opened a floor. The moving transform is now composed with the fixed chain below it, and an odometry
  that does not arrive is reported after 2 s of camera frames with the frames TF has under it (ADR-0063).
- The per-keyframe clouds of a saved map (`clouds/<id>.pcd`) were in the frame of the sensor that took them, with
  neither that frame nor the sensor's mounting recorded: a reader could not place them (a camera's landed turned by
  90 deg). They are now saved in the keyframe's base frame, placed by its pose, and `metadata.yaml` says so
  (`cloud_frame: base`; older maps read as `sensor`). The floor and global clouds are unchanged (ADR-0062).
- Going down a stairwell between identical floors the LiDAR odometry could slide to the flight above: the registration
  was degenerate along the vertical, jumped by half a metre in a scan and the velocity model carried that on (S15
  failed on 4 of 20 seeds, the floor reached 3-6 m off). A degenerate registration now leaves the prediction along its
  weak direction by no more than a physical acceleration allows (`max_acceleration`, 30 m/s^2, ADR-0061): S15 and S11
  pass on 20 of 20 seeds, KITTI and the Summit and Tiago bags are unchanged.
- After an elevator ride the floor reached was mapped turned against the one left (by tens of degrees on the
  recordings that had it): the LiDAR odometry turns wrong in a cabin. In a confined space (95 % of the scan
  within 3 m) the rotation is now the gyroscope's and the registration solves the translation only; the floor manager
  holds the odometry's height there (ADR-0060). Those floors now arrive much closer to the one left; maps without a
  cabin are identical. The gyroscope's record no longer loses up to 20 ms of turn at each scan.
- Elevator rides were lost when the odometry had opened a transition before them (its drift while walking, a jump as the
  doors closed) and was then lost in the cabin or saw it still: the IMU now takes such a ride, measures it from its
  onset to the cabin's stop, and leaves what came before on the floor it left (ADR-0059). Recorded rides come closer to
  their measured rises or round trips (one that goes up by elevator and down by the stairs closes its loop with its
  start) and simulated rides, lost before, are measured. Stairs and steps the odometry tracks are
  not taken for rides (the IMU's spread), nor is a jolt or a lone brake: the ride whose gentle push a brake ended is
  found back in 60 s of history.
- A floor reached again by the stairs after an elevator ride was linked to its keyframes a ride's height off, and its
  loops with them were rejected: the odometry restarts after the ride at the height measured (ADR-0059). New scenario
  S15 (three floors up by elevator, down the stairs).
- A mounting learned from the motion no longer resets the gravity tracker, which left a moving body without gravity
  for 31 s; a heading within 20 deg of the TF keeps the TF; a frontend restarted after a loss is turned by what the
  gyroscope measured meanwhile.
- A hand-held camera with an IMU (OAK-D Lite) mapped almost nothing: three false floor transitions, one ending as a
  63 m lift. Three causes, all fixed:
  - The start was never levelled: it was tried once, on the first frame, before the IMU had reached the pipeline (0.3 s
    in). When the first frame does not show the floor either, the start now waits for the IMU at rest over half a
    second, up to 2 s, and says so when it gives up. It does not wait when the floor is in view: a start that is already
    moving accelerates in a straight line, which the IMU cannot tell from a tilt (S06 walks off at 0.8 m/s^2: 4.7 deg of
    pitch, a corridor climbed as a 2.3 m ramp). A ground robot's start is still levelled by the ground plane it stands
    on: until the accelerations show its heading, a TF with the IMU turned half around reads its tilt backwards (a
    Summit XL recording got a false floor that way).
  - The floor manager read the IMU's vertical acceleration through the odometry's attitude, so an unlevelled start
    (20 deg) looked like a lift (-0.6 m/s^2). It now uses the IMU's own gravity, from when that can be trusted.
  - The accelerometer's scale was taken from the norm of its mean reading, which shrinks on a sensor that tilts
    (8.9 instead of 9.97 m/s^2): a correct IMU was scaled by 1.099. It is now measured over one-second windows held
    still by the gyroscope.
- An IMU turned about the vertical with respect to its TF (the Summit XL's reads x and y backwards) is detected:
  the mounting learned from the motion also uses the robot's accelerations, since the turns of a ground robot leave
  that heading unobserved (ADR-0058). Before, every slope it reported had the wrong sign.
- The node with a bag that lacks a topic of the profile: it crashed at the end (no pipeline was ever started). It now
  names the missing topic and the bag's topics of that type, and says that no map was saved.
- The live view drew the path of the raw odometry, never corrected by loop closures, so a closed loop looked collapsed;
  it now draws the optimized keyframe path (`/strataslam/path`). A large map (KITTI 06: 9 million points) froze the
  machine: the node publishes the floor cloud at most a tenth of the time, and the view sends at most 1.5 million points
  per floor to each 3D tab. At the end of a bag the view kept the cloud from before the last loop closures: the rate limit
  skipped the final cloud and the node shut down right after saving. After `save_map` the node now publishes the path,
  the floor transform and the cloud of the saved map once more and waits until the viewer has them.
- `strataslam::image_io` declares GTSAM, which its header includes: it compiled against whatever GTSAM was on the
  default include path (Ubuntu's, next to the core's from ROS) and failed in the `ros:jazzy` container. The CI builds
  with two compile jobs: `-j` alone ran its runners out of memory.
- clang-tidy's `performance-inefficient-string-concatenation` in `find_duplicate_keys` (the CI's `lint-cpp`).
- The live view with ROS 2 Jazzy: `rerun-sdk==0.22.1` is installed with `pyarrow==16.0.0` (docs, CI); the latest pyarrow
  refuses to load with numpy 1.x, and `import rerun` failed with it. The launch and the viewer say why Rerun did not load.
- `scripts/install_deps.sh` installs without the recommended packages (306 MB in 407 packages before, more than an
  hour on a slow mirror), gives up on a mirror that stops answering after 30 s and retries; every CI job has a
  time limit (a hung apt download held two jobs for over an hour).
- Codecov counts a line that ran as covered (`partials_as_hits`), as the coverage gate does: gcov's exception branches
  made it report 37 % for the gate's 73 %.
- The CI's Python job installs ROS 2 Jazzy's numpy (1.26.4), since mypy 1.9 cannot read numpy 2's stubs, and rerun-sdk 0.22.1 for the live view's tests; it finds the core's executables, which the artifact keeps in subfolders.
- After the independent audit of 2026-11-04 (`audit/AUDIT_REPORT.md`; every change, with its test, in
  `audit/FIXES.md`): S11 lost its third floor in 4 of 20 seeds (the IMU stopped watching for an elevator during a
  long tracking loss); a new level was placed at the drifted absolute altitude instead of the measured climb (S03 2 of
  20); the ground plane at start-up could be a slab of wall (S02/S10 seed 7017 left 94 % of the keyframes out of the
  map); results changed with the number of threads (now bit-identical with any, ADR-0048); a malformed PointCloud2
  crashed the node; two launches in one ROS domain loaded into each other's container and hung; a node that could
  not start left its launch waiting; S10's "no worse than each modality" compared the wrong value (ADR-0046); the
  scenarios' ATE ignored keyframes left out of the map (map coverage required, ADR-0046); `converged` was always
  true in the fusion; `strataslam eval` printed an ATE of 0 when nothing matched; `.tum` stamps kept two decimals;
  the doctor accepted a NaN K, read a dropped frame as a 50 ms offset, never listened to the external odometry and
  failed robots whose sensors are mounted on joints; manifests listing a floor 100 000 times exhausted the memory;
  duplicate profile keys and extra YAML documents were ignored; `colcon test` collected no Python test with ROS
  sourced and no Open3D.
- `loop_closure_from: both` never tried the camera: it behaved as `lidar`.
- A `camera_info` without K (NaN, as some drivers publish for depth) dropped every frame silently; the node now warns.
- `strataslam fuse` rejected `--same-level` and `--stacking`, which the guide documents.
- A camera loss half-way up a ramp opened a spurious floor (S13: ATE 4.4 m on 5 of 20 seeds); the climb is now kept and split at the restart (ADR-0033).
- Floors after an elevator were tilted by the attitude drift of the restarted frontend; every restart is re-levelled from the IMU at rest or the ground plane (ADR-0033).
- `AnchorFactor` underestimated the noise of a correspondence by sqrt(2), so GNC rejected correct anchor sets (ADR-0034).
- Profiles with a camera preset and no `imu` section raised a YAML exception instead of validating; scalar sensor sections (`imu: 5`) were accepted (AUD-007, AUD-018).
- A truncated `keyframes.csv` aborted the reader; PCD/PLY files declaring huge sizes allocated before checking the file length; non-numeric PLY counts threw (AUD-008).
- `colcon build` on a cloned workspace built one package: the superbuild moved to `superbuild/` (ADR-0041). `strataslam_tools` now builds with `--symlink-install`, installs the `strataslam` command and runs its tests under `colcon test`; `strataslam_sim` builds its tests standalone.
- `multifloor.enabled: false` was ignored (ADR-0042).
- Benchmark counters printed milliseconds with the unit "s".
- An exception inside a ROS callback could stop the node; callbacks, services and the offline reader are guarded.

## [0.2.0] - 2026-11-02

First release. Highlights: one submap per floor with a three-layer gate against cross-floor loops (the
negative-control scenario S04 shows the collapse the gate prevents), floor transitions detected from the
odometry, barometer and IMU, offline fusion in SE(2)×ℝ, camera/LiDAR/combined frontends, a ROS 2 node, the
`easyslam` command line with `doctor`, and a synthetic simulator with exact ground truth. Twelve integration
scenarios pass (docs/scenarios.md). Known limits and deviations from the plan: docs/decisions.md.

### Added
- `easyslam imu-noise`: the four IMU noise values of a preset from a rosbag of the IMU at rest (Allan deviation), with plot and warnings (docs/user/imu-noise.md).
- `handheld_oak_d_lite.yaml` example profile and `oak_d_lite` camera preset (Luxonis OAK-D Lite, depthai_ros_driver topics, BMI270 noise).
- `summit_lidar.yaml` profile (Robotnik Summit XL, LiDAR only, floor height prior off).
- `fuse` lists floors that could be one level (`same_level_candidates`) and accepts the user's confirmation (`--same-level A,B`); never applied on its own (ADR-0031).
- Offline processing of a rosbag (`bag:=` in the launch file): every message in order, no dropped scans, reproducible with one thread (ADR-0029).
- `save_map` logs how many LiDAR scans the node received, to tell a run that kept up with the sensor from one that dropped scans.
- Structural registration of the floors in `fuse` (`floor_stacking`, ADR-0027) and transition uncertainty that grows with the distance travelled; `--stacking on|off` in the `fuse` tool.

By milestone of the development plan:

#### H10 · Release
- User guide, release checklist, CI (core, coverage, sanitizers, ROS 2, python, license audit, docs, nightly),
  Google Benchmark suite, coverage gate script, Zenodo metadata, `CITATION.cff` 0.2.0.

#### H9 · ROS 2 and doctor
- `easyslam_msgs`, `easyslam_node` (composable; QoS sensor data, TF `floor_<k> -> odom`, services
  `save_map`, `mark_floor_change`, `new_session`), launch file with profile validation through pybind11,
  `easyslam_sim_export_bag` (rosbags with optional corruptions), `easyslam_vocab_train`.
- `easyslam` command line: `doctor`, `map`, `fuse`, `export`, `eval`, `vocab train`.
- `easyslam doctor`: the 17 checks of the plan with hints, table / JSON, exit codes 0/1/2.
- ROS 2 tests on simulator rosbags: the node with each example profile (>= 10 Hz), `save_map`, manual floor
  change, invalid profile aborting the launch, the doctor on a correct bag and the five corrupted ones.

#### H8 · Offline fusion
- `fuse()`: one Pose4 per floor, `TransitionFactor`, `BaroHeightFactor`, `CrossFloorMatchFactor`,
  `AnchorFactor`, `FloorHeightPrior` (all with exact Jacobians and `clone()`), Levenberg-Marquardt +
  GNC (truncated least squares), marginal covariances, accepted/rejected report, warnings.
- Formulations `lie4`, `se3soft`, `euler` over identical inputs; `fusion_ablation` tool + Python script.
- `align_pose4_gnc` (Umeyama restricted to z + graduated non-convexity) instead of TEASER++ (ADR-0011).
- Restart of a frontend from the optimized pose; relocalization and altitude policies (ADR-0012..0016).
- Scenarios S07 (anchors + height prior) and S11 (three floors, stairs + elevator, full pipeline).

#### H7 · Combined camera + LiDAR
- LiDAR odometry with camera loop candidates (BoW + PnP) verified and refined by GICP; LiDAR cloud
  colorization from the camera (`colorize_points`). Scenario S10.

#### H6 · IMU and barometer
- Hypsometric height and `BaroFilter` (differential altitude with a base station), `BaroDeltaZFactor`
  (binary, exact Jacobians) in the floor graphs.
- Gravity alignment from a static IMU window or, without IMU, from the dominant ground plane
  (seeded RANSAC); gravity-attitude priors on quasi-static keyframes.
- `ImuPreintegrator` (PreintegratedCombinedMeasurements); elevator detection and height from the
  IMU alone (sustained vertical acceleration with static odometry, double integration with a
  zero-velocity update).
- Frontend restart when a height change is invisible to the odometry; relocalization restricted to
  the current floor when height sensors are active.
- Scenarios S05 (elevator + barometer), S06 (elevator + IMU), S09 (vertical flight).

#### H5 · Multi-floor
- `FloorManager` (OnFloor / InTransition / Lost) classifying stairs, ramps, elevators and flights;
  mid-landing rejection; level assignment; unit tests on synthetic signals.
- Per-floor databases and graphs, pending sessions (relocalization or a new floor with an `Unknown`
  transition), transition records with relative pose, `Backend::promote_to_floor`.
- Scenarios: S03 (collapse 0, ATE 0.027 m, height error 0.10 m), S04 negative control (collapse 86 %),
  S08 (ramp), S12 (camera blackout, session reconnected by loops).

#### H4 · Visual, one floor
- `VisualFrontend`/`VisualTracker`: depth back-projection with range and discontinuity checks,
  guided matching by projection, PnP-RANSAC with mirror-solution rejection, joint reprojection +
  depth refinement, landmark averaging, keyframe selection.
- Own binary bag-of-words (vocabulary tree, k-majority) with inverted index; ORB extractor.
- Visual loop closure (BoW per floor + PnP with >= 30 inliers) through the gated backend.
- Scenario S01: ATE RMSE 0.032 m. TUM fr1/xyz ATE RMSE 0.0137 m (docs/benchmarks.md).

#### H3 · LiDAR, one floor
- `LidarFrontend`: scan-to-local-map GICP (small_gicp), deskew, degeneracy detection from the
  translation Hessian, keyframe selection.
- Scan Context (from the paper), `FloorGraph` (iSAM2 + batch LM), `Backend` with the three-layer
  floor gate and Mahalanobis consistency check, `SlamSystem` (LiDAR path), per-floor voxel map.
- Scenario S02: ATE RMSE 0.015 m, 9 loops accepted.

#### H2 · Simulator and evaluation
- `easyslam_sim`: procedural multi-floor building (stairs, elevator with moving cabin, ramp,
  atrium), scripted trajectories, LiDAR/RGB-D/IMU/barometer/odometry with exact ground truth.
- Metrics (ATE, RPE, SE(3)/4-DoF alignment, collapse rate, height and fusion errors) in C++ and
  Python, cross-checked by a test.

#### H1 · Geometry
- `Pose4` = SE(2)×ℝ with exp/log (Taylor branch), Adjoint, left/right Jacobians and inverses,
  interpolation, SE(3) conversion with tilt check, and GTSAM `LieGroup` traits.
- `docs/math/pose4.md`; ADR-0007 (GTSAM packaging, ASan/Eigen) and ADR-0008.

#### H0 · Skeleton
- Repository layout, CMake build of the ROS-free `easyslam_core`, colcon package manifest.
- YAML profile schema, preset merging, validation with accumulated errors and typo suggestions,
  and `auto` mode resolution (`easyslam_core/config`).
- On-disk map format v1 with readers/writers and round-trip tests: manifest, transitions, floor
  metadata, keyframes and edges CSV, binary PCD/PLY, versioned binary payloads.
- `scripts/license_audit.py` and `THIRD_PARTY.md`.
- CI workflows (core, sanitizers, ROS 2 Jazzy, python, license audit, docs, nightly).

### Changed
- Point clouds default to PCD: `fuse` writes `fused/global_cloud.pcd` (it was PLY) and `easyslam export` defaults to `--format pcd` (`ply` stays available; older maps with `global_cloud.ply` still export).

### Fixed
- The vertical acceleration of the IMU is a trimmed mean: impulses of the sensor no longer open elevators that do not exist (ADR-0032).
- A slow sustained climb (under about 0.06 m/s) no longer passes for drift: the floor reference stays put while the long slope window sees a rise (ADR-0029).
- A calm stretch that lasts and covers distance after a climb is recognized as a level even when the climb is not a multiple of the floor height prior (ADR-0028).
- The relative pose of a transition is measured in gravity-aligned frames, which gives the right floor heights on ramps (ADR-0026).
- The keyframes of a ramp or stairs that changes floor are kept in the map, split between the two floors (ADR-0025).
- A ramp whose slope flickers around the calm threshold no longer closes mid-way; the floor reference follows slow drift at any sample rate; a keyframe linked to nothing no longer aborts ISAM2 (ADR-0024).
- A transition force-closed at a height that is not a whole number of floors no longer opens a floor (ADR-0023).
- Gentle ramps (below the calm vertical speed) are measured over their whole climb (ADR-0021); new scenario S13 and `BuildingConfig::ramp_length`.
- Keyframes created during a transition that ends on the same floor (terrain slopes) were dropped from the map (ADR-0020).
