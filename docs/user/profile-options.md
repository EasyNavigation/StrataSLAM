# Every option of the profile

The whole profile, section by section: what each option does, what it accepts, and what it is when you leave it out. To
write your first one, start with [Write a profile](profiles.md) and come here to look something up.

## How to read this page

- **Required** says whether the profile is refused without the option. Almost nothing is: what you leave out takes its
  default.
- **Default** is the value of an option that is not in the file.
- `auto` lets StrataSLAM choose from the rest of the profile. Each option says what it chooses.
- Lengths are in metres, times in seconds, and angles in degrees, unless it says otherwise.
- Names are exact. A misspelt option is an error, with a suggestion:
  `sensors.camra: unknown key; did you mean "camera"?`. So is an option written twice.
- Everything is checked before anything starts, and all the errors are listed at once, as
  `config error: <option>: <what is wrong>`.

### What is required

Two things: the `strataslam:` section, and one sensor that sees, a camera or a LiDAR. This is a complete profile, for a
LiDAR on `/points`:

```yaml
strataslam: {version: 1}
sensors:
  lidar: {topic: /points}
```

It is for a hand-held LiDAR, because that is the default platform. For a robot on wheels or legs, say so too:
`robot: {platform: ground}`.

### Turning a sensor on

A sensor is on when its section is in the file, and off when it is not. `enabled: false` turns it off and keeps its
settings for another day. Some options are required only while their sensor is on.

## `strataslam`

| Option | Required | Values | Default | What it does |
| --- | --- | --- | --- | --- |
| `version` | no | `1` | `1` | The version of the profile's format. The `strataslam:` section does have to be there |

## `robot`

| Option | Required | Values | Default | What it does |
| --- | --- | --- | --- | --- |
| `platform` | no | `handheld`, `ground`, `aerial` | `handheld` | What carries the sensors. **Set it to `ground` for a robot on wheels or legs**: the default is a person walking. It changes what motion is believed and what `auto` chooses elsewhere |
| `base_frame` | no | a TF frame | `base_link` | The robot's own frame. Every sensor needs a TF from it |
| `odom_frame` | no | a TF frame | `odom` | The frame of the odometry, which never jumps |
| `map_frame` | no | a TF frame | `map` | The frame of the building |

An aerial platform without an IMU works, but gives a strong warning: its attitude is not reliable. How the frames are
joined is in [Mapping](mapping.md#tf).

## `sensors.camera`

An RGB-D camera: a colour image and its depth, aligned to it and of the same size.

| Option | Required | Values | Default | What it does |
| --- | --- | --- | --- | --- |
| `enabled` | no | `true`, `false` | `true` with the section | Uses the camera |
| `rgb_topic` | **yes**, if on | a topic | `""` | The colour image (`sensor_msgs/Image`), rectified |
| `depth_topic` | **yes**, if on | a topic | `""` | The depth aligned to the colour image (`sensor_msgs/Image`): `16UC1` in millimetres or `32FC1` in metres |
| `info_topic` | **yes**, if on | a topic | `""` | The colour camera's `sensor_msgs/CameraInfo` |
| `depth_min` | no | m, more than 0 and less than `depth_max` | `0.3` | Nearer depths are not used |
| `depth_max` | no | m, more than `depth_min` | `6.0` | Farther depths are not used. Set it to where your camera is still accurate |
| `features` | no | `orb`, `xfeat` | `orb` | The kind of keypoints. Leave `orb`: `xfeat` is not built in this version, and the node uses `orb` in its place with a warning |
| `max_features` | no | a whole number, 1 or more | `1000` | Keypoints per image. More of them help where there is little texture, and take longer |
| `extra_cameras` | no | a list of cameras | `[]` | More RGB-D cameras, that work with this one |
| `time_offset` | no | s, from -1 to 1 | `0.0` | Corrects the camera's clock: see [clocks](#clocks-time_offset) |

A `camera_info` with distortion gives a warning. A colour and a depth image of different sizes are dropped, and the log
says why.

**Several cameras** (`extra_cameras`). Each one is given by its three topics:

```yaml
sensors:
  camera:
    rgb_topic: /front/color/image_raw
    depth_topic: /front/aligned_depth_to_color/image_raw
    info_topic: /front/color/camera_info
    extra_cameras:
      - {rgb_topic: /rear/color/image_raw, depth_topic: /rear/aligned_depth_to_color/image_raw, info_topic: /rear/color/camera_info}
```

- All of them follow the robot's motion together: it is enough that one sees something. They also recognize places (what
  the front camera saw on the way out, the rear one sees on the way back) and colour the map.
- Each one is placed by the TF of its depth images' `frame_id`: that calibration has to be good. They share the main
  camera's depth range, `max_features` and `time_offset`, and all need the same clock. They need not take their images at
  the same instant.
- They count alike, so one that measures badly pulls the others: a camera whose depth was 5 % long made a pair of them
  worse than the good one alone. One that measures much shorter than the others (beside a glass wall, 20 % or more) is
  found out and mostly left aside while that lasts. Try each on its own first, and calibrate or leave out the one whose path comes out
  longer or shorter than the others'.
- If the main camera goes silent, the others carry on, and the log says so. It has to speak once for the run to start.
- Each camera costs the time of finding its keypoints and of looking for the map's landmarks in them, both in a thread
  of its own (one after the other with `runtime.threads: 1`; the map is the same).
- Only with `features: orb`. Two cameras with one depth topic are an error.

## `sensors.lidar`

A 3D LiDAR, or the 2D laser scanner of a ground robot.

| Option | Required | Values | Default | What it does |
| --- | --- | --- | --- | --- |
| `enabled` | no | `true`, `false` | `true` with the section | Uses the LiDAR |
| `topic` | no | a topic | `/points` | `sensor_msgs/PointCloud2` with `type: 3d`, `sensor_msgs/LaserScan` with `type: 2d` |
| `type` | no | `3d`, `2d` | `3d` | `2d` is a planar scanner mounted level. It needs `robot.platform: ground` |
| `min_range` | no | m, 0 or more and less than `max_range` | `0.5` | Nearer points are not used. Make it reach past the robot's own body |
| `max_range` | no | m, more than `min_range` | `50.0` | Farther points are not used |
| `deskew` | no | `auto`, `true`, `false` | `auto` | Corrects the robot's motion during each sweep. `auto` and `true` do it when the points carry their time; `false` never does |
| `max_tilt_deg` | no | `auto`, or degrees more than 0 and at most 90 | `auto` | How far the LiDAR's roll and pitch may be from the IMU's gravity. `auto`: 1 degree, and 4 on an aerial platform |
| `keyframe_voxel` | no | `auto`, or m from 0.02 to 1 | `auto` | The cell each keyframe's cloud is kept at: how dense the map is. `auto`: 0.3 m, and 0.05 m with a 2D scanner |
| `drop_moving` | no | `true`, `false` | `false` | Leaves out of the odometry what goes along with the robot: the traffic around a car, a group walking beside it. 3D LiDAR only |
| `extra_topics` | no | a list of topics | `[]` | More 3D LiDARs, joined to this one |
| `time_offset` | no | s, from -1 to 1 | `0.0` | Corrects the LiDAR's clock: see [clocks](#clocks-time_offset) |

**A 2D scanner** measures the motion in its plane (x, y and heading) and nothing else. Alone, it maps one slice of the
building at its own height; with a camera the map is 3D, from the camera's depth. It sees one level, so
`multifloor.mode: planar` suits it. With `mode: floors` only a barometer can tell it that the floor changed or,
in an elevator, an IMU with `floor_changes: true`.

**A denser map.** A smaller `keyframe_voxel` keeps more detail: 0.1 m takes about twice the memory of 0.3 m. The tracking
does not need it. The floors' clouds are saved at `output.voxel_size`, so making it smaller than that adds nothing to
them.

**People and traffic** (`drop_moving`). A group that walks with the robot, or the cars around it on a motorway, stand still
as the LiDAR sees them, and hold its odometry back where there is little else around. Turn it on to map with many people
alongside, or in traffic. It takes more time on every scan (with a 64-line LiDAR indoors the odometry's time doubles, or
more), so it is off by default. What moves otherwise, as people who cross, does not need it. The keyframes' clouds, and so
the map, keep every point.

**Deskew.** The time of each point is read as its driver writes it (seconds, microseconds or nanoseconds), and the node
says at the first scan what it found. If the times make no sense, it does not deskew.

**Several LiDARs** (`extra_topics`):

- Each one is placed by the TF of its clouds' `frame_id`, and its points join the sweeps of the main LiDAR, `topic`.
- They share the main one's ranges, each measured from its own origin, and its `time_offset`.
- If the main LiDAR goes silent, the others carry on, and the log says so. It has to speak once for the run to start.
- Only with `type: 3d`. A topic listed twice, or the main one's, is an error.

## `sensors.imu`

It gives the vertical, and measures the elevator rides that a camera or a LiDAR cannot see.

| Option | Required | Values | Default | What it does |
| --- | --- | --- | --- | --- |
| `enabled` | no | `true`, `false` | `true` with the section | Uses the IMU |
| `topic` | no | a topic | `/imu` | `sensor_msgs/Imu`, with the accelerometer and the gyroscope |
| `backup_topic` | no | a topic, or empty | `""` | A second IMU, for when the main one fails |
| `floor_changes` | no | `true`, `false` | `true` | Measures elevator rides with it. `false` uses the IMU for the vertical only |
| `accel_bias` | no | `auto`, `false`, or `[x, y, z]` in m/s², at most 2 each | `auto` | The accelerometer's offset, taken out of every sample |
| `gravity_priors` | no | `auto`, `true`, `false` | `auto` | Holds the map's roll and pitch to the IMU's gravity. `auto`: yes, except on an aerial platform |
| `gyro_deskew` | no | `auto`, `true`, `false` | `auto` | Corrects the turns during a LiDAR sweep with the gyroscope. `auto`: only on an aerial platform |
| `noise` | no | a section | | The IMU's noise, [below](#sensorsimunoise) |
| `time_offset` | no | s, from -1 to 1 | `0.0` | Corrects the IMU's clock: see [clocks](#clocks-time_offset) |

**Its mounting.** The IMU may be mounted in any position. If its TF or the signs of its driver are wrong, the right ones
are learned from the motion, and the log says so. It has to be fixed to the robot: the mounting of every sensor is read
once, at the start, and the node warns if one moves afterwards.

**Elevators.** On a ground robot a ride is measured only while the wheels stand still, so vibration while driving does no
harm.

**The accelerometer's offset** (`accel_bias`). A cheap accelerometer can be off by some tenths of a m/s². The vertical is
then tilted by a degree or two, and every metre driven seems to climb a few centimetres: false ramps, and floors that are
not there.

- `auto`: with a LiDAR or a depth camera, the node measures the offset against the floor it sees, which takes about a
  minute with the robot turning. It applies it from then on, levels with it what was mapped before, and writes in the log
  the list to put here for the next run.
- `[x, y, z]`: the offset you know, in the IMU's own axes. It is used from the start.
- `false`: the node measures it and says it, but does not apply it.

Over 3 degrees of tilt it is not an offset. If the gyroscope is tilted as much, seen at the turns, the IMU's TF is wrong.
With `auto` the node corrects it at the first corner, levels with it what was mapped before, and writes in the log the
angles to put in the TF. If the gyroscope is not, the node says so and applies nothing.

**On a drone** `auto` leaves `gravity_priors` off and lets the LiDAR tilt up to 4 degrees, because in the air the
accelerometer's offset can seldom be measured. If your drone's IMU is calibrated, `gravity_priors: true` and
`max_tilt_deg: 1` are more precise.

**`gyro_deskew`** suits a sensor whose turns change within one sweep, as on a drone. Each scan then waits for the IMU to
cover it: the pose comes one sweep later.

**A second IMU** (`backup_topic`):

- It takes over while the main IMU is silent, repeats the same sample or is saturated, and gives way once the main one
  has been well for a second. The log says both.
- It is placed by the TF of its messages' `frame_id`, and shares the main one's `time_offset` and `noise`.
- The main one has to speak once for the run to start.
- Under 50 Hz it may miss or mismeasure an elevator ride, and the node warns. A barometer covers that.

### `sensors.imu.noise`

How noisy the IMU is. **It changes nothing today**: the noise that counts, with the vibration of the robot, is measured
while the map is made. You can leave the section out. [`strataslam imu-noise`](imu-noise.md) measures yours. Each one has
to be more than 0.

| Option | Required | Values | Default | What it does |
| --- | --- | --- | --- | --- |
| `accel_noise_density` | no | m/s²/√Hz | `0.002` | The accelerometer's white noise |
| `gyro_noise_density` | no | rad/s/√Hz | `0.00017` | The gyroscope's white noise |
| `accel_random_walk` | no | m/s³/√Hz | `0.003` | How fast the accelerometer's offset wanders |
| `gyro_random_walk` | no | rad/s²/√Hz | `0.00002` | How fast the gyroscope's offset wanders |

## `sensors.barometer`

It measures the height of elevator rides and of the floors.

| Option | Required | Values | Default | What it does |
| --- | --- | --- | --- | --- |
| `enabled` | no | `true`, `false` | `true` with the section | Uses the barometer |
| `topic` | no | a topic | `/pressure` | `sensor_msgs/FluidPressure` |
| `reference_topic` | no | a topic, or empty | `""` | A second barometer that stays still in the building: it cancels the changes of the weather |
| `temperature_k` | no | K, more than 0 | `288.15` | The air's temperature, to turn pressure into height. 10 K off is 3.5 % of the height |
| `settle_time_s` | no | s, more than 0 | `2.0` | The filter: how long the height takes to settle after a change. More is smoother and slower |
| `max_vertical_speed` | no | m/s, 0 or more | `5.0` | A height that changes faster is not believed. `0` turns this check off |
| `jump_margin_m` | no | m, more than 0 | `0.6` | The noise allowed on top of that speed. Raise it with a noisy sensor |
| `step_confirm_s` | no | s, more than 0 | `0.5` | A jump that lasts this long is a change of the air's pressure (a door, the ventilation), not of height |
| `time_offset` | no | s, from -1 to 1 | `0.0` | Corrects the barometer's clock: see [clocks](#clocks-time_offset) |

Inside a building the ventilation and the warm air also change the pressure from one storey to another, and a ride can
read some tenths of a metre long or short. A second barometer does not cancel that. If you know the real height between
floors, give it as [`multifloor.floor_height_prior`](#multifloor), and to `strataslam fuse` as `--floor-height-prior`.

## `sensors.external_odometry`

The odometry the robot already has, usually its wheels'. It is not the odometry of the map: it helps the camera or the
LiDAR by predicting where the robot is, carries it where they see nothing to hold on to, and rules out impossible
motions.

| Option | Required | Values | Default | What it does |
| --- | --- | --- | --- | --- |
| `enabled` | no | `true`, `false` | `true` with the section | Reads this odometry |
| `topic` | **this or `frame`** | a topic | `""` | `nav_msgs/Odometry` |
| `frame` | **this or `topic`** | a TF frame | `""` | Reads the TF from this frame to `robot.base_frame` instead, usually `odom` |
| `prior` | no | `auto`, `true`, `false` | `auto` | Who uses it. `auto`: the camera's tracking only. `true`: the LiDAR's too. `false`: nobody |
| `time_offset` | no | s, from -1 to 1 | `0.0` | Corrects this odometry's clock: see [clocks](#clocks-time_offset) |

- Give `topic` or `frame`: both, or neither, is an error.
- The TF of `frame` may move a frame above the base, such as `odom -> base_footprint`, if TF joins that one to
  `base_frame`.
- **With a LiDAR write `prior: true`**, or it is not used, and the profile's check warns. It helps in elevators, in long
  corridors and in fast turns.
- **On a robot that walks** also write `prior: true`. On stairs the map's height is then this odometry's: the legs measure
  it better than the scans. Everywhere else it stays the LiDAR's.

## `sensors.gnss`

A GPS receiver. Outdoors it corrects the map's drift, as far as the receiver says its fixes are good, and it says where
on the Earth the map is when it is saved ([how to use it](../tutorials/gnss.md)).

| Option | Required | Values | Default | What it does |
| --- | --- | --- | --- | --- |
| `enabled` | no | `true`, `false` | `true` with the section | Uses the receiver |
| `correct_map` | no | `true`, `false` | `true` | Corrects the map's drift with the fixes. `false`: they only say where the map is on the Earth |
| `topic` | no | a topic | `/gps/fix` | `sensor_msgs/NavSatFix`. Its `header.frame_id` is the antenna's frame, placed by its TF |
| `time_offset` | no | s, from -1 to 1 | `0.0` | Corrects the receiver's clock: see [clocks](#clocks-time_offset) |

### Clocks: `time_offset`

Every sensor has it. It is added to the time of the sensor's messages, to put it on the same clock as the others: a
LiDAR stamped 50 ms late takes `time_offset: -0.05`. More than one second is an error, as that is a wrong clock and not
an offset.

## `fusion`

Which sensor does what, and the colours.

| Option | Required | Values | Default | What it does |
| --- | --- | --- | --- | --- |
| `odometry_from` | no | `auto`, `camera`, `lidar` | `auto` | Which sensor follows the motion. `auto`: the LiDAR if there is one, or else the camera |
| `loop_closure_from` | no | `auto`, `camera`, `lidar`, `both` | `auto` | Which sensor recognises places already seen. `auto`: with one sensor, that one; with both, the camera, checked by the LiDAR |
| `vocabulary` | no | `default`, a path, or empty | `""` | What the camera needs to recognise places. **Without it the camera closes no loops** |
| `colorize_cloud` | no | `true`, `false` | `true` | Gives the map the camera's colours. Without a camera it does nothing |
| `colorize_views` | no | a whole number, from 0 to 32 | `8` | When the map is saved, how many images around are tried for a LiDAR point its own image did not see. `0`: none |
| `colorize_image_scale` | no | `1`, `0.5`, `0.333`, `0.25` | `1.0` | The size at which those images are kept in memory. `0.5` takes a quarter of it |
| `colorize_memory_mb` | no | MB, 1 or more | `1024` | The most memory for them. Over it, repeated images go first and then the oldest |

- A sensor named here has to be on: `odometry_from: camera` without a camera is an error. So is `external`: the
  robot's own odometry only helps (`sensors.external_odometry`).
- **`loop_closure_from: both`** suits a robot with a camera and a 360-degree LiDAR. The camera recognises a place only
  when it looks the same way; the LiDAR also does when the robot comes back facing the other way.
- **`vocabulary: default`** is the one that comes with StrataSLAM, made from images of offices. For another kind of place
  you can [train your own](vocabulary.md) and give its path, relative to the profile's folder or absolute.
  `vocabulary:=` at launch replaces it.
- The colours never change the shape of the map. Points that no image saw stay grey.

## `multifloor`

How the floors of the building are told apart.

| Option | Required | Values | Default | What it does |
| --- | --- | --- | --- | --- |
| `mode` | no | `floors`, `single`, `planar` | `floors` | One map per floor, or one map for all: see below |
| `floor_height_prior` | no | m, more than 0, or `null` | `3.0` | The height from one floor to the next. **Write `null` if you do not know it**: left out, it is 3 m |
| `min_vertical_change` | no | m, more than 0 | `1.5` | Without `floor_height_prior`, the climb that is another floor at once. A part of the building 1 m or more up or down is one too, once the robot has gone on along it for 20 s and 10 m |
| `split_on_tracking_loss` | no | `true`, `false` | `true` | When the tracking is lost, starts again in a new session, joined to the map when it recognises the place. `false`: waits to recover where it was lost |
| `tracking_loss_timeout` | no | s, more than 0 | `2.0` | How long it has to be lost for that |
| `enabled` | no | `true`, `false` | `true` | The old way to write `mode`: `false` is `mode: single`. Use `mode` |

**The three modes:**

- `floors`: a map for each floor, stacked into the building by [`strataslam fuse`](fusion.md). For any building with more
  than one floor.
- `single`: one 3D map that keeps the heights and never looks for another floor. For a level with slopes, or outdoors.
- `planar`: one map on a flat floor, whose height never changes, so its drift does not reach the map. For a warehouse or
  an office on one level. Only with `robot.platform: ground`. A real ramp would come out flat: use `single` there.

**The height between floors** (`floor_height_prior`) is used while mapping: to place floors whose height nothing
measured, to correct the climb of a LiDAR in a stairwell, and to tell whether the robot is back on a floor it knows. A
measured height less than a tenth off it is replaced by it: with 3 m, floors measured 3.2 m apart come out about 3 m
apart. One farther off stays as measured. Give the real one, or `null`. `strataslam fuse` and `fuse_on_save` do not read
it: to hold the fused building to it, run `strataslam fuse <map> --floor-height-prior 3.9`.

With `null`:

- a floor is taken for one already known when their heights are within 0.6 m (0.4 times `min_vertical_change`), or
  farther if the place itself is recognised;
- the landing half-way up the stairs could pass for a floor: it becomes one only if the robot goes 10 m along it, or goes
  back down from it.

## `output`

What is saved, where, and what the node publishes.

| Option | Required | Values | Default | What it does |
| --- | --- | --- | --- | --- |
| `map_dir` | no | a folder | `~/strataslam_maps/{date}_{time}` | Where the map is saved. `{date}` and `{time}` become the date and the time. Without them each run replaces the map before |
| `voxel_size` | no | m, from 0.005 to 1 | `0.05` | The cell of the saved clouds. Smaller has more detail and takes more disk |
| `keyframe_translation` | no | m, more than 0 | `0.25` | A keyframe is kept every so many metres |
| `keyframe_rotation_deg` | no | degrees, more than 0 and at most 180 | `10.0` | And every so many degrees of turn. Smaller values keep more keyframes: more memory and more time |
| `publish_tf` | no | `true`, `false` | `true` | Publishes `map -> floor_<k> -> odom`. `false` when another node, such as AMCL, owns `map -> odom` |
| `fuse_on_save` | no | `true`, `false` | `false` | Aligns the floors into one building each time the map is saved, as `strataslam fuse` does |
| `grid` | no | `true`, `false` | `true` | Saves each floor's occupancy grid, for Nav2 |
| `traversability` | no | a section | | Your robot's costmap, [below](#outputtraversability) |
| `autosave_period_s` | no | s: 0, or from 10 to 86400 | `300` | In a live run, saves the map every so often, in case it is cut short: the map alone, without grids, costmaps or the fusion. `0`: never |
| `load_map` | no | a map's folder, or empty | `""` | [Continues a saved map](saved-maps.md#continuing-a-saved-map). It needs the LiDAR's odometry |
| `localization_only` | no | `true`, `false` | `false` | With `load_map`, only [finds the robot on the map](saved-maps.md#localizing-on-a-saved-map): the map does not change and nothing is saved |
| `start_floor` | no | `-1`, or a floor's number | `-1` | With `load_map`, the floor the run starts on. `-1`: it finds out |

`localization_only: true` and a `start_floor` are errors without `load_map`.

### `output.traversability`

With your robot's limits, each saved map has a costmap per floor for Nav2 ([what it is](traversability.md)). The limits
have to be your robot's, so it is off until you turn it on.

| Option | Required | Values | Default | What it does |
| --- | --- | --- | --- | --- |
| `enabled` | no | `true`, `false` | `false` | Makes the costmaps when the map is saved. Here the section alone does not turn it on |
| `max_step` | no | m, more than 0 | `0.08` | The highest step the robot climbs |
| `max_slope_deg` | no | degrees, between 0 and 90 | `15` | The steepest slope it climbs |
| `max_roughness` | no | m, more than 0 | `0.05` | The roughest ground it crosses |
| `height` | no | m, more than 0 | `0.5` | The free height it needs to pass under something |
| `width` | no | m, more than 0 | `0.6` | Its own width: the ground it drove over is free, though the LiDAR does not see right under the robot |

It needs `output.grid` to know which cells are free: with `grid: false` fewer are.

## `runtime`

| Option | Required | Values | Default | What it does |
| --- | --- | --- | --- | --- |
| `seed` | no | a whole number, 0 or more | `42` | The seed of the random parts. The same data and seed give the same map from a rosbag |
| `threads` | no | a whole number, 0 or more | `0` | How many threads the LiDAR's registration uses, and at most how many the search in several cameras does. `0`: half of the machine's. From a rosbag the map is the same with any number |

## Old profiles: options that were removed

Only for profiles written for an old version. `sensors.camera.preset` and `sensors.imu.noise_preset` filled in the values
of a known camera or IMU by its name. They were removed so that a profile shows every value it uses: StrataSLAM stops
with an error that says what to write instead. The values of the cameras that have been tested are in
[Write a profile](profiles.md#cameras-that-have-been-tested).

A profile that starts with `easyslam:`, the project's old name, still works, with a warning.
