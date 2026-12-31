# Questions and answers

## Is it for my robot?

**What is the least I need?** One of: a 3D LiDAR, an RGB-D camera, or a 2D laser scanner on a ground robot; and a YAML
[profile](user/profiles.md) with its topics and frames. No GPU.

**What should I add for buildings with several floors?** On ramps a ground robot's 3D LiDAR is usually enough. In a
stairwell the LiDAR alone can drift in height: add an IMU. In an elevator the sensor moves with the cabin and sees
nothing move, so the ride has to be measured: with an IMU, with a barometer, or best with both. Hand-held, add a
barometer: a carried rig's height drifts as fast as a gentle ramp climbs, and a 3D LiDAR tells the two apart only where
it sees walls on several sides.

**My robot has wheel odometry. Does it help?** Yes, give it as `external_odometry` with `prior: true`. It carries the
robot along corridors where the LiDAR has nothing ahead to hold on to, and past elevator doors that slide in front of
it.

**My robot walks. Which profile?** `robot.platform: ground`, as for one on wheels. Give it the robot's own odometry too, as
`external_odometry` with `prior: true`: on stairs the legs measure the height better than the scans. In our tests on public
recordings of an ANYmal, with a 3D LiDAR and an IMU, over ramps and several flights of stairs, the heights were then right to
0.1-0.3 m. A floor reached again by a way the robot had not seen can be repeated: `strataslam fuse` proposes to join the two.

**And only one floor?** It works as any 3D SLAM. Set `multifloor.mode: single` and it never looks for another.

**Two LiDARs, several cameras, or a spare IMU?** `sensors.lidar.extra_topics` merges more 3D LiDARs into the first one;
`sensors.camera.extra_cameras` adds RGB-D cameras that follow the motion together, recognize places and colour the map;
`sensors.imu.backup_topic` stands in for the IMU while it is silent, frozen or saturated. All of them have to share one
clock.

## Mapping

**My floors look the same. Will they get mixed up?** That is the case StrataSLAM is for. Each floor has its own map, and
no loop is accepted between two floors it tells apart. What can go wrong is missing the change itself, as on a ramp
gentler than 1.5 % (3 % without an IMU, or hand-held): see the [known limitations](user/troubleshooting.md), and mark the change by
hand with `~/mark_floor_change`.

**Live or from a rosbag?** Both. With `bag:=` every message is processed and none is dropped, so the map does not depend
on how fast the computer is. Record a bag of your first runs: you can map it again with another profile.

**What if the computer loses power?** A live run is saved every 5 minutes (`output.autosave_period_s`).

**Can I go on with a map another day?** Yes: `output.load_map` [continues it](user/saved-maps.md#continuing-a-saved-map).
With `output.localization_only` the robot [finds itself on it](tutorials/localize.md) and the map does not change.

**The map is wrong. Where do I start?** With `strataslam doctor`: most bad maps are a transform, a clock or a topic that
is not what the profile says. Then [troubleshooting](user/troubleshooting.md), which goes from what you see to its
cause.

## Using the map

**What do I get?** A cloud per floor and one of the building (PCD), a 2D grid per floor for Nav2, every floor change
with its kind, height and place on both plans, and the robot's trajectory. The files are described in [map
format](data_format.md).

**Does it work with Nav2?** Yes, one floor at a time: [navigate with the map](tutorials/navigate.md). It does not call
the elevator nor plan a route across floors.

**Can I place the map on the Earth?** With a GNSS receiver and some of the route outdoors:
[georeferencing](tutorials/gnss.md).

**Does it know where my robot can go?** Yes: with your robot's limits (the step it climbs, the slope, its height) each
floor gets a costmap for Nav2, made when the map is saved or later from any map. See
[Traversability](user/traversability.md).

## The project

**Which systems?** Ubuntu 24.04 with ROS 2 Jazzy and Ubuntu 26.04 with ROS 2 Lyrical. The core library also builds
without ROS.

**May I use it in a product?** Yes, it is Apache-2.0. The licences of what it depends on are in
[THIRD_PARTY.md](https://github.com/EasyNavigation/StrataSLAM/blob/main/THIRD_PARTY.md).

**How do I cite it, or contribute?** The citation is on the [home page](index.md#citing). To contribute, open a pull
request: [CONTRIBUTING.md](https://github.com/EasyNavigation/StrataSLAM/blob/main/CONTRIBUTING.md) says what it needs.
