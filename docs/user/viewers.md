# Watching a run

| Viewer | How | Shows |
| --- | --- | --- |
| [Rerun](#the-live-view-rerun) | `viewer:=true` | Everything: 3D, top view, heights, IMU, log, camera |
| [RViz2](#rviz2) | `rviz:=true` | 3D, top view, camera |
| [PlotJuggler 4](#plotjuggler) | its layout, `wait_for_viewer:=true` | Everything |

All three work live and with `bag:=`. The map is the same with or without one.

**During the run and at its end.** While the robot maps, each floor is where the odometry left it, so the floors may look
turned or moved from one another: aligning them needs the whole run. At the end of a bag the node does what
[`strataslam fuse`](fusion.md) does, and the viewers show the building with its floors aligned. In RViz2 and PlotJuggler
the map itself moves to its place; in Rerun it opens in a tab beside the live map, with `output.fuse_on_save: true`.

## The live view (Rerun)

```bash
# once (see below)
pip install --user --break-system-packages "rerun-sdk[numpy1]==0.45.0"
ros2 launch strataslam_ros strataslam.launch.py profile:=profile.yaml viewer:=true [bag:=/path/to/bag]
```

![The Rerun viewer during a run: the building in 3D, the top view, the level line, the IMU, the log and the camera](../media/rerun_live.jpg)

*During the run, on the second floor.*

![The Rerun viewer at the end of a run: the tab Fused building has the three floors aligned, and the live map is in the tab beside it](../media/rerun_fused.jpg)

*At the end, with the floors put together by `fuse`.*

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

Everything is drawn in the map frame of the node's TF: each floor where its transitions place it as the run goes,
 the robot on the optimized map through the loop closures' correction (ADR-0075); the building as fused is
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

## Other viewers: topics

The node publishes the building in standard message types, so that a viewer draws it with no code of ours, and the
package ships a configuration for RViz2 and a layout for PlotJuggler that draw all of it. Everything is in the node's
TF tree (`map -> floor_<k> -> odom -> base`) and carries the time of the data.
The clouds are published every 5 s, and every second with `viewer:=true`, `rviz:=true` or `wait_for_viewer:=true`
(the node's parameter `cloud_period_s`, which the launch file sets).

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

## RViz2

![RViz2 with StrataSLAM's configuration: the three floors of a building, each in its colour, and on the left the camera's image with its keypoints and the depth it uses](../media/rviz2.jpg)

*At the end of a bag: the floors aligned, with the view turned to see the whole building. The two panels of the camera say
"No Image" if the profile has no camera.*

With the SLAM:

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

## PlotJuggler

![PlotJuggler with StrataSLAM's layout: the building, the top view, the level line, the IMU, the log and the camera](../media/plotjuggler.jpg)

*At the end of a bag: the floors aligned, with the views turned to see the whole building.*

PlotJuggler 4 with the package's layout, in a shell with ROS 2 and StrataSLAM sourced, on the node's
`ROS_DOMAIN_ID`:

```bash
plotjuggler4 -l $(ros2 pkg prefix strataslam_ros)/share/strataslam_ros/config/strataslam.pj4.xml
# another terminal
ros2 launch strataslam_ros strataslam.launch.py profile:=... bag:=... wait_for_viewer:=true
```

Opening the layout starts its ROS 2 Topic Subscriber on the node's topics, with no dialog; `wait_for_viewer:=true`
starts the bag once a viewer listens (up to 60 s; the layout can also be opened after the launch). One tab, as the
live view: the building in 3D with its paths, transitions, the scan and the robot; a top view; the level line, each
floor in its colour and the transitions in cyan, with the barometer in magenta (only the floors found have a line);
the IMU's acceleration and angular velocity; the log; and the camera's two images (empty without a camera). Its
background is white and it draws lines one pixel wide: there the path is the band of `path_band`. Its clouds are
opaque: from above, the top view's paths are drawn above the building. PlotJuggler 4.2 shows a curve's full path in
the legend (`strataslam/imu/linear_acceleration/x`): a layout cannot rename it. The layout is written by
`strataslam_ros/scripts/make_pj4_layout.py`. 

## Foxglove

Foxglove reads
the same standard types, but it has not been tried with this package and no layout for it is shipped.

With a namespace (`namespace:=robot1`) the topics are `/robot1/strataslam/...`: the shipped configurations name
`/strataslam/...` and need the prefix.

What these viewers do not show, and `viewer:=true` does: a floor hidden or shown on its own, the building coloured by
height, and the class of a keypoint under the mouse.

With `output.publish_tf: false` the `map` frame is another node's, so nothing in `map` is published:
`/strataslam/map_cloud`, `map_cloud_camera`, `markers`, `top_view`, `robot` and `level`. The configurations of RViz2 and
PlotJuggler are then mostly empty: use `viewer:=true`. The current floor's cloud and path and the transitions still are
published, in `floor_<k>`.
