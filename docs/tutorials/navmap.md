# Turn the map into a NavMap

[NavMap](https://github.com/EasyNavigation/NavMap) keeps a building as **one mesh of triangles** instead of a grid per
floor. Each triangle is a **NavCel**, and carries whatever you want to know of that piece of ground. All the floors are
in the same map, and the elevators, stairs and ramps are links between them, so a planner can look for a route that
changes floor.

[![The three floors of the building as one mesh, a colour each, joined by the elevator's links](../media/maps_3d/navmap.jpg)](../media/maps_3d/index.html?map=navmap){ .strata-3d }

*The building of [the elevator tutorial](real-building.md) as a NavMap: 110,519 NavCels in 2.6 MB, its floors drawn apart. In
yellow, the elevator. Open it to colour the ground by the cost, the clearance or the distance to where the robot drove.*

## 1. Install the converter

`strataslam_to_navmap` is part of NavMap, in its `navmap_tools` package, and reads the folder of a StrataSLAM map.
StrataSLAM does not need NavMap, nor the other way round.

!!! note
    The converter is still in review, in [NavMap's pull request 49](https://github.com/EasyNavigation/NavMap/pull/49).
    Until it is merged, clone its branch, as below.

```bash
source /opt/ros/jazzy/setup.bash
mkdir -p ~/navmap_ws/src && cd ~/navmap_ws/src
git clone -b strataslam-importer https://github.com/EasyNavigation/NavMap.git
cd ~/navmap_ws && rosdep install --from-paths src --ignore-src -y
colcon build --packages-up-to navmap_tools navmap_rviz_plugin --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

## 2. Prepare the map

The converter takes the shape of the ground, and most of what it writes in each NavCel, from the map's traversability:

```bash
strataslam fuse ~/strataslam_maps/summit
strataslam traversability ~/strataslam_maps/summit --max-step 0.05 --max-slope 10 --height 0.8 --width 0.6
```

Skip each one if your profile already does it at every save (`fuse_on_save`, `output.traversability`). Without
traversability it still works, but with fewer layers and with the ramps cut.

## 3. Convert

```bash
ros2 run navmap_tools strataslam_to_navmap --map ~/strataslam_maps/summit --output ~/summit.navmap
```

```text
summit.navmap: 70102 vertices, 110519 NavCels at 0.2 m from 1163867 ground points, 4 transition link(s)
  floor 0: 48064 NavCels
  floor 1: 31617 NavCels
  floor 2: 29853 NavCels
  layers: strataslam_floor strataslam_clearance strataslam_driven strataslam_ground_height ...
```

It takes about 20 seconds. The options you may want:

| Option | Default | What it does |
| --- | --- | --- |
| `--resolution` | 0.2 m | The smallest NavCel. Smaller is finer and heavier |
| `--floors 0,2` | all | Only those floors |
| `--band` | 0.3 m | Points this near the ground are ground |
| `--transition-radius` | 1 m | How far around an elevator's or a stairs' ends the NavCels are marked |
| `--odometry` | off | Places the floors where the odometry left them, not where `fuse` put them |
| `--frame-id` | `map` | The frame of the NavMap |

`--help` lists the rest, which shape the mesh (slope, holes, isolated pieces).

If the map is [placed on the Earth](gnss.md), `summit.georef.yaml` is written beside the NavMap: the latitude, longitude
and heading of the origin of `map`, which the `.navmap` file has no place for.

## What each NavCel has

![The triangles around the elevator of floor 0, seen from above: the ground a robot can cross in light blue, what it cannot in dark blue](../media/docs_navmap_mesh.png)

*The NavCels around the elevator of floor 0, from above: 22 by 11 m. Each one is half of a 20 cm square, the default; `--resolution`
changes it.*

A NavCel is a triangle: three vertices in the frame `map`, its normal, its area and its three neighbours. On top of that
it has one value in each **layer**:

| Layer | What it says of that piece of ground | Values |
| --- | --- | --- |
| `strataslam_floor` | which floor it belongs to | the floor's number **plus one**; 0, none |
| `strataslam_cost` | whether *your* robot can cross it, by the limits given to `traversability` | Nav2's: 0 free, 254 lethal, 255 unknown |
| `strataslam_occupancy` | whether something stands there, from the occupancy grid | the same |
| `strataslam_ground_height` | the height of the ground, in its floor's frame | m |
| `strataslam_step` | the largest jump to a neighbouring cell | m |
| `strataslam_slope` | the tilt of the ground | degrees |
| `strataslam_roughness` | how uneven the ground is | m |
| `strataslam_clearance` | the free height above it, up to the first thing | m |
| `strataslam_no_ground` | an opening seen down into: a stairwell, an atrium | 0 or 1 |
| `strataslam_driven` | how far it is from where the robot went | m |
| `strataslam_transient` | how often it was empty, where something was seen at times: near 1, a person who walked by; 0.35, there two times in three; 0, always the same, free or occupied | 0 to 1 |
| `strataslam_observed_free` | free space: the sensor saw past it, so nothing stands there. It says nothing of the ground | 0 or 1 |
| `strataslam_gnss_error` | how far off the GPS receiver is there, in a map [made with one](gnss.md) | m; infinite without signal |
| `strataslam_gnss_trust` | the probability of the receiver being less than 2 m off there | 0 to 1 |
| `strataslam_transition` | an elevator, a stairs or a ramp starts or ends here | 0 none, 1 stairs, 2 ramp, 3 elevator, 4 flight, 5 unknown |

Where StrataSLAM did not measure something, the layers in metres and degrees hold `NaN`. NavMap adds two layers of its own
making, `elevation` (the height in `map`) and `support` (how much data the triangle comes from).

![Four plans of floor 2, one per layer: the cost, the clearance, the distance to where the robot drove and the place of the elevator](../media/docs_navmap_layers.png)

*Four layers of floor 2. Grey: not measured.*

Two things a value per NavCel cannot say are kept apart:

- **The links**: each elevator ride, stairs or ramp of the map joins the NavCel where it leaves with the one where it
  arrives, and says which kind it is. Here there are four, one per ride.
- **What the robot can do**: only `strataslam_cost` depends on the robot. For another robot, repeat steps 2 (with its limits) and 3.

## 4. See it

```bash
ros2 run navmap_tools navmap_publisher --input ~/summit.navmap
rviz2          # Add > By topic > /navmap > NavMap, with map as the fixed frame
```

The display's layer selector colours the mesh by any of them, and *Draw Edges* shows the triangles.

## 5. Use it in your program

```cpp
#include "navmap_ros/navmap_io.hpp"

navmap::NavMap map;
navmap_ros::io::load_from_file("summit.navmap", map);

for (std::size_t c = 0; c < map.navcels.size(); ++c) {
  const double cost = map.layer_get<double>("strataslam_cost", c);
  const double height = map.layer_get<double>("strataslam_clearance", c);   // NaN: not measured
}
for (const auto & link : map.links()) {
  // link.from and link.to are NavCels; link.type is RAMP, STAIRS, ELEVATOR or GENERIC
}
```

## NavMap or the grids?

| | [The grids](navigate.md) | NavMap |
| --- | --- | --- |
| For | Nav2, as it is | planners that read NavMap, such as EasyNav's |
| The building | a grid per floor, changed when the floor changes | one map with every floor |
| Ramps | flat, with their slope as a cost | with their real shape |
| A route across floors | yours to split | over the links |
