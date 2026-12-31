# Navigate with the map

Nav2 plans on one flat grid. A building is several, so StrataSLAM gives each floor its own, in the floor's own frame,
and says at every moment which floor the robot is on. This page uses the map of
[the elevator tutorial](real-building.md).

## A grid per floor

The map already has each floor's occupancy grid as `map_server` loads it:

```bash
ros2 run nav2_map_server map_server --ros-args \
    -p yaml_filename:=$HOME/strataslam_maps/summit/floor_000/occupancy.yaml -p frame_id:=floor_0
# in another terminal: it waits to be activated
ros2 run nav2_util lifecycle_bringup map_server
```

It counts as an obstacle what lies between 5 cm and 2 m above the robot's base (between 20 cm and 2 m above the ground, if
the base is 30 cm or more above it). For another band or cell size:
`strataslam export ~/strataslam_maps/summit --format grid --max-height 1.2 --resolution 0.1`.

## A costmap for your robot

An occupancy grid does not know that a 6 cm kerb stops one robot and not another. `traversability` measures the ground
and applies your robot's limits:

```bash
strataslam traversability ~/strataslam_maps/summit --max-step 0.05 --max-slope 10 --height 0.8 --width 0.6
```

![Floor 1 of the building twice: its occupancy grid, where the round opening of the hall is free, and the robot's costmap, where it is an obstacle](../media/tutorial_grids.png)

*Floor 1 of the tutorial's map. The hall has a round opening down to the floor below: nothing stands there, so the
occupancy grid calls it free, and the costmap does not let the robot in. White: free; dark: not to be crossed; grey:
not known.*

Each floor gets `traversability/floor_<k>/costmap.yaml` for `map_server`, and the layers it came from (step, slope,
roughness, clearance, openings) as TIFF images. For a second robot add `--reuse`: only the limits are applied again.
The ground the robot drove over is free, also where its LiDAR, which cannot see its own feet, never looked: that is what
`--width`, the width of the robot that made the map, is for.
`traversability/transitions.yaml` has the rise, run and slope of the stairs and ramps.

To have it with every map, give the limits in the profile (`output.traversability`): see
[Traversability](../user/traversability.md).

## The frames

`map -> floor_<k> -> odom -> base_link` ([REP-105](https://www.ros.org/reps/rep-0105.html)):

- `floor_<k>` is the frame of floor k's grid and cloud: the `global_frame` of Nav2's global costmap and of
  `bt_navigator` while the robot is on that floor.
- `map` is the building. Use it for what spans floors.
- `odom` never jumps: keep it for the local costmap.

## Changing floor

`/strataslam/floor_state` has the floor, whether the robot is in transit and whether it is localized. When the floor
changes and `localized` is true:

1. deactivate and clean up `map_server`, `planner_server` and `bt_navigator`;
2. give `map_server` the new floor's `yaml_filename` and `frame_id`, and set the new `floor_<k>` as the `global_frame` of
   `global_costmap` and `bt_navigator`;
3. configure and activate them, and go on to the goal.

The cycle is needed because Nav2 reads these frames only when a node is configured. The local costmap, in `odom`, and
the controller are not touched.

Which elevator, stairs or ramp joins two floors, and where it is on each floor's 2D map, is in the map's `transitions.yaml`
(`at_from`, `at_to`): the goal of the first half of the trip and the start of the second.
To have the whole building in one map, with its floors linked, [turn it into a NavMap](navmap.md).

StrataSLAM does not call the elevator nor choose the route between floors: that is the navigation's.
