# Traversability: where can your robot go?

An occupancy grid says where the walls are. It does not know that a 6 cm kerb stops one robot and not another, that the
floor ends at a stairwell, or that a robot 1.2 m high does not fit under a table. For each floor of a map StrataSLAM
measures what the ground is like, which is the same for any robot, and from it makes the costmap of yours for Nav2.

![Four plans of the same hall: the steps of the ground, the clearance above it, the openings seen down into (a round atrium) and the costmap, with the atrium and the walls lethal and the robot's route in orange](../media/traversability.png)

*A real floor, from a ground robot's LiDAR: the round atrium has no obstacle at the robot's height, and is lethal.*

## With every map

Say in the profile what your robot can do, and each map is saved with it:

```yaml
output:
  traversability:
    enabled: true
    max_step: 0.08       # m, the highest step it climbs
    max_slope_deg: 15    # the steepest slope
    max_roughness: 0.05  # m, the roughest ground it crosses
    height: 0.5          # m, the clearance it needs (0.4 at least: less counts as 0.4)
    width: 0.6           # m, its own: the ground it drove over is free
```

It is made when the run ends and at each `~/save_map`, after the map and its occupancy grids (a building of three floors
100 m long takes 4 s and 1 GB of memory), in a process of its own: should it fail, the node says so and the map is saved
all the same. After Ctrl+C, wait for the launch to end by itself: the grids and this are the last things it writes. It is
off by default, because the limits have to be your robot's. The autosaves do not have it (ADR-0219).

![The costmap of the ground around a building, twice: with only what the sensor saw, the robot's route is a grey, unknown band; with where the robot stood, the route is free](../media/costmap_driven.png)

*A LiDAR does not see the ground beside its own robot. Left, without the robot's width the route it drove would be
unknown in places; right, as the costmap is made, it is free.*

## Of a map you already have, or for another robot

```bash
strataslam traversability <map_dir> --max-step 0.08 --max-slope 15 --height 0.5
# Another robot, from the layers already there:
strataslam traversability <map_dir> --reuse --max-step 0.03 --height 1.2
```

`--max-roughness` is there too. `--width` is that of the robot that made the map (0.6 m by default), as the ground it
drove over is free. `--resolution` sets the cell (0.1 m by default) and `--floors 0,2` does only those floors. The
openings are lethal unless `--allow-no-ground`, for a robot that flies.

## What you get

In `<map_dir>/traversability/floor_<k>/`, in the frame of that floor:

- `costmap.pgm` and `costmap.yaml`, for Nav2's `map_server`: lethal where a limit is passed, free where the ground was
  seen, the sensor's rays crossed the cell or the robot stood on it, unknown elsewhere.
- One float32 TIFF a layer, with `layers.yaml` (origin, resolution, units):

| Layer | What it says of a cell |
|---|---|
| `ground_height` | the height of the ground (m) |
| `step` | the largest jump to a neighbouring cell: a kerb, a stair's edge (m) |
| `slope` | the tilt of the ground around it (deg) |
| `roughness` | how much the ground departs from a plane over 0.5 m (m) |
| `clearance` | from the ground up to the lowest thing above it (m) |
| `no_ground` | an opening seen down into: a stairwell, an atrium, a stair going down |
| `driven` | how far it is from where the robot went (m) |
| `transient` | how often it was empty, where something was seen at times: near 1, a person who walked by; 0.35, there two times in three; 0, always the same, free or occupied |
| `observed_free` | free space: the sensor saw past it, so nothing stands there. It says nothing of the ground |
| `gnss_error` | with a GPS receiver: how far off it is there (m; infinite without signal) |
| `gnss_trust` | with a GPS receiver: the probability of it being less than 2 m off (0 to 1) |

The last two are only in a map made with a receiver ([GNSS](../tutorials/gnss.md)), and only within 5 m of the route:
farther is unknown, not bad. `gnss_route.csv` has the same along the route. `--gnss-within 5` asks for another error than
2 m.

`traversability/transitions.yaml` gives the rise, the run and the mean and steepest slope of each stairs and ramp.

To use the costmap while the robot changes floor, see [Navigate with the map](../tutorials/navigate.md). The files are
described in the [map format](../data_format.md).

## Good to know

- The passes over a place may disagree in height by some centimetres, in a map: the ground is measured with them brought
  to their mean, and as seen from near, so that what the robot drove over is not rough ground.
- The openings and the free cells come from the points' `keyframe` and `range` and from the occupancy grids: a map of
  1.0.0 or later, with `output.grid` on (it is by default). On an older map the openings are where the points below the
  floor are, which marks the floor around them too.
- A high `transient` is not always something that moved: the edges of walls and furniture have it too, as the rays
  sometimes touch them and sometimes pass beside them.
- Stairs up beside the route are told tread by tread: lethal for a robot on wheels, and for a robot that climbs them as
  its `max_step`, `max_slope_deg` and `max_roughness` say. Stairs down are openings.
- Ramps down that the robot passed by without driving them are followed from the ground it saw, if they are gentle (12
  degrees at most) and larger than some 10 m². Smaller or steeper ones, and ramps that go up, stay lethal: drive them
  while you map if your robot has to use them. Of a ramp seen only from farther than 15 m its steps and slope are not
  told, and a drop of less than some 0.6 m where its ground was not seen may be missed: drive it before you trust it.
- Saving the map again in its directory removes `traversability/`, which would be of another map; with the option on it
  is made again.
