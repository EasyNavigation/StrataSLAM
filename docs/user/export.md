# Take the map out: `strataslam export`

The map's own files are already PCD and PGM, and you can open them as they are. `export` makes copies ready to share:
all the clouds in one folder, in another format, or grids with another height band.

```bash
# the clouds, as PCD
strataslam export <map_dir>
# as PLY
strataslam export <map_dir> --format ply
# an occupancy grid per floor, for Nav2
strataslam export <map_dir> --format grid
```

Everything goes to `<map_dir>/export/`:

| File | What it is |
| --- | --- |
| `floor_000.pcd`, `floor_001.pcd`... | each floor, in its own frame |
| `global_cloud.pcd` | the building, with its floors where `fuse` put them (without `fuse`, where the odometry left them) |
| `floor_000.pgm`, `.yaml`... | with `--format grid`, each floor's grid |

![An occupancy grid of a floor and, below, the costmap of a robot](../media/tutorial_grids.png)

*Above, an occupancy grid. Below, the costmap [`traversability`](traversability.md) makes from the same floor.*

## Options of the grid

| Option | Default | What it does |
| --- | --- | --- |
| `--resolution` | `0.05` | The side of a cell, in metres |
| `--min-height` | `0.05` | What lies lower than this above the robot's base is not an obstacle |
| `--max-height` | `2.0` | Nor what lies higher. Set it to your robot's height |

Where the base stands well above the ground (a sensor carried in the hand, a drone), the defaults are 0.2 and 2.0 m above
the ground instead. A height that you give is always from the base. The `heights` in the `.yaml` are the ones used, from the
base.

A building of three floors 100 m long takes some minutes. If the defaults suit you, there is no need to wait: each map is
saved with that grid, `floor_<k>/occupancy.pgm`.

## Open the results

- **Clouds:** CloudCompare, MeshLab, `pcl_viewer`, or `open3d.io.read_point_cloud` in Python.
- **Grids:** `ros2 run nav2_map_server map_server --ros-args -p yaml_filename:=<file>.yaml` and, in
  another terminal, `ros2 run nav2_util lifecycle_bringup map_server`. Or any image
  viewer.

## How the grid is made

A cell is occupied where the keyframes' points (and, with a planar scanner and a camera, their depth clouds) lie between
the two heights, free where the rays from the sensor to the points cross it, and unknown where nothing was seen.

The band is counted in layers of 0.1 m, and a ray clears, at each step, only the layer it is at: the scan that passes under
a table does not erase the table top the camera saw. In each layer a cell is as dark as the fraction of its observations
that hit it, so a person who walked by leaves it free; the cell is the darkest of its layers.

A map written before `cloud_frame` (ADR-0062) keeps its clouds in a sensor frame whose pose it does not know, and is
refused (ADR-0067).
