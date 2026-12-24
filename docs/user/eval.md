# Measure the error: `strataslam eval`

If you know where the robot really was (a motion capture, a total station, a simulator), `eval` says how far the map's
trajectory is from it.

```bash
strataslam eval <map_dir> --gt <folder> [--json]
```

The folder has:

| File | Needed | What it is |
| --- | --- | --- |
| `trajectory.tum` | yes | The true path: one line per instant, `time x y z qx qy qz qw`, in seconds and metres, on the clock of the recording |
| `floors.csv` | no | The true floor at each instant: `stamp_ns,floor`, with -1 between floors |

Run [`fuse`](fusion.md) first if the map has several floors. The map and the truth do not need the same origin: `eval` aligns them.

## Example

The map of the [simulation tutorial](../tutorials/simulation.md), whose recording comes with its truth:

```bash
strataslam eval $MAP --gt ~/strataslam_demo
```

```text
| Metric | Value |
| --- | --- |
| ate_rmse_m | 0.116921 |
| ate_max_m | 0.200652 |
| keyframes | 721 |
| fused | 1 |
| loops_checked | 7 |
| false_loops | 0 |
| loop_err_worst_m | 0.111709 |
| loop_err_worst_deg | 0.664789 |
```

| Row | What it says |
| --- | --- |
| `ate_rmse_m`, `ate_max_m` | The distance to the true path: its root mean square and its worst. **The one to look at first** |
| `keyframes` | How many places were compared |
| `fused` | 1 if the floors were placed by `fuse`, 0 if by the odometry |
| `loops_checked`, `false_loops` | Loops compared with the truth, and how many join two places that are not the same. It should be 0 |
| `loop_err_worst_m`, `_deg` | The error of the worst loop |
| `loops`, `collapse_rate` | With `floors.csv`: how many loops, and what part of them joins two different floors. It should be 0 |

![The height over time of the estimated path and of the true one](../media/docs_sim.png)

*Right: the same run's height against the truth.*

`--json` prints the same for a program to read.

## How it aligns

By position and heading only (4 degrees of freedom) when the map has several floors or is fused, so that an error in the
tilt is not hidden; by the whole rigid transform (SE(3)) for one floor alone. In a map with several floors that was not
fused, each floor is where the odometry left it, with its drift.

"only N of M keyframes fall inside the ground truth's time span" means that the two clocks are not the same.
