# Put the floors together: `strataslam fuse`

Each floor is mapped in its own frame, and placed where the robot entered it. That place has the drift of the odometry.
`fuse` finds the best place for each one with everything it knows: the rides, the stairs, and the walls the floors share.

![Two plans of a building's three floors on top of each other: before, their walls are a few metres apart; after, they coincide](../media/docs_fuse_before_after.png)

*The three floors of [the elevator tutorial](../tutorials/real-building.md), from above. Before, each floor's walls are where
the odometry left them; after, they coincide.*

[![The three floors of the building, one above the other, each in its colour, with the path of the robot through them](../media/maps_3d/building.jpg)](../media/maps_3d/index.html?map=building&view=0){ .strata-3d }

*The same in 3D: change from one to the other and the floors move to their place.*

```bash
strataslam fuse <map_dir>
```

```text
floors:
  - floor: 0
    theta: 8.40148785865e-22
    t: [2.40974289117e-22, -3.39092501638e-22, 2.66881684109e-26]
  - floor: 1
    theta: -3.12891934786
    t: [-0.53474591548, -0.0858890428211, 4.09504462873]
  - floor: 2
    theta: -3.11819145059
    t: [-1.72332271012, 0.0148115000389, 7.75071562692]
# written to summit/fused
```

For each floor, its turn (`theta`, rad) and its place (`t`: x, y, z in metres) in the building. `<map_dir>/fused/` has:

| File | What it is |
| --- | --- |
| `global_cloud.pcd` | the building in one cloud |
| `floor_transforms.yaml` | the places printed above |
| `fusion_report.yaml` | what it used, what it rejected, how sure it is and its warnings |
| `georef.yaml` | with a GNSS receiver, where the building is on the Earth ([GNSS](../tutorials/gnss.md)) |

The map itself does not change, so you can repeat it as often as you like.

With `output.fuse_on_save: true` in the profile the node runs the first command itself, with its defaults, each time
it saves the map, and the live view shows the result (ADR-0087). Run it again by hand for its options (anchors,
`--same-level`): it rewrites `fused/`.

## The options

| Option | Default | When to use it |
| --- | --- | --- |
| `--anchors <file>` | none | A floor is badly placed, or nothing measured the way to it: [anchors](#anchors) |
| `--floor-height-prior <m>` | the profile's | The metres from one floor to the next, if you know them. By default, the `multifloor.floor_height_prior` you wrote in the profile the map was made with, or none if you wrote none. `none`: without it. A measured height more than a tenth off it is kept as measured, with a warning |
| `--same-level 2,3` | none | Two floors are really one: [below](#floors-that-are-really-one-level) |
| `--stacking off` | `on` | The floors are so different that matching their walls misleads it |

## Is it right?

Open `fusion_report.yaml` and look at three things:

```yaml
constraints:
  - kind: elevator_height        # what tied two floors...
    source: barometer            # ...and what measured it
    label: elevator 0->1
    accepted: true               # false: it contradicted the rest and was left out
    residual: 0.56               # up to about 3 is normal
floors:
  - floor: 1
    sigma: [0.009, 0.091, 0.092, 0.141]   # how sure: heading (rad), x, y, z (m)
warnings: []                     # read them all: each says what to do
```

Then look at the walls from above, as in the picture. A building seen twice is a floor in the wrong place: give anchors.

## How it works

`fuse` puts every floor in the frame of floor 0, the one the run began on, optimizing one `Pose4 = SE(2)×R` per floor (yaw
about gravity + 3D translation). Constraints, most to least reliable: transitions with continuous tracking,
the height of an elevator's ride (by the barometer or the IMU), verified cross-floor matches, structural anchors, the floor height prior. A wrong
constraint is rejected (graduated non-convexity). When an elevator or a stairwell turned a floor off the
direction of the walls and the floors fit clearly better along them, the walls' heading is taken, with a warning. The run already does this while
it maps the floor, so `fuse` finds it only in what was mapped later or by an older version. A floor that no measurement links to the others (an elevator with
neither IMU nor barometer, a floor opened after a tracking loss) is placed where the odometry left it, the weakest
constraint of all, and the report says so (`odometry_placement`): give anchors to place it better. It writes `<map_dir>/fused/`: `floor_transforms.yaml`,
`global_cloud.pcd` and `fusion_report.yaml` (accepted/rejected constraints, residuals, each floor's
sigma as yaw in rad and x, y, z in m, warnings such as "floor 2 has no usable rotation constraint"). An elevator's height is an
`elevator_height` (`baro_height` before 1.1.0); its `source` says what measured it, `barometer` or `imu`.

The structure of every pair of floors (their walls, between 0.4 and 3 m above the floor) is registered too, and laid
on each other when the fit is unambiguous (ADR-0027): identical floors along a long corridor also fit slid by a
bay, and the transitions decide between such poses when they rule all but one out (ADR-0088). The report lists the
stacking it used (`stacking 0<->1`, with the score of the pose the transitions ruled out) and says why it did not use
one (`ambiguous`, `do not overlap enough`). `--stacking off` leaves it out.

A floor reached across a turn nothing measured (a camera without an IMU, blind in a ramp's U-turn) has an unknown
heading: the run marks it `placed: false` and records where the body was blind (`blind_point`). The odometry is right
on either side of the blind stretch, so the floor is that one turned by some angle about that point. The stacking
then tries every heading about it, and uses the pose only when the structure fits there unambiguously (ADR-0170): in a
building that fits as well turned by half a turn, the point decides. When nothing places such a floor (no anchors,
no structure, or a structure that fits as well slid along itself), `floor_transforms.yaml` says `placed: false` for it,
`global_cloud.pcd` leaves it out and the report warns "floor k is not placed": give anchors.

A floor whose height nothing measured (opened a storey up by a guess after a loss with no height sensor, or reached
from such a floor) is marked `height_known: false` in the map. The fusion places it by the height prior or where the
odometry left it, and while no transition, barometer or anchor set with `use_z: true` measures its height,
`floor_transforms.yaml` says `height_known: false` for it and the report warns that its height is not known: give
anchors that compare heights (ADR-0174).

## Anchors

Structural points that look the same from several floors (elevator door frame, shaft corners), measured in
each floor's frame (click them in each floor's cloud). Entry *i* of every floor is the same physical point.

```yaml
anchors:
  - name: elevator_shaft
    # a structure repeated on every floor is at a different height on each
    use_z: false
    # marking noise, m
    sigma: 0.05
    points:
      0: [[-0.50, 1.40, 0.0], [1.45, 1.40, 0.0], [1.45, -0.95, 0.0], [-0.40, -0.95, 0.0]]
      1: [[-0.60, -1.40, 0.0], [-2.55, -1.40, 0.0], [-2.55, 0.95, 0.0], [-0.70, 0.95, 0.0]]
```

![The elevator shaft in the plans of floors 0 and 1, with its four corners numbered in the same order on both](../media/docs_anchors.png)

*The same four corners on two floors, each in its floor's frame. The order is what matters: 1 is the same corner on both.*

To get them:

1. Open `floor_000/floor_cloud.pcd` in CloudCompare and look at it from above (*Top view*). Find something that goes
   through all the floors: the elevator shaft, a stairwell, the corners of the building.
2. Pick its points (*Point picking*) and copy x and y. Do not copy the height: `use_z: false` leaves it out.
3. Do the same, in the same order, with `floor_001/floor_cloud.pcd`.
4. Run `strataslam fuse <map_dir> --anchors anchors.yaml`, and check that the report says `kind: anchor` with
   `accepted: true`.

Wide features (shaft corners 2-3 m apart) constrain the rotation far better than a door frame alone.

## Floors that are really one level

The odometry of a LiDAR drifts in z: in a long corridor it can read a climb of a metre or two that did not
happen, and one level then appears as two floors. `fuse` cannot tell this from a gentle ramp on its own (identical
floors stacked on one another look the same as one floor seen twice), so it **reports** the pairs that could be one
level and leaves the decision to you. In `fusion_report.yaml` (`same_level_candidates`) and in the warnings:

```
floors 2 and 3 could be the same level: compatible structure (score 0.51), heights 1.65 m apart; confirm with `same_level` if they are
```

A candidate needs compatible structure (the structure of the two floors overlaps) and a height difference below
2 m (floors a whole storey apart are never listed). To confirm one:

```bash
# several pairs: --same-level "2,3;0,4"
strataslam fuse <map_dir> --same-level 2,3
```

The frames of the two floors are constrained to the same height and the height of the transition between them
is released (its x, y and yaw are kept), so the second floor lands at the height of the first.
