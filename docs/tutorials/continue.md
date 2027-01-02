# Go on with a map

A building is not always mapped in one day. A second recording can start on the map of the first one: what was already
there is recognized, and what is new is added. The result is one map with both runs.

![The plans of floors 1 and 2: in grey the walls both recordings saw, on top of each other; in orange a whole corridor only the second one saw](../media/docs_continue.png)

*The second recording of [the tutorial's building](real-building.md) on the map of the first one. In grey, the walls both
saw: they are on top of each other. In blue, what only the first one saw. In orange, what the second one added. In black, its route.*

If the robot only needs to know where it is, do not add to the map: [localize on it](localize.md) instead.

## 1. What you need

- A saved map made with a **LiDAR**. A map made with a camera alone cannot be continued.
- The **same LiDAR**, on the robot or in the new recording.
- **The floor the robot starts on**, if you know it. In a building whose floors look alike, give it always.
- To follow the example: the map of [the elevator tutorial](real-building.md) and a second recording,
  `summit_20261203_120119_E3` ([how to download it](localize.md#1-another-recording)).

## 2. The profile

Copy the profile the map was made with to `~/summit/summit_continue.yaml` and change its `output`:

```yaml
output:
  # the map to go on with. It is not changed
  load_map: "~/strataslam_maps/summit"
  # where the robot starts, as numbered in that map
  start_floor: 1
  # the new one: both runs
  map_dir: "~/strataslam_maps/summit_continued"
  fuse_on_save: true
```

The floors' numbers are those of the map's folders: `floor_000` is 0, `floor_001` is 1.

## 3. Start where the map already is

Start on a mapped floor, in a part the first run drove through, and drive a few metres along it before going to what is
new. That is how the second run finds its place: over 2 m or more, the walls it sees must be where the map has them. If it
starts in an unmapped part, it is placed later, when it gets to a mapped one.

```bash
ros2 launch strataslam_ros strataslam.launch.py profile:=$HOME/summit/summit_continue.yaml \
    bag:=$HOME/summit/summit_20261203_120119_E3
```

Without `bag:=`, the same with the robot live.

## 4. Look at the log

```text
map loaded: 3 floor(s), 3129 keyframes; the run is placed on it by relocalization on floor 1
```

One of these two lines must follow. Until then the run is not placed on the map:

```text
relocalized: session placed on its floor
loop closure accepted: it places a session not relocalized
```

| The log says | What to do |
|---|---|
| Neither line, minutes after the start | The robot is in a part the map does not have, or that it has twice. Drive it to one it has once |
| `a place of floor 0 is seen, but the run may be on floor 1 as well` | The floors look alike, or floor 1 is not mapped there: give `start_floor`, or drive on |
| `the map was saved while the robot's floor was not known` | It is an autosave from the stairs or the elevator: give `start_floor`. If the robot is on a floor the map does not have, start on one it has |
| `no place of the map loaded was recognised` | With `start_floor`, at the end: what this run mapped is on that floor, but not in its place. Repeat it from a mapped part |
| `it is not whole`, or `it is cut short` | The map lost some of its files or rows, as in a copy cut short: copy it again |
| `start floor 1: the place verified on floor(s) 0, never on floor 1` | The floor given is not right: change `start_floor` |
| `the place verifies on floors 0, 1: the session is left unplaced` | The floors look alike: give `start_floor` |
| `relocalization ambiguous: ...` | The corridor or the rooms repeat there: drive on to a part that does not |

## 5. Check the result

[![The three floors in grey, as the first recording mapped them, and in orange what the second one added, with its route](../media/maps_3d/continue.jpg)](../media/maps_3d/index.html?map=continue){ .strata-3d }

*Both recordings in one map. In orange, what the second one added.*

Open each floor's cloud, `~/strataslam_maps/summit_continued/floor_001/floor_cloud.pcd` for floor 1, in CloudCompare or
MeshLab, and look at it from above. The walls of both runs must be on top of each other. If they are double, or the second run
is turned, the second run was placed wrong: repeat it from another starting point. The first map is still in its folder,
as it was.

Next: [navigate with it](navigate.md) or [export it](../user/export.md).
