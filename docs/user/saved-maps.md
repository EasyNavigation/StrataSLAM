# Using a saved map again

A run can start on a map saved before, to go on with it or only to find its place on it. Step by step: [continue a
map](../tutorials/continue.md), [come back to a mapped building](../tutorials/localize.md).

## Continuing a saved map

A later run can continue a map saved before: set `output.load_map` to its folder.

```yaml
output: {load_map: "~/strataslam_maps/20261213_101500", map_dir: "~/strataslam_maps/{date}_{time}"}
```

The run starts with the saved floors, their keyframes, their transitions and their levels, and the saved keyframes keep
their poses: the map loaded is the reference the run adds to. The run is placed on it by relocalization: its first
keyframes wait until a place is recognised and, over 2 m or more, the walls they see are where the map has them, then
join that floor (ADR-0283). Where the map has the same walls more than once (equal bays, rooms built alike) they do not
say where it is: drive on to a place that it has once. The map saved at the end (in `map_dir`, a new folder; the loaded
one is not changed) has both runs. If the run starts where the
map has no place, it is not relocalized and gets a floor of its own, unlinked to the others: not placed in `map` (no
`map -> floor_<k>`, `placed: false`) until the fusion or anchors place it (ADR-0178). On floors built alike a
place verifies on several floors and does not tell which one the robot is on: then say it, with `output.start_floor`.
Nor does it where another floor of the map is not mapped there and nothing shows it to be built otherwise. A map with one
floor cannot tell a run that starts on another built alike: give the floor there too. A map saved while the robot was on
the stairs, in an elevator or lost (an autosave before a crash) says so, and a run that goes on with it is placed only on
the floor given.
On floors built alike the floor given cannot be checked, only doubted: the run says so when the place also verifies on another floor,
and asks whether it is right when the place verified on another floor and never on it (ADR-0181).
The run is then placed on that floor only, and if it starts in a part of it not mapped yet, it is kept on that floor,
linked to the floor's last saved keyframe as after a short loss, until the loops of three of its keyframes agree on where
it is (ADR-0223). It supports maps made with the
LiDAR's odometry, continued with the LiDAR's odometry; a map from the camera's odometry is refused. The run is placed on
the map by the LiDAR, whatever `fusion.loop_closure_from` says: the camera's places of the
map loaded are kept in the new one, but not searched (the map has no intrinsics). With a camera and a LiDAR the loops are the camera's by default, and then the run's later loops with
the loaded keyframes are not searched: set `loop_closure_from: both` to have them. A map is loaded as a whole, and refused, saying what is missing, if it lacks some of what it was saved with (ADR-0284): a large
one takes as much memory as the run that made it.

## Localizing on a saved map

A robot that only needs its place on a map made before runs with `output.localization_only: true` beside
`output.load_map` (ADR-0192):

```yaml
output: {load_map: "~/strataslam_maps/20261213_101500", localization_only: true}
```

The map is frozen: nothing of the run is saved (`~/save_map` refuses, and the node saves nothing when it stops), its
floors stay where the map placed them, and no floor is added. The run is placed on the map by relocalization, on any
floor (or on `output.start_floor`); until then `floor_state.localized` is false and nothing is published in `map`. Where
the map has a keyframe within 2 m, the run adds none: it goes on from the map's (ADR-0135 over the map), so a robot on
the mapped routes keeps the memory of the map; off them it adds keyframes as it maps, held in memory only. A run that is
not placed keeps trying, holding its latest keyframes only. A floor change (stairs, ramp, elevator) ends with the robot
placed again by a place of the floor it reached; `localized` is false between floors and until then, and on a level the
map does not have, until the robot is back on one it has. One keyframe's place does not place the robot (an elevator
cabin or hall has twin spots, and nothing moves a frozen map's placement back): each keyframe's verified places vote for
where they put the robot, and it is placed where 3 keyframes voted, twice as many as anywhere else. A place that
verifies on several floors (an elevator hall alike on each) does not tell which one the robot is on: the run says so,
and then needs 5 votes, or its floor given, by `output.start_floor` or at run time by `~/mark_floor_change` with the
floor (`target_floor`), which while it is not localized only says where it is. On floors built alike all through, where
the map covers a part of one floor only, that floor alone verifies there whichever floor the robot is on: give the
floor. `map` is the map's floor 0, whichever floor the run starts on. A map written by 0.10.0 or before does not say which of
its keyframes were taken in an elevator cabin (ADR-0179): they are places to it, and a cabin looks the same on every
floor; map the building again for localization.
