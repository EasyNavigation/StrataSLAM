# Come back to a mapped building

A robot that works in a building needs its place on the map made before, not a new map. Here the robot of
[the previous tutorial](real-building.md) comes back to the same floors in another recording, starting it does not know
where.

![The robot, a yellow dot, on the saved plans of the three floors: it is not placed at first, then it drives on floor 1, rides to floor 2 and returns to floor 1](../media/tutorial_localize.webp)

*The run of this page on the saved map. While it says "not localized yet" there is no dot: the robot does not know
where it is, and says so.*

## 1. Another recording

```bash
cd ~/summit
# 3.7 GB
wget https://zenodo.org/records/24899584/files/summit_20261203_120119_E3.tar
tar xf summit_20261203_120119_E3.tar
```

## 2. The same profile, on the map

Copy `summit.yaml` to `summit_localize.yaml` and change its `output`:

```yaml
output: {load_map: "~/strataslam_maps/summit", localization_only: true}
```

The map is frozen: nothing is saved, no floor is added and its floors do not move.

## 3. Localize

```bash
ros2 launch strataslam_ros strataslam.launch.py profile:=$HOME/summit/summit_localize.yaml \
    bag:=$HOME/summit/summit_20261203_120119_E3
```

```text
map loaded (frozen: localization only): 3 floor(s), 3133 keyframes; the run is placed on it by relocalization
frozen map: not localized yet; still trying
relocalized: session placed on its floor
floor transition ended: elevator 1->2 dz=3.891880
frozen map: on floor 2, not localized until a place of it is found
relocalized: session placed on its floor
floor transition ended: elevator 2->1 dz=-3.792290
relocalized: session placed on its floor
on the map loaded: placed 20.6 s after the run's first output; localized at 84.3 % of 7052 outputs; ...
localization only: the map was not changed, nothing saved
```

This recording starts on the map's floor 1, rides to floor 2 and comes back. The robot is placed once three places it
drives through agree: one is not enough in a building whose floors look alike. After each elevator ride it is placed
again, on the floor it reached.

Live, `/strataslam/floor_state` says the floor and whether the robot is `localized`; until it is, nothing is published
in `map`, so a planner waits instead of driving on a wrong pose. If the floors are alike and the run cannot tell them
apart, it says so: give the floor with `output.start_floor`, or while it runs with the `~/mark_floor_change` service.

## Localize, or go on mapping?

| | `localization_only: true` | `load_map` alone |
|---|---|---|
| The map | does not change | grows: both runs, in a new folder |
| Memory on the mapped routes | the map's | the map's, and what the run adds |
| A floor the map does not have | not localized there | a new floor |
| For | a robot at work | finishing or extending a map |

Details: [localizing on a saved map](../user/saved-maps.md#localizing-on-a-saved-map) and
[continuing a saved map](../user/saved-maps.md#continuing-a-saved-map).
