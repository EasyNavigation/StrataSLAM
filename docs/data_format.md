# Map data format (version 1)

Open and versioned; readable without StrataSLAM. `manifest.yaml` is written last, so its presence
marks a complete map. Readers reject any `format_version` other than 1. A map is written whole into a hidden
directory beside its own (`.<name>.writing-<pid>-<n>`), flushed to the disk, and then put in its place: a map saved
again replaces the one there whole (its floors, clouds, `output_jumps.csv` and the
`fused/`, `export/` and `traversability/` folders go with it; other files are kept), and a
run killed while it writes leaves the map saved before. A directory that is not empty and holds no map is not
written into. Readers (`read_map`, `strataslam_tools.mapio.validate_map`) refuse a map whose files disagree, and say what
is wrong: a floor with fewer (or more) keyframes, edges, clouds or payloads than the manifest counts, or a map with
fewer transitions or floors (ADR-0284; a manifest written before 1.6.0 counts only the keyframes), a keyframe listed twice, a number that is
not finite, a quaternion that is not unit, a cloud, payload or edge of a keyframe the floor does not have, a cloud or
payload cut short. A map saved through a link is written where the link points. Where the map's folder is a file
system of its own (a container's volume, a mounted disk) it cannot be replaced at once: the new map is written in a
hidden directory inside it and moved in entry by entry, its manifest last, and what a killed run leaves halfway does
not read as a map; the next save puts the map before back first (ADR-0214).

```
<map_dir>/
├── manifest.yaml        strataslam_version (easyslam_version in maps from 0.2.x), format_version, profile, calibration, transitions, georef,
│                        transition_count, floor_count, floors[{id, dir, and how many it has of: keyframes, edges, clouds,
│                        depth_clouds, visual, lidar, revisits, gps, unreliable, floor_cloud}]; floor_change_open: true if
│                        it was saved while the robot was between floors, or lost (ADR-0283)
├── profile.yaml         verbatim copy of the profile used for capture
├── calibration.yaml     the calibration the run used (optional, ADR-0102): extrinsics (xyz, rpy_deg) and what was learned of the IMU
├── transitions.yaml     list of transition records
├── georef.yaml          where the map is on the Earth, from its GNSS fixes (optional: a run with sensors.gnss, ADR-0191)
├── global_cloud.pcd     every floor cloud placed by its `placement`: the building as the live view showed it (ADR-0064)
├── output_jumps.csv     stamp_ns,from_floor,to_floor,horizontal_m,vertical_m,yaw_deg (optional, written by the node,
│                        ADR-0137): each jump of 0.05 m or 1 deg and more of the robot it published in `map`
├── floor_000/
│   ├── metadata.yaml    floor_id, gravity, ground_normal, reference_pressure_pa, sensors,
│   │                    sessions, alignment_residual_rad, altitude_m, cloud_frame, placement,
│   │                    cloud_origin, depth_origin (optional: the sensors' positions in the base frame)
│   ├── keyframes.csv    id,stamp_ns,session,x,y,z,qx,qy,qz,qw   (pose in the floor frame)
│   ├── revisits.csv     stamp_ns,anchor,x,y,z,qx,qy,qz,qw   (optional, ADR-0135: where the route was driven again
│   │                    and no keyframe was added, placed by the keyframe `anchor`; with keyframes.csv the whole
│   │                    trajectory)
│   ├── edges.csv        type,from,to,measurement,info_dim,information
│   ├── gps.csv          the GNSS fixes taken on the floor (optional, ADR-0191; columns below)
│   ├── unreliable.csv   keyframe,state (optional, ADR-0193): the keyframes the odometry tracked `degraded` or `lost`
│   ├── clouds/<id>.pcd  per-keyframe cloud (binary PCD v0.7: x y z [rgb] [intensity], float32), in the frame `cloud_frame` names
│   ├── depth_clouds/<id>.pcd  a planar scanner's keyframe with a camera: the depth image's cloud, x y z [rgb], in
│   │                    the keyframe's base frame (ADR-0068)
│   ├── visual/<id>.bin  keypoints + descriptors (only keyframes with a camera observation)
│   ├── lidar/<id>.bin   Scan Context + metadata (only when loop closure uses the LiDAR)
│   ├── floor_cloud.pcd  voxelized floor cloud (optional)
│   └── occupancy.pgm    the floor's occupancy grid + occupancy.yaml (nav2 map_server, trinary; optional,
│                        `output.grid`, ADR-0193)
├── floor_001/ ...
├── export/              written by `strataslam export` (optional): the clouds (PCD or PLY), or with `--format grid`
│                        an occupancy grid per floor, floor_<k>.pgm + floor_<k>.yaml (nav2 map_server, trinary)
├── traversability/      written by `strataslam traversability`, or by the node at save time with output.traversability (optional)
│   ├── floor_000/       layers.yaml + <layer>.tif (float32 TIFF, one a layer) and costmap.pgm + costmap.yaml
│   └── transitions.yaml each stairs and ramp: type, from, to, rise, run, mean_slope_deg, steepest_slope_deg
└── fused/               written by `strataslam fuse`, or by the node at save time with output.fuse_on_save (optional)
    ├── floor_transforms.yaml   T_map_floor of every floor (Pose4: yaw, x, y, z) and its covariance
    ├── fusion_report.yaml      constraints used/rejected, warnings, same-level candidates, and `map`: the floors, keyframes
    │                           and last stamp of the map it was made from
    ├── georef.yaml             the map on the Earth with the floors as fused (with gps.csv files)
    └── global_cloud.pcd        all floor clouds in the map frame (binary PCD; ADR-0039)
```

`visual/`, `lidar/`, `clouds/`, `depth_clouds/`, `revisits.csv`, `gps.csv`, `unreliable.csv`, `occupancy.pgm` and
`floor_cloud.pcd` are optional: a reader must accept a floor
without them (a camera + LiDAR map whose loops are closed by the camera has an empty `lidar/`, or none; a
LiDAR-only map, `visual/`).

Conventions: SI units, radians, timestamps in integer nanoseconds, quaternions as (x, y, z, w),
floor frames gravity-aligned (z up).

Per-keyframe clouds: with `cloud_frame: base` (every map written since the field exists) a cloud is in its
keyframe's base frame, and the keyframe's pose in `keyframes.csv` places it in the floor frame. Maps written before
have no `cloud_frame` field, which reads as `sensor`: their clouds are in the frame of the sensor that took them
(camera optical frame or LiDAR frame), whose mounting the map does not record. `floor_cloud.pcd` and the fused
`global_cloud.pcd` are in the floor and map frames in both. ADR-0062.

Depth clouds (ADR-0068): a floor mapped by a planar scanner (`lidar.type: 2d`) with a camera keeps, beside each
keyframe's scan in `clouds/`, the depth image nearest to it in time as `depth_clouds/<id>.pcd`, in the keyframe's base
frame and with the colours of its pixels; `floor_cloud.pcd` holds both. `cloud_origin` and `depth_origin` in the
metadata are where the sensor of each sits in the base frame (the origin of their rays, for an occupancy grid);
maps written before have neither, and readers must accept a floor without them. Per-keyframe clouds carry `rgb` when
the map was coloured.

Unreliable keyframes (ADR-0193): `unreliable.csv` lists the floor's keyframes the odometry did not track well,
`degraded` (a weak registration, or the robot's own odometry carrying the pose across) or `lost`; the map is less sure
around them, and a run continuing the map keeps them so. Absent when there are none, and in maps written before
1.0.0. Where the robot published in `map` jumped is in `output_jumps.csv` at the root, by stamp.

Occupancy grids (ADR-0193): with `output.grid` (on by default) the node writes, beside each floor's files, its
occupancy grid as nav2's map_server reads it: `occupancy.pgm` (0 occupied ... 254 free, 205 unknown) and
`occupancy.yaml`, in the floor's frame, from the points between 0.05 and 2.0 m above the base of the keyframe that saw
them (0.2 and 2.0 m above the ground where the base stands well above it; `heights` in the YAML gives the two used, from the
base, ADR-0275), cells of 0.05 m, the same grid as `strataslam export --format grid` with its defaults (a floor whose grid would
take more than 1 GB to make gets cells twice as large, or more: the YAML says it). `free_thresh` is 0.196: a reader
takes 205 as 0.19608 occupied, and with the 0.25 of the grids written before 1.0.0 what was never seen loads as free
(set it to 0.196 in their YAML, or write the grid again).

Traversability (ADR-0194, ADR-0219): `strataslam traversability` writes `traversability/floor_<k>/`, in the floor's
frame: `layers.yaml` (`resolution`, `origin` of the lower-left cell's corner, `rows`, `cols`, `base_above_ground` and
each layer's `file` and `unit`) and one single-band float32 TIFF a layer, the top row at the highest y as in an image:
`ground_height` (m, NaN where no ground was seen), `step` (m), `slope` (deg), `roughness` (m), `clearance` (m, inf
where nothing above was seen), `no_ground` (0/1), `driven` (m), `transient` (0-1) and `observed_free` (0/1); in a map
with GNSS fixes also `gnss_error` (m, inf where the receiver had no signal) and `gnss_trust` (0-1), NaN farther than 5
m from the route, and `gnss_route.csv` with both along it (`stamp_ns`, `x`, `y`, `z`, `error_m`, `trust`; empty where
not known; ADR-0231); and `costmap.pgm` + `.yaml` for nav2's map_server (trinary, as `occupancy.pgm`) of the robot's
limits it was given.

Per-point fields (ADR-0193): beside `x y z` (float32) and `rgb` (uint32, 0x00RRGGBB), a PCD may carry, by name,
`floor` (int32: the floor a point of the root or fused `global_cloud.pcd` belongs to), `keyframe` (uint32: in
`floor_cloud.pcd`, the keyframe that saw the voxel nearest), `seen` (uint16: how many keyframes saw it, saturating)
and `range` (float32: metres from that keyframe's sensor to the point). Maps written before 1.0.0 have none of
them. Readers find fields by name, skip the ones they do not know and must accept a cloud without any of them;
`COUNT` above 1 and `DATA ascii` are not written. A PLY export keeps `x y z` and the colours only.

Floor placement: `placement: {theta, t: [x, y, z]}` in `metadata.yaml` is where the odometry left the floor, as
T_map_floor (Pose4: yaw about gravity and a translation) in the frame of the map's first floor (whose placement is
zero); the root `global_cloud.pcd` is the floor clouds placed by it. It keeps the odometry's drift, the height
across an unmeasured change included: `strataslam fuse` refines it into `fused/`, and uses it only for a floor that
no measurement links to the others. Maps written before the field have no `placement` and no root
`global_cloud.pcd`; `placement: null` is a floor that was not placed. ADR-0064. `placed: false` (written only then)
is a floor the run reached across a turn nothing measured, or from such a floor: its `placement` is where the odometry
left it, heading and place unknown, and the root `global_cloud.pcd` leaves it out; absent, the floor is placed
(ADR-0168, ADR-0170). `height_known: false` (written only then) is a floor whose height above floor 0 nothing
measured: opened a storey up by a guess after a change nothing measured, or reached from such a floor; its
`altitude_m` and the height of its `placement` are that guess. Absent, the height was measured (ADR-0174).
`not_places: [ids]` (written only when there are some) lists the floor's keyframes that are no place: taken in an
elevator's cabin or mid-climb, never candidates of a loop or a relocalization, and a run continuing the map keeps
them so (ADR-0179).

## GNSS: `georef.yaml` and `gps.csv` (ADR-0191)

A run with a GNSS receiver (`sensors.gnss`) places the map on the Earth when it saves it. Before that, unless
`correct_map` is `false`, the fixes correct its drift as it is made (ADR-0230). Each fix is placed on the trajectory
of the floor the robot was on (its keyframes and revisits, interpolated at the fix's stamp, at most 10 s apart; a fix
in a longer gap, or before the first keyframe, is left out), its antenna's place on the robot from TF. The map frame's
heading and origin are fitted to the fixes of the placed floors: RANSAC on pairs of fixes at least 10 m apart, then
weighted least squares on those within 2 m horizontally and 4 m vertically of it (more
with a poorer receiver, up to 40 m). The receiver's covariance weighs the
fixes against each other; the residuals give the covariance of the result, widened by how alike one fix's residual is
to the one before (a receiver's errors last minutes: m fixes whose residuals correlate by rho count as m (1 - rho) /
(1 + rho), at least 3). An error shared by all the fixes of a run is not in it: the residuals do not see it.

`georef.yaml`:

```yaml
georeferenced: true          # false: the fixes did not place the map, and `reason` says why; only `fixes` follows
origin: {latitude_deg: 40.284047, longitude_deg: -3.821489, altitude_m: 713.19}   # the map frame's origin, WGS84
heading_deg: 30.05           # the map's x axis, counterclockwise from east, in the plane tangent at the origin
covariance: [16 numbers]     # row-major 4x4 of (heading rad, east m, north m, up m) of the origin
sigma: {heading_deg: 0.14, east_m: 0.02, north_m: 0.03, up_m: 0.01}   # their square roots, for reading
utm: {zone: 30, hemisphere: north, epsg: 32630, easting: 430168.93, northing: 4459608.13, heading_deg: 29.52}
fixes: {received: 20, on_trajectory: 20, used: 20, used_fix: 20, used_sbas: 0, used_gbas: 0}
span_m: 18.7                 # the largest distance between two used fixes on the map
residuals: {horizontal_median_m: 0.06, horizontal_rms_m: 0.08, horizontal_max_m: 0.25, vertical_rms_m: 0.05,
            horizontal_correlation: 0.02, vertical_correlation: 0.0}   # lag one, 0-1
```

A point (x, y, z) of the map frame is at east, north, up = (x cos h - y sin h, x sin h + y cos h, z) of the origin,
h the heading: the plane tangent at the origin (a kilometre away, the ground is 8 cm below it). `utm.heading_deg` is the
same axis on the UTM grid of the origin's zone (the heading plus the grid convergence there). It is not
georeferenced with under 10 fixes that agree, or when they fix the heading to more than 5 degrees (the fixes all
within 10 m of each other).

`gps.csv`, one row per fix on the floor's trajectory, in time order:

| column | |
| --- | --- |
| `stamp_ns`, `latitude_deg`, `longitude_deg`, `altitude_m` | the fix as received (sensor_msgs/NavSatFix, WGS84) |
| `status` | -1 no fix, 0 fix, 1 SBAS, 2 GBAS (RTK): NavSatStatus |
| `cov_ee`, `cov_en`, `cov_eu`, `cov_nn`, `cov_nu`, `cov_uu`, `covariance_known` | the receiver's covariance (m²), and 0 when it gave none |
| `antenna_x`, `antenna_y`, `antenna_z` | the antenna in the base frame (m, from TF) |
| `keyframe` | the keyframe of the floor nearest in time |
| `x`, `y`, `z` | the antenna in the floor frame at the fix's stamp |
| `residual_horizontal_m`, `residual_vertical_m` | the fix against the georeference (empty when not georeferenced or the floor not placed) |
| `used` | 1 when the georeference used it |

A run that continues the map (`output.load_map`) places the saved fixes again with its own at each save.

## Binary containers (`visual/*.bin`, `lidar/*.bin`)

Little-endian. Header: `"ESLM"` (4 bytes, from the former name easyslam) · u32 format version · u32 kind (1 visual, 2 lidar) ·
u64 payload size. Payload:

- Visual: u32 n · u32 descriptor_cols · n × (f32 x, y, response, depth) · n·descriptor_cols bytes.
- Lidar: u32 rings · u32 sectors · u32 num_points · f32 max_range · rings·sectors f32 scan
  context (row-major) · rings f32 ring key.

Integrity: readers check the magic, version, kind, declared sizes against the file size and the column count
of the CSV files, and fail with an error (never a crash or an allocation from an unchecked size). There is
no checksum: a byte flipped inside the data of a `.bin` or `.pcd` is read as data. A checksum would change
the format (version 2); until then, copy maps with a tool that verifies them (`rsync -c`, `sha256sum`).

## Transitions

`transitions.yaml` → `transitions:` list of `{type, from, to, kf_before, kf_after, delta_z|null,
covariance (16 values, row-major 4×4, Pose4 tangent order φ, ρx, ρy, ρz), continuous_tracking,
relative|null}`. `relative` is `[yaw, x, y, z]`: the base pose at `kf_after` relative to the base at
`kf_before` in the continuous odometry frame (z from the barometer or the IMU for elevators). `delta_z` is the
height of the base at `kf_after` above the base at `kf_before`; for an elevator, `height_source` says what measured it,
`barometer` or `imu` (absent for the other types and in maps written before 1.1.0).
`type` ∈ stairs, ramp, elevator, aerial, unknown. A transition that lost track across a turn nothing measured may
carry `blind_point: [x, y, z]`, where the body was when the odometry restarted, in the gravity-aligned frame of the
base at `kf_after` (yaw only), and `blind_reach_m`, how far the body may have gone from it while blind; maps written
before have neither (ADR-0170).
Where a transition is on the plan (ADR-0193): `at_from: [x, y, z]`, the base at `kf_before` in the frame of floor
`from`, and `at_to`, the base at `kf_after` in that of floor `to`, as `keyframes.csv` places them (absent when the
keyframe is on no floor of the map); `transit: [ids]`, the keyframes taken on the way (on the stairs or the ramp),
each on floor `from` or `to`. Maps written before 1.0.0 have none of them.

## Edges

`edges.csv` has a row an edge: the pose of keyframe `to` seen from keyframe `from`.

- `type`: `odometry` (from one keyframe to the next), `bridge` (across a short loss, or where a session was joined to the
  floor) or `loop`. A map with any other is refused.
- `measurement`: seven numbers separated by `;`: `x;y;z;qx;qy;qz;qw`, in metres and a unit quaternion.
- `info_dim`: 6.
- `information`: the 21 numbers of the upper triangle of the 6x6 information matrix, row by row, separated by `;`. Its order
  is the rotation first, about x, y and z (rad), then the translation (m), all in the frame of `to` (GTSAM's `Pose3`).

A keyframe of `transitions.yaml` (`kf_before`, `kf_after`) has to be in the map when its floor is. See ADR-0005 in
`decisions.md`.
