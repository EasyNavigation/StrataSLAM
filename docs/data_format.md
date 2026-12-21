# Map data format (version 1)

Open and versioned; readable without StrataSLAM. `manifest.yaml` is written last, so its presence
marks a complete map. Readers reject any `format_version` other than 1. A map is written whole into a hidden
directory beside its own (`.<name>.writing-<pid>-<n>`), flushed to the disk, and then put in its place: a map saved
again replaces the one there whole (its floors, clouds and `fused/` folder go with it; other files are kept), and a
run killed while it writes leaves the map saved before. A directory that is not empty and holds no map is not
written into. Readers (`read_map`, `strataslam_tools.mapio.validate_map`) refuse a map whose files disagree: a
floor whose `keyframes.csv` has another count than the manifest lists, a keyframe listed twice, a number that is
not finite, a quaternion that is not unit, a cloud, payload or edge of a keyframe the floor does not have.

```
<map_dir>/
├── manifest.yaml        strataslam_version (easyslam_version in maps from 0.2.x), format_version, profile, calibration, transitions, floors[{id,dir,keyframes}]
├── profile.yaml         verbatim copy of the profile used for capture
├── calibration.yaml     the calibration the run used (optional, ADR-0102): extrinsics (xyz, rpy_deg) and what was learned of the IMU
├── transitions.yaml     list of transition records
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
│   ├── clouds/<id>.pcd  per-keyframe cloud (binary PCD v0.7: x y z [rgb], float32), in the frame `cloud_frame` names
│   ├── depth_clouds/<id>.pcd  a planar scanner's keyframe with a camera: the depth image's cloud, x y z [rgb], in
│   │                    the keyframe's base frame (ADR-0068)
│   ├── visual/<id>.bin  keypoints + descriptors (only keyframes with a camera observation)
│   ├── lidar/<id>.bin   Scan Context + metadata (only when loop closure uses the LiDAR)
│   └── floor_cloud.pcd  voxelized floor cloud (optional)
├── floor_001/ ...
├── export/              written by `strataslam export` (optional): the clouds (PCD or PLY), or with `--format grid`
│                        an occupancy grid per floor, floor_<k>.pgm + floor_<k>.yaml (nav2 map_server, trinary)
└── fused/               written by `strataslam fuse`, or by the node at save time with output.fuse_on_save (optional)
    ├── floor_transforms.yaml   T_map_floor of every floor (Pose4: yaw, x, y, z) and its covariance
    ├── fusion_report.yaml      constraints used/rejected, warnings, same-level candidates
    └── global_cloud.pcd        all floor clouds in the map frame (binary PCD; ADR-0039)
```

`visual/`, `lidar/`, `clouds/`, `depth_clouds/`, `revisits.csv` and `floor_cloud.pcd` are optional: a reader must accept a floor
without them (a camera + LiDAR map whose loops are closed by the camera has no `lidar/`, a LiDAR-only map no
`visual/`).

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

Floor placement: `placement: {theta, t: [x, y, z]}` in `metadata.yaml` is where the odometry left the floor, as
T_map_floor (Pose4: yaw about gravity and a translation) in the frame of the map's lowest floor (whose placement is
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
`kf_before` in the continuous odometry frame (z from the barometer for elevators). `delta_z` is the
height of the base at `kf_after` above the base at `kf_before`.
`type` ∈ stairs, ramp, elevator, aerial, unknown. A transition that lost track across a turn nothing measured may
carry `blind_point: [x, y, z]`, where the body was when the odometry restarted, in the gravity-aligned frame of the
base at `kf_after` (yaw only), and `blind_reach_m`, how far the body may have gone from it while blind; maps written
before have neither (ADR-0170).

## Edges

See ADR-0005 in `decisions.md`.
