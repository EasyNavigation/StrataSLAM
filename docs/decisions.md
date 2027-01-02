# Decision log

Short ADRs: context, decision, alternatives, consequences. A decision answers a problem seen in a recording or a
scenario with a rule that holds for the physical situation, not for that recording; its validation is said in words,
and per-recording numbers and scores stay with the evaluation, outside this repository.

## ADR-0001 · Presets live in `strataslam_ros/presets`, not in the core (superseded by ADR-0053)

- **Context:** profiles reference camera presets (`realsense_d435i`). The core must validate
  profiles without ROS, but the spec places presets in `strataslam_ros/presets/`.
- **Decision:** `LoadOptions::preset_dir` tells the loader where `<preset>.yaml` files are. The core
  embeds no presets, so there is one source of truth. Preset names must match `[a-z0-9_]+`
  (no path traversal). Core tests point at `strataslam_ros/presets`.
- **Alternatives:** embed presets as C++ strings (duplicated data); copy presets into the core.
- **Consequences:** the launch file and CLI must pass the installed preset directory.

## ADR-0002 · Sections default to enabled when present

- **Context:** the spec example lists `enabled` for every sensor but does not say what a section
  without it means.
- **Decision:** a present sensor section is enabled unless `enabled: false`; an absent section is
  disabled. This keeps lidar-only profiles short.
- **Consequences:** an empty `imu:` is an IMU with its defaults. (Before ADR-0053, `camera: {preset: realsense_d435i}` was a
  complete camera definition.)

## ADR-0003 · DBoW3 is not used; the bag-of-words is implemented in-house

- **Context:** the plan asked to verify DBoW3's license in H0. Its `LICENSE.txt` (checked
  2026-11-01) is a modified BSD with a fourth clause requiring notification of the original author on
  redistribution. That is not among the allowed licenses.
- **Decision:** do not depend on DBoW3; implement a hierarchical vocabulary tree and inverted index
  from the original papers in milestone H4. Removed from the dependency table.
- **Consequences:** more work in H4, no license risk.

## ADR-0004 · Binary map files use little-endian only

- **Context:** the map format must be portable and readable without StrataSLAM.
- **Decision:** all binary files (payloads, PCD, PLY) are little-endian; the build fails on a
  big-endian host (`static_assert`). Text files use shortest round-trip number formatting
  (`std::to_chars`), so reads reproduce doubles exactly.

## ADR-0005 · Edge CSV layout

> The seven values are `x;y;z;qx;qy;qz;qw`; the information is GTSAM's, rotation first. The types are `odometry`, `bridge`
> and `loop`, any other refused since 1.5.0 ([data format](data_format.md#edges)).

- **Decision:** `edges.csv` has columns `type,from,to,measurement,info_dim,information`; vector
  fields are `;`-separated; `information` is the row-major upper triangle with
  `info_dim*(info_dim+1)/2` entries. The measurement dimension may differ from `info_dim`
  (e.g. 7 values for a Pose3 between factor with a 6×6 information matrix).

## ADR-0006 · The D435i's IMU noise is the manufacturer's

- **Decision:** the D435i's profiles use the nominal noise densities of its IMU (Bosch BMI055), and
  keep them: each unit differs, and `strataslam imu-noise` measures the user's own. (Until 1.0.0
  they were provisional, to be replaced with one calibrated unit's.)

## ADR-0007 · GTSAM packaging and Eigen/ASan ABI

- **Context:** Ubuntu 24.04's `libgtsam-dev` (4.2.0) exports a CMake target `CppUnitLite` whose
  `libCppUnitLite.a` is not shipped, so `find_package(GTSAM)` fails. GTSAM also pulls in Boost.
- **Decision:** use `ros-jazzy-gtsam` (same 4.2.0, complete CMake export) as the reference install:
  `-DGTSAM_DIR=/opt/ros/jazzy/lib/cmake/GTSAM`, with `/opt/ros/jazzy/lib/x86_64-linux-gnu` on
  `LD_LIBRARY_PATH` for libmetis. The core only needs the *package*, not a ROS runtime. On plain
  Ubuntu CI, `libgtsam-dev` plus an empty placeholder `libCppUnitLite.a` is used (never linked).
- **ASan:** with sanitizers Eigen stops assuming glibc `malloc` is aligned and uses its own aligned
  allocator, while the non-instrumented `libgtsam` frees with `free()` (bad-free). The sanitizer
  build defines `EIGEN_MALLOC_ALREADY_ALIGNED=1` to keep both sides consistent.
- **Consequences:** GTSAM becomes a hard dependency of the core from H1 (geometry traits).

## ADR-0008 · `Pose4` derives from `gtsam::LieGroup`

- **Decision:** one header for the group, its algebra and the GTSAM traits, instead of a separate
  adapter. The core already depends on GTSAM and a single type avoids conversion layers.
- **Note:** GTSAM's stock `BetweenFactor`/`PriorFactor` use `J_r⁻¹(error) ≈ I` unless built with
  `GTSAM_SLOW_BUT_CORRECT_BETWEENFACTOR`; their Jacobians are exact only near zero error. Our own
  factors (H6/H8) implement exact chain-rule Jacobians; `Pose4Gtsam.ExactErrorChainJacobians*`
  covers the building blocks.

## ADR-0009 · Statistic for the PnP accuracy criterion

- **Context:** spec 12.2 asks for a pose error below 1 cm and 0.2 degrees for PnP with 20 % outliers
  and 1 px noise. Over random geometries the error is noise-limited (mostly along the optical axis):
  with 500 correspondences (the simulator's keypoint budget; 400 inliers) the median is ~6 mm and
  2 of 50 draws land at 1.0-1.1 cm.
- **Decision:** the criterion is applied to the RMS error over 50 seeded draws (translation < 1 cm,
  rotation < 0.2 degrees), plus hard bounds on every single draw (2 cm, 0.5 degrees). The spec's
  numbers are unchanged; what it left open is the statistic. No algorithmic threshold (RANSAC,
  matching) was relaxed. Measured: RMS translation ~0.6 cm, RMS rotation ~0.08 degrees.
- **Consequence:** the real tracker also uses depth, which constrains the optical axis better than
  pixel-only PnP; scenario ATE thresholds (S01, S03, ...) are the end-to-end check.

## ADR-0010 · XFeat/ONNX Runtime not built in this milestone

- **Decision:** `FeatureExtractor` is an interface with ORB as the only implementation. XFeat needs
  exported ONNX weights and ONNX Runtime, neither available offline here; both stay optional behind
  `STRATASLAM_WITH_ONNX` (not defined). The system works with ORB, as the spec requires.

## ADR-0011 · TEASER++ is replaced by a Pose4-specialised GNC estimator

- **Context:** the plan lists TEASER++ for robust registration of anchors. Its max-clique / certification
  stack is heavy for registrations with 4 degrees of freedom and a handful of correspondences.
- **Decision:** `align_pose4_gnc` (graduated non-convexity with a truncated least-squares loss, Yang et
  al., RA-L 2020 - the estimator family behind TEASER's robust steps) written from the paper;
  `align_pose4_closed_form` is the Umeyama alignment restricted to rotations about z. Test: it recovers
  the transform with 50 % gross outliers over 20 seeds. TEASER++ is not vendored.
- **Consequence:** THIRD_PARTY lists TEASER++ under "Rejected". If a full 6-DoF robust registration
  is ever needed (e.g. LiDAR loops from large initial errors), TEASER++ can be added then.

## ADR-0012 · LiDAR degeneracy: no pinning to the prediction by default

- **Context:** in a degenerate direction GICP's solution is poorly determined; the first implementation
  kept the constant-velocity prediction along it. In scenario S11 that diverged to 14 m at the turn of the
  U-shaped stairwell (the velocity model extrapolates through the turn), while the unpinned GICP solution
  stayed within 0.25 m.
- **Decision:** `pin_degenerate` is off. `Degraded` still (a) widens the odometry covariance of the
  keyframe by `degraded_scale` in the backend and (b) vetoes LiDAR loop closures. Along the weak direction the
  registration is bounded by a physical acceleration instead (ADR-0061). Where no surface faces a direction at
  all, it does take the prediction's motion along it, and the loss is said when only the constant velocity carries it
  (ADR-0103).

## ADR-0013 · Relocalization policy after a tracking loss

- **Decision:** a loss opens a new session whose floor is pending. With a barometer or an IMU a floor
  change cannot go unnoticed, so the session stays on the current floor (relocalization is only tried
  there, and failure keeps the floor). Without height sensors every floor is a relocalization candidate;
  failing to relocalize opens a new floor with an `Unknown` transition, as the plan prescribes for an
  elevator ride that nothing can observe. Identical floors, an elevator and no height sensors are
  fundamentally ambiguous: the floors may be merged by relocalization against the wrong floor.

## ADR-0014 · Floor altitude and the elevator

- **Decision:** the floor manager owns the altitude. For an elevator (height seen by the barometer or
  the IMU, not by the odometry) the frontend is restarted *without* shifting its z; the manager adds
  the measured height, and the transition record's relative z is that measurement. Shifting both would
  count the height twice (found in S05).

## ADR-0015 · Height of continuous transitions and the floor height prior

- **Context:** in S11 (camera + LiDAR; odometry from the LiDAR as the profile table dictates) the
  LiDAR underestimates the climb of a U-shaped stairwell by 0.17-0.3 m (weak z constraint in a narrow
  shaft; not cured by a finer voxel or a 32-beam sensor, which only halve it).
- **Decision:** the z standard deviation of stairs/ramp records is 0.15 m, and `floor_height_sigma`
  defaults to 0.10 m. The prior is the user's statement that floors are about `floor_height_prior`
  apart; it corrects such a bias, while the barometer (0.05 m) or good odometry still dominate it.
  A profile with `floor_height_prior: null` gets no height prior and keeps the raw bias.
- ADR-0133 keeps the 0.10 m sigma until the stairwell bias is fixed, and warns when a storey is off the prior.

## ADR-0016 · S11 is evaluated with structural anchors; the figures without them are reported

- **Context:** with LiDAR odometry (the profile table's choice for camera + LiDAR) the stairs transition
  carries 0.14 m / 0.9 degrees of error, so the transition-only fusion misses the S11 criterion
  (4-DoF error <= 0.10 m and 1 degree).
- **Decision:** S11 marks the corners of the stairwell and of the elevator shaft (structural anchors that
  repeat on every floor, the plan's `AnchorFactor`) and fuses with them. The scenario report also prints
  `without_anchors_trans_err_m` / `without_anchors_rot_err_deg` so the limitation is visible.

## ADR-0017 · The simulator works at feature level; its bags carry features

- **Context:** the simulator generates keypoints with descriptors and depth (the plan's "camera at feature
  level"), not rendered images. The ROS node must still be tested on simulator rosbags.
- **Decision:** `strataslam_msgs/FeatureFrame` carries keypoints + 256-bit descriptors; the node has a
  `features_topic` parameter (not a profile key, so the profile schema stays the one of the plan). With it
  the node reads those features and the depth image; without it, it extracts ORB from the RGB image
  (the production path). The simulator bag also holds a flat grey RGB image so that topic rates, the
  RGB-depth synchronisation and the doctor see a complete camera.
- **Consequence:** the ORB-from-image path of the node is exercised by the TUM sanity run
  (`strataslam_tum_run`, same extractor and frontend) but not by a ROS test.

## ADR-0018 · Packaging

- `strataslam_core` and `strataslam_sim` are shared libraries (the static build would have to export its private
  dependencies: small_gicp, OpenCV). The installed targets are `strataslam::core` and `strataslam::sim`, the same
  names as inside the source tree.
- `strataslam_tools` ships `setup.py` only as a colcon shim; `pyproject.toml` has no `requires-python` because
  colcon's setup.py parser cannot read it (Python 3.12 is fixed by CI and the docs).
- The launch file validates profiles through a pybind11 module (`strataslam_ros._strataslam_py`) that calls the
  core's own loader, so the node, the launch file and the tests cannot disagree.

## ADR-0019 · What the release does not include

- XFeat/ONNX Runtime (ADR-0010), TEASER++ (ADR-0011), a Jetson benchmark run, clang-tidy and the GitHub CI
  run could not be done in the development environment; the Zenodo DOI needs the repository owner.
  See `docs/release_checklist.md`.

## ADR-0020 · Transitions that end on the floor they started on keep their keyframes

Found with a real outdoor rosbag (Summit robot, LiDAR only): a gentle slope of the
terrain (about 1 m of rise over 30 m) opened a floor transition (`depart_dz` 0.30 m), the manager never saw the
calm needed to close it, and it was force-closed after `max_transition_s` (120 s) as a ramp 0→0. Keyframes created
while a transition is open belong to no floor by design, so 129 keyframes (28 m of the route) were missing from
the map.

- When a transition closes with `from == to`, continuous tracking and no frontend reset, it was not a floor
  change: no transition record is written and its keyframes are promoted to that floor, chained to the last
  keyframe before it by their odometry (`Backend::promote_to_floor(..., bridge_is_odometry=true)`).
- Transitions between different floors are unchanged (stairs, ramps, elevators, aerial: S03, S05–S11).
- Not changed: the departure threshold itself. A route with long gentle slopes still pauses floor assignment for
  up to 120 s; the map is complete now, but those keyframes are only part of the graph after the transition ends.
- Regression tests: `FloorManager.GentleSlopeThatReturnsToTheSameLevelIsNotAFloor` (manager level) and S13 (below). The
  keyframe promotion in `SlamSystem` is only covered by the Summit rosbag run, not by a simulator scenario.

## ADR-0021 · A gentle ramp slower than `calm_vz` is still a floor change

Found while adding the gentle-slope scenario S13 (2.9 degrees, 30 m flights, 3 m rise; `BuildingConfig::ramp_length`).
At 1 m/s such a ramp climbs 0.05 m/s, under `calm_vz` (0.06), and the slow tracking of the floor reference
(2 % per sample) follows it with a lag below `depart_dz`. The transition therefore opened late, on the second flight,
measured its height from the already-followed reference (2.2 m instead of 3.0 m) and closed at the first calm.

- `calm` now also requires that the climb per metre travelled over the last `calm_slope_window_s` (2 s) stays under
  `calm_slope` (0.04, 2.3 degrees), measured only while the robot moves at least 1 m in that window.
- The floor reference stops following the odometry while that climb is sustained, so the departure and the
  measured `dz` start where the climb started. After an elevator (restarted odometry, which keeps creeping in S11)
  the reference follows regardless for 30 s.
- Limits: a gradient between 0.025 and 0.04 (1.4 to 2.3 degrees, like the Summit terrain slope) is still treated as
  drift/terrain; with S06 and S11 the creep of the odometry after an elevator is of the same size as a gentle
  ramp, which is why the threshold is not lower. The keyframes of a 60 s ramp still belong to no floor until it closes.

## ADR-0022 · LiDAR loop gate left as is after the Summit experiment

On a Summit XL recording (`STRATASLAM_DEBUG_LOOPS=1` prints every candidate) Scan Context proposes loops and GICP
fitness is 0.9 or more for all 132 verifications, but only one passes `loop_max_mean_error` (0.12 m²): real
outdoor data has residuals of 0.13 to 0.35. Relaxing it to 0.4 accepted 6 loops, three of them wrong (one pulled
part of the map 23 m away from the reference). The gate is therefore kept. A per-sensor, noise-aware
threshold (for example scaled by the registration voxel) is open work and needs more than one bag to tune.
Superseded by ADR-0057.

## ADR-0023 · A forced transition close at an invalid height stays on the floor

A Summit XL recording (outdoor, no reference map) opened a second floor on a terrain slope: the transition
never calmed, was force-closed after 120 s with dz = -1.47 m (half a floor) and `assign_level` created a level at
that altitude. 183 keyframes were left without floor and the map split in two. When the close is forced and `dz` is not
a whole number of floors (`valid_level_change`), the manager now keeps the floor (`to == from`); `SlamSystem` then
keeps the keyframes (ADR-0020). Test: `FloorManager.ForcedCloseOfAnInvalidHeightStaysOnTheFloor`. An outdoor route with
a real change of about one floor height would still be taken as a floor; `multifloor` can be disabled in the profile.

## ADR-0024 · Ramps with a flickering slope, drift-following reference, unlinked keyframes

A Summit XL recording (a building with two interior floors joined by two ramps through an outdoor stretch) exposed three
faults, seen over repeated runs:

- A gentle ramp whose odometry z alternates between about 1.5 and 3.5 degrees dropped under `calm_slope` on the flat
  parts, so the transition closed mid-ramp and another opened. The transition is now also kept open while the climb over
  the last `slope_long_window_s` (8 s, at least 3 m travelled) exceeds `calm_slope_long` (0.025) and the last 2 s still
  rise (half that slope), so the flag does not linger once the ramp ends. Test:
  `FloorManager.RampWhoseSlopeFlickersAroundTheThresholdIsOneTransition`.
- The floor reference followed the altitude at 0.02 per sample, i.e. a 5 s time constant only at 10 Hz. At the 2 Hz of
  the keyframe rate a drift of 0.02 m/s lagged by 0.5 m, over `depart_dz`, and opened a false transition after the ramp.
  The reference now tracks with a 5 s time constant in time.
- That false transition ended with a keyframe linked to nothing and ISAM2 threw `IndeterminantLinearSystemException`,
  aborting the node. `FloorGraph::add_keyframe` adds a weak prior when no factor links the keyframe.

The split of a long ramp into one or two transitions still varies from run to run (the sum of the `delta_z` of the two
ramps varied by metres over six runs at 2x playback, and stayed under lidarslam_ros2's): the outdoor stretch between the
ramps is a floor of its own for the manager, not a mezzanine (open work).

## ADR-0025 · Keyframes of a ramp or stairs stay in the map

Keyframes created while a transition was open joined no graph; ADR-0020 only rescued them when the transition ended on
the same floor. On two Summit XL recordings with ramps every real ramp lost its keyframes (a large share of each
recording's), so the map had no climb and the chained path came out short. When a ramp or stairs tracked continuously
ends on another floor, the keyframes of the climb are now split by altitude: the lower half goes to the floor it left,
chained forward by odometry from the last keyframe there, and the rest to the floor it arrived at, chained backwards
from that floor's first keyframe (`Backend::promote_transit_before`), so the floor frame keeps its origin on the floor.
They are not loop candidates (a scan taken mid-climb is a poor place). Elevators and restarted sessions keep dropping
them. In the scenario metrics a keyframe without a true floor (mid-climb) is counted as correct on either floor. Result:
on those recordings the climbs are in the map, with their keyframes.

## ADR-0026 · The relative pose of a transition is measured in gravity-aligned frames

`TransitionRecord::relative` was the odometry between the last keyframe on the old floor and the first on the new one,
expressed in the full 3D body frame of the first. A ramp starts with that keyframe already tilted by the slope, so over
a ramp's travel the climb leaked into x and the height came out wrong (on the real ramps of two Summit XL recordings and
on the Gazebo garage). `fuse` takes `relative` as a Pose4 (yaw and translation in the yaw-only frames), so it is now
computed in those frames. Against the true poses of the Gazebo parking garage (`/ground_truth`, three floors, 2.33 m
apart) the floor frames of `fuse` came out at 0.05 and 0.15 m in xy, 0.04 and 0.01 m in z and 0.3 and 0.7 degrees from
the truth, where the heights had been wrong by 2.6 and 5.0 m. The scenario check for S08/S13 compares the recorded
relative height with the climb; the simulated ramps are too gentle to fail on the old code, so the garage run is the
real regression evidence.

## ADR-0027 · Structural registration of the floors (`floor_stacking`)

Floors of a building share structure along the vertical, so `fuse` registers the structure (points between 0.4 and 3 m
above the floor frame, rasterized at 0.4 m) of every pair of floors that has a floor cloud, in a window around the pose
chained through the transitions (25 m, +-30 degrees), by correlating rasters (`cv::matchTemplate`) and refining on a
finer raster. The result becomes a cross-floor constraint only if the structures overlap (score at least 0.35 of the
smaller one) and the best pose is clearly better than the best at a distinct pose (ratio 1.25); otherwise a warning says
why it was not used. Nothing in it depends on a particular shape, and floors that do not stack (an outdoor level between
two interior ones) or repetitive layouts simply contribute nothing. To let the constraint count when it is good, the
covariance of a transition grows with the distance the odometry travelled (`transition_drift_per_m` 3 %,
`transition_yaw_drift_per_m` 0.0005 rad/m). On the Gazebo garage, whose floors are nearly identical, every pair was
declared ambiguous (best 0.996 against 0.97), correctly, and the odometry chain alone was already within 0.15 m;
`--stacking off` in the `fuse` tool disables it. Tests: `stacking_test.cpp`. On two Summit XL recordings (outdoor
stretches between the floors) every pair was also declared ambiguous (no best pose clear of the best distinct one by the
ratio), so on real data the registration has not yet contributed a constraint; whether a sharper score (finer cells,
weighting of distinctive features) separates them is open work. The height fix of ADR-0026 is what changed those
results.

## ADR-0028 · A plateau is a level, whatever its height

A change of height was a level only if, with a `floor_height_prior`, it was within 0.4 priors of a whole number of
floors (or, without one, at least `min_vertical_change`). Buildings have levels that are not whole floors (split
levels, a car park's mezzanine): a climb of 4.2 m followed by one of 1.5 m with a prior of 3 m kept the first by 0.01
m and dropped the second, and a run that measured 4.6 m merged both into one transition that ended as terrain. A
transition now also closes as a level when the robot stays calm for `plateau_s` (20 s) while travelling
`plateau_travel_m` (10 m) after a change of at least `plateau_min_change` (1 m): a stair landing lasts seconds, a
floor is lived on. Levels closer than half of that change are one. Tests:
`ALongPlateauAfterAClimbThatIsNotAWholeFloorIsALevel`, `AShortLandingIsNotAPlateau`,
`ALevelNearAnExistingOneIsNotANewLevel`, and the forced-close test now feeds terrain that never calms.

On real bags without ground truth (the Summit's) the split of the same climbs varied from run to run, so no single run
says which configuration is right; the Gazebo garage, which has one, is unchanged (0.05 and 0.15 m from the truth).
The thresholds are heuristics: open work.

## ADR-0029 · Offline bag processing, and the floor reference does not follow a sustained climb

Runs of `ros2 bag play` against the node were not reproducible even at 1x: the subscription queue drops the scans
that arrive while the previous one is being processed, and which ones depends on the timing (one thread processes
about 4.5 scans/s for a 10 Hz LiDAR). The node has a `bag` parameter (launch argument `bag:=`) that reads the rosbag2
itself and processes every message in order, with TF taken from the bag. With one thread it is deterministic; with
several, rarely, a floor decision differs (floating-point sums in a different order).

With it, a Summit XL recording showed a regression of ADR-0024: the reference altitude follows the signal with a 5 s
time constant, so a climb slower than 0.06 m/s (0.30 m of departure over 5 s) never leaves the reference behind and
passes for drift; the second, gentler ramp of the recording was never detected. The reference is now also frozen while
the long slope window sees a sustained rise. Test: `ASlowSustainedClimbIsNotFollowedByTheFloorReference`.

Offline, one thread: the two Summit XL recordings have their ramps and levels with the height prior, the same without it
on one of them and one level more on the other; the Gazebo garage: 4 ramps (2.38, 2.41 to 2.46, -2.47 and -2.42 m), the
same as in real time.

## ADR-0030 · Drift in z cannot be told from a gentle ramp with the odometry alone (negative result)

On a Summit XL recording one level (two wings of a building) came out as two floors: the scan-matching odometry drifts
in z by decimetres in a minute while the robot stays on one level. A real ramp tilts the robot by its slope, so the tilt
of the base against the slope measured along the travel direction was a candidate test (`STRATASLAM_DEBUG_ALT` prints
both). It does not work: over five stretches (a steep ramp, two gentle climbs and two drifts) the tilt of the odometry
agrees with the measured slope in all of them, the drifts included, because the drift tilts the whole map rigidly. An
absolute reference of gravity is needed. Enabling the IMU of the Gazebo garage bag instead produced eleven floors from
spurious elevator detections (the odometry is static at the foot of a ramp while the vertical acceleration is
sustained), so the IMU path is not a remedy yet; both facts are open work.

## ADR-0031 · Same-level candidates are reported, never applied

Registering two floors by their structure cannot tell one level seen twice from two identical levels stacked (ADR-0027):
on a Summit XL recording the pair that matches best is two real levels. So the fusion lists the pairs whose structure is
compatible (score at least 0.3, ambiguity allowed) and whose heights differ by at most `same_level_max_dz` (2 m, under a
storey) in `same_level_candidates` and in the warnings, and applies nothing. `FusionOptions::same_level` (`--same-level
A,B;C,D` in the tool) is the user's confirmation: the frames get the same height (sigma 0.10 m) and the height of the
transition between them is released, keeping x, y and yaw. On that recording it listed three candidates, one of them a
pair the user confirmed as one level; confirmed, the two floors take the same height, and the map lies in x and y as the
building has it. The other two are false: a candidate list is advice, not a classification.

The node runs the same check while mapping (`same_level_candidate()`, the test that `fuse` applies to each pair): every
20 keyframes on a floor, that floor against the others within `same_level_max_dz` of it, and every pair at the end of a
bag. The relative pose comes in the plane from the odometry (each floor's anchor: where the odometry entered it) and in
height from the floor manager's level altitudes (`SlamSystem::floor_altitude()`, the `altitude_m` that `fuse` reads):
the odometry frame misses the height of an elevator or of a change while lost, and with it the two identical floors of
the simulated elevator (S05, 2.9 m apart by the barometer) were reported 0.05 m apart. The clouds are copied in the
node's thread and registered in a background one, so the map does not change (keyframes identical with and without it on
that recording); a candidate is a warning in the log, reported once, and nothing is applied. On that recording it
reported the same three pairs as the fusion, each seconds after the transition to its later floor ended.

## ADR-0032 · The vertical acceleration of the IMU is a trimmed mean, not a mean

Enabling the IMU on the Gazebo garage produced eleven floors from spurious elevators (ADR-0030). The raw samples of the
simulated IMU are impulsive: while the robot rolls, single samples read 79 m/s^2 (or 7.6 instead of 9.8) in the
vertical axis because of wheel contacts, and the elevator detector took the 1 s mean (threshold 0.25 m/s^2): one
impulse among 30 samples adds 2.6 m/s^2. `FloorManager::az_mean` is now a mean without the 20 % highest and lowest
values, and the double integration of an elevator ride first passes a 5-point median. Tests:
`ImpulsesOfTheAccelerometerOnAParkedOrRollingRobotAreNotAnElevator` (fails with the plain mean) and
`AnElevatorIsStillMeasuredWhenTheAccelerometerHasImpulses`; the walking-bobbing test rules out the plain median, which
reads a sample of a symmetric oscillation instead of zero.

Effect on the garage with the IMU enabled (offline, one thread): 11 floors and 6 elevators before; now no elevator,
but only two of the four ramps are closed (+2.22 and +2.04 m, the floor frames 0.19 and 0.09 m in xy and 0.13 and 0.01 m
in z from the truth) against four without the IMU. Two causes remain: (1) at the foot of a ramp the real climbing
acceleration arrives before the odometry sees the height, so the first departure is still taken as unobserved (an
elevator-like restart of the frontend), and (2) the vibration of the simulated robot keeps the 1 s trimmed mean above
the calm threshold (0.10 m/s^2), so the descents never close. Open work.

## ADR-0033 · A tracking loss inside a climb, and every frontend restart, keep the geometry

The independent audit (AUD-026) ran the scenarios on 20 seeds other than the CI one; S08 and S13 (ramps, camera)
failed on 5 each and S07/S11 (elevators) on 8 and 13. Three defects of the pipeline, all after a frontend restart:

1. **A loss half-way up a ramp was taken as an unobservable floor change.** With no barometer or IMU, a session
   that cannot relocalize opens a new floor one `floor_height_prior` higher (`open_new_floor`). When the camera is
   lost for 2 s on a ramp the odometry was measuring, that put the altitude 1.5 m too high and opened a third floor
   for the rest of the ramp (S13: ATE 4.4 m). Now a pending session that starts inside an observed transition
   (`FloorManager::in_observed_transition`) is not resolved by relocalization or by opening a floor; its keyframes
   join the climb's transit keyframes when the transition ends, the climb is split at the restart (each part chained
   by its own odometry to the floor it touches, ADR-0026) and the transition keeps its relative pose with the wide
   covariance of a non-continuous one.
2. **The restart pose inherited the attitude of the degraded frames before the loss.** The frontend restarts from
   the last pose tracked as `Good`, not from the last (degraded) one, and the vertical motion during the blind time
   is extrapolated with the vertical speed of the last second inside a climb (zero elsewhere).
3. **A restarted floor was tilted.** The attitude at a restart carried the drift of the previous session (a LiDAR
   inside an elevator cabin drifts several degrees), and every keyframe of the new floor inherited it: a tilt of
   0.5-5 deg that a 4-DoF fusion cannot remove (floor heights 0.15-0.2 m off over 26 m). Every restart is now
   re-levelled: roll and pitch from the IMU when it is strictly at rest for 1 s (gyro < 0.02 rad/s, |a| within
   0.15 m/s^2 of g), else from the horizontal plane of the current depth image or scan, never from a plane on stairs
   or a ramp; yaw and position are kept. A ground-plane correction above 3 deg, or an IMU one above 10 deg, is not
   believed. Not at the start of an elevator ride (the cabin is about to accelerate: a 7 deg false correction was
   measured there), only at its end.

Effect over seeds 1001-1020: S08 15 -> 20 passes, S13 15 -> 19, S11 7 -> 18 (with ADR-0034), S07 12 -> 14; no
scenario lost a seed. The figures are in `docs/results.md`.

## ADR-0034 · Simulated anchors are marks on the estimated map; the reference placement uses level keyframes

The audit (AUD-004) found that the S07/S11 anchors were built from the ground-truth placement of each floor
(a 4-DoF fit of its keyframes to the truth) plus 2 cm of noise: the fusion received the answer. `make_anchors` now
simulates a user marking corners on each floor's cloud. Each physical corner is expressed relative to the keyframe of
that floor that saw it from closest and carried into the map by that keyframe's *estimated* pose, so the map's own
distortion is in the mark. Marking error: 5 cm. A corner no keyframe of a floor saw within 6 m is not marked. The
ground truth only says which physical corner is clicked, which the user knows. The marked corners are those a user
would pick: the elevator door and shaft, the stairwell in S11 and the four inner corners of the outer walls. S07
also reports the elevator shaft alone (`elevator_anchors_only_*`) and S11 the transitions alone (`without_anchors_*`).

Two defects surfaced on the way:

- `AnchorFactor` used the marking sigma for the difference of two marks, each with that error: the chi-square of a
  correct set doubled and GNC rejected it as an outlier (an elevator anchor set with residual 6.7 against 4 expected).
  The noise of the difference is sqrt(2)*sigma.
- The reference placement of a floor (`floor_frame_in_building`) fitted every keyframe of the floor map, including
  those recorded in an elevator cabin or on a stair before the change of floor was noticed. After an unobservable
  ride those keyframes are metres from the level, and they moved the reference height of S07's second floor
  0.17 m. The fit now uses the keyframes that were on the floor's level. Mislabelled keyframes are still measured,
  by `floor_accuracy` and the collapse rate.

## ADR-0035 · Multi-seed acceptance; the floor-accuracy metric

The thresholds of spec 12.4 are unchanged and every push runs S01-S14 on seed 42 with all of them. The audit
showed that one seed is not representative (AUD-026), so the nightly job runs every scenario on seeds 1001-1020
(`scripts/run_seeds.py`, one thread, bit-exact) and publishes the pass rate, mean, deviation and worst value of
every criterion with each failure and its seed (`docs/results.md`). The nightly fails when a scenario passes on
fewer seeds than the rate recorded in `docs/seeds_baseline.json`, or when the ATE of a real-data run rises more
than 10 % above `docs/real_data_baseline.json` (spec 12.6). That is a regression gate, not a claim that the
remaining failures are acceptable: `docs/results.md` lists each one with its seed and the criterion it failed.

`floor_accuracy` (S09, at least 0.95) ignores the keyframes within 2 s of a change of the true floor label: the
manager needs a moment to notice that a transition began or ended. That exclusion was undocumented (AUD-005). The
metric without it, `floor_accuracy_all`, is now reported next to it. On seed 42 both are 1.00 in S09. Keyframes whose
true floor is "in transition" count as correct on either floor (ADR-0025).

## ADR-0036 · Licenses of transitive libraries and of optional tools

The audit (AUD-014) listed libraries that `libstrataslam_core.so` loads without a row in `THIRD_PARTY.md`: Boost,
TBB, METIS, BLAS/LAPACK/ATLAS, plus OpenCV's system dependencies. They now have rows with status `transitive`, and
`scripts/license_audit.py --ldd <artifact>` checks every library the built core loads against the registry (CI
`core` job). For those libraries only, three permissive licenses equivalent to the allowed ones are accepted:
BSL-1.0 (Boost), Zlib and X11. The GCC runtime (libstdc++, libgcc_s, libgomp, libgfortran, under the GCC Runtime
Library Exception) and glibc are toolchain, not tracked. matplotlib (PSF-based license) is accepted only as an
optional plotting tool (`pip install strataslam_tools[plot]`), never linked nor distributed. The `planned` rows
(ONNX Runtime, XFeat, scipy) were removed because nothing uses them (AUD-015).

## ADR-0037 · clang-tidy configuration

`.clang-tidy` enables `bugprone-*`, `performance-*` and `clang-analyzer-*` as errors on the core (CI job `lint-cpp`,
zero warnings). Three checks are configured off, with reasons. `bugprone-easily-swappable-parameters` is an
API-design heuristic. `performance-enum-size` would change the public ABI of enums that are never stored in bulk.
The integer-to-floating-point part of `bugprone-narrowing-conversions` is off because nanosecond timestamps times
1e-9 and counts in means are intended throughout the numeric code. Floating-to-integer and unsigned-to-signed
conversions are still checked, and were made explicit. The 87 findings of the first run were fixed. Among them,
`solvePnPRefineLM` failures now restore the RANSAC pose instead of keeping a half-modified one.

## ADR-0038 · Validation messages in English

The specification gives Spanish examples for the validator (8.2) while it asks for English code and API
documentation (3.8); the messages were Spanish and the user guide quoted them inside English text (AUD-023). They are
English now (`config error: sensors.camra: unknown key; did you mean "camera"?`), like every log of the node.

## ADR-0039 · Point clouds are written as PCD by default

`strataslam export` and `strataslam fuse` write binary PCD (`fused/global_cloud.pcd`) instead of the PLY of spec 7.3
(AUD-009). PCD is the format of PCL and of the ROS tools (`pcl_ros`, RViz's loaders); PLY stays available with
`strataslam export --format ply` (the per-floor clouds; `fuse` writes the global cloud as PCD only, corrected after the
2026-11-04 audit, A6-09, which found this ADR claiming `fuse --format ply`). Open3D reads both (`test_cloud_compat.py`).

## ADR-0040 · Layer 3 of the floor gate is graph membership

The third layer of the floor gate re-compared the floor labels that layer 2 had just compared, so it could not be
reached by any test and removing it went unnoticed (AUD-001, mutant M2). It is now a check of what a factor
actually joins: `FloorGraph::add_loop` refuses a loop whose endpoints are not both nodes of that graph, whatever the
labels say. Test: `BackendGating.Layer3FloorGraphRefusesAFactorToANodeItDoesNotHold`; the mutant is now killed.
Likewise the 30-inlier PnP threshold of a visual loop (spec 9.7) moved into `verify_loop_pnp` with its own test
(AUD-025, mutant M13 killed).

The fusion ablation (spec 12.5) gained synthetic floor graphs with an exact truth
(`strataslam_fusion_ablation_synthetic`), because S07/S11 never exercise the differences between the formulations
(AUD-027). Cases: two floors turned by about 180 deg, ten chained floors, two sparse anchors. Without GNC, the
`euler` formulation, which does not wrap the yaw residual, fails at the wrap: 38 deg mean and 98 deg worst rotation
error, against 0.28 deg for `lie4` and 0.18 deg for `se3soft`. With GNC it survives by rejecting the constraint
across the wrap. In the other synthetic cases the three agree to within noise. On S11 with the realistic anchors of
ADR-0034 (seeds 2001-2020), `lie4` has the lowest mean rotation error: 0.19 deg against 0.69 (`se3soft`) and 0.75
(`euler`). The translation differences are within one standard deviation, and on S07 the three agree.
`docs/results.md` has the tables.

## ADR-0041 · Repository layout for colcon

The development superbuild was the repository root's `CMakeLists.txt`, so colcon treated the cloned repository as one
CMake package and built neither the node, nor the messages, nor the command line (AUD-002). It lives in `superbuild/`
now (`cmake -S superbuild -B build`), and `superbuild/` carries a `COLCON_IGNORE`. The packages that
colcon builds had their own gaps, all found by running the install guide in clean containers
(`scripts/check_install.sh`):

- `strataslam_tools` failed with `--symlink-install`.
- The `strataslam` command was never installed.
- `colcon test` ran no tool test.
- The simulator's tests were not built standalone.

`scripts/install_deps.sh` is the single list of system packages for the guide, the CI and the container checks. That
includes Boost, METIS, SuiteSparse and the placeholder that Ubuntu's `libgtsam-dev` needs (ADR-0007, AUD-003).

## ADR-0042 · Developer traces go through the Logger; `multifloor.enabled` is honoured

The core printed its debug traces with `fprintf(stderr)` when `STRATASLAM_DEBUG_*` was set (AUD-023). `debug_channel()`
reads each variable once and the traces go to the Logger at Debug level. In the node that is rclcpp's debug level
(`--ros-args --log-level strataslam_node:=debug`), in the simulator stderr. Every ROS callback, service and the
offline reader run inside a guard that logs an exception and drops the message instead of letting it reach the
executor.

`multifloor.enabled: false` was parsed but ignored. It now keeps a single level: the floor manager never runs, which
is what an outdoor drive with slopes needs (KITTI). Test: `Scenario.MultifloorDisabledKeepsOneFloor`. A tracking loss
that relocalization could not place still opened a new floor by the other path (the unobservable change): it is now
a session of the only level, as with height sensors (`Scenario.MultifloorDisabledKeepsOneFloorThroughAnUnrelocalizedLoss`;
the Tiago corridor with its camera alone: 11 unplaced sessions kept on the level, one floor, where it opened six).

## ADR-0043 · The external odometry is the motion prior of the camera tracking

`external_odometry` was parsed, and `auto` chose it as the odometry whenever it was enabled, but `add_odom()` was
empty and no frontend used it: with it enabled, nothing tracked the motion. It is now what a wheeled robot needs
from it: the prior of the camera tracking. The node reads it from TF (`frame: odom`, the transform `odom ->
base_frame` that the wheel odometry of most ROS robots publishes) or from a `nav_msgs/Odometry` topic; the core
keeps its last seconds and interpolates it at each camera frame. The visual frontend predicts the frame with the
odometry's increment instead of a constant velocity, and when the frame cannot be tracked it follows the increment
(a degraded pose, which the backend weighs less) and restarts its local map there: the loss never reaches the
pipeline, so it opens no new session and no floor. A camera frame waits for the odometry to cover its stamp (wheel
odometry trails the camera by a fraction of a second; at most 0.5 s), in arrival order, so a bag gives the same
result run after run. It is not an odometry source: `odometry_from: external` is an error, `auto` never picks it,
and with LiDAR odometry it is ignored with a warning (the LiDAR does not lose the motion).

The odometry also vetoes the camera: a tracked frame whose motion differs from the odometry's by more than 2 cm
plus 10 % of the step, or by more than 1 degree, is a wrong PnP solution and the odometry carries it (the local map
stays: only that solution was wrong). The bounds are about what wheel odometry can err in one frame plus the PnP
noise, not fitted to a bag.

Measured. Scenario S14 (S12's one-second camera blackout, with the simulator's wheel odometry): one session instead
of a second one reconnected by a loop, ATE 0.016 m (S12: 0.022 m). PAL Tiago corridor, camera only (wheel odometry
in TF at 15 Hz, 0.45 m off the LiDAR trajectory after 100 m), against the LiDAR map:

| | losses | floors | xy RMSE | largest z error |
| --- | --- | --- | --- | --- |
| camera | 24 | 6 | (one per floor) | 13 m (false ramps) |
| + wheel odometry as prior | 0 | 3 | 3.4 m | 10.8 m |
| + the veto and the IMU's gravity (ADR-0044) | 0 | 1 | 1.1 m | 0.43 m |

Without the veto the camera's roll and pitch went to -32 and -36 degrees in the corridor (the LiDAR measures under
2), which turned the forward motion into a climb; the IMU bounds them (ADR-0044) and the veto removes the wrong
solutions that remain.

## ADR-0044 · The IMU is used whatever its mounting; on a ground robot, for gravity

The PAL Tiago's base IMU is mounted upside down and the TF does not say so: at rest it reads -10.2 m/s^2 on its z, and
its gyroscope turns the opposite way to the wheels (correlation -0.97). Every use of the IMU took the TF and the ROS
sign convention for granted, so enabling it would have taken down for up. The mounting is now learned from the data
(`ImuMount`): the gyroscope is paired with the rotation the odometry measures, summed over windows of about a second
(where the turn stands out of the per-frame noise and a small time offset does not matter), and Wahba's problem gives
the rotation IMU -> base, the TF filling in only what the motion does not show (a ground robot only turns about the
vertical). With that rotation, gravity gives the accelerometer's sign convention and its scale. At start, on a ground
robot, gravity through the TF must point up within 30 degrees; if it does not, the IMU waits until the mounting is
learned (the robot must turn, 180 degrees in all). With a right TF the learned mounting only confirms it. On the
Tiago: learned from 182 degrees of turning, 179.6 degrees from the TF, gravity scaled by 0.965.

Gravity (`GravityTracker`, a Mahony filter on the up direction) is carried by the gyroscope and corrected by the
accelerometer with a 10 s time constant, so that the robot's own horizontal accelerations (which barely change the
magnitude of the specific force) do not tilt it; its integral term estimates the gyroscope bias, which a long time
constant would otherwise turn into a fixed tilt (the simulator's 0.002 rad/s gave 1.1 degrees). If the body was at
rest during the first second the bias is the gyroscope's mean there; if not, gravity is used only after three time
constants. The camera tracking's roll and pitch are bounded by it, not replaced: within 2 degrees (about the error of
an IMU on a moving body: 1.0 degrees mean in S06, walking) they are the tracking's own, beyond they are brought back
to the bound. Imposing gravity on every frame degraded good tracking (S09: ATE 0.011 -> 0.134 m; S06 broke); bounded,
the scenarios are unchanged. Frames that the camera did not measure (lost, or vetoed by the wheel odometry, ADR-0043)
take the IMU's attitude.

The vertical acceleration (elevators, ADR-0032) is a separate use, `imu.floor_changes` (default true): on a ground
robot's vibrating base it still produced false elevators, so `tiago_camera_only.yaml` turns it off and uses the IMU
for gravity only. Tests: `ImuMount.*` (a right TF, a driver with gravity pointing down, an upside-down mounting
missing from the TF, no turning) and `GravityTracker.FollowsATiltAndIgnoresTheRobotsOwnAcceleration`.

## ADR-0045 · Three level modes: floors, single, planar

`multifloor.enabled: false` kept one level but in 3D: a run that went down a ramp kept its heights, which is what a
level with slopes needs and not what a flat floor does, where every bit of height is drift. `multifloor.mode` now
says it: `floors` (each level its own map, the default), `single` (one map in 3D, the former `enabled: false`, which
still parses as it) and `planar`. In `planar` every frontend pose is moved onto the plane of the floor before the
pipeline sees it (x, y and heading kept, the height where the run started, roll and pitch from the IMU's gravity or
level), the camera tracking's own tilt is bounded by that up direction (ADR-0044), and every keyframe gets a height
prior (1 cm) and an attitude prior (0.01 rad) in its floor graph, so that loop closures, which are measured in six
degrees of freedom, cannot lift the map off the plane. It is the user's statement that the floor is flat, like
`floor_height_prior`: a real ramp is flattened and what is seen from it lands at the wrong height, so it is never the
default and it needs `robot.platform: ground`.

Measured on a PAL Tiago corridor recording, against its LiDAR map in 3D: the camera with wheel odometry and IMU comes
closer to it in xy and much closer in z; the LiDAR profile keeps its xy trajectory to the centimetre and becomes flat. A
Summit XL recording in the default mode is unchanged (keyframes identical). Tests: `Rules.LevelModes`,
`Scenario.PlanarKeepsTheBaseOnOnePlane` (S02 on a ground robot: every keyframe within 3 cm of the plane and 1 degree of
level, the scenario's criteria met).


## ADR-0046 · Scenario ATE: per floor, with a coverage requirement; criteria read values by name

The scenarios' ATE (`measure` in `strataslam_sim/src/scenarios.cpp`) aligns each floor of the map on its own (SE(3)
Umeyama) and pools the residuals over keyframes. Before fusion every floor has its own frame (`floor_<k>`, section 7
of the spec): there is no common frame to align them in, so the per-floor alignment is what the online map can be
measured in. Where the floors are placed relative to each other is measured separately: the floor height error, and
the 4-DoF fusion error of S07/S11.

The 2026-11-04 audit (AUD-005) showed what that hides: the ATE only sees keyframes that ended in the map. A run that
opened a transition and never closed it left 307 of its 328 keyframes out of the map (S02/S10, seed 7017) and reported
the best ATE of the 20 seeds. Every criterion that checks an ATE now also requires `map_coverage >= 0.90`: the fraction
of the keyframes taken on a floor (not mid-climb, which have no floor, ADR-0025) that ended in the map. Across S01-S14
with the default seed it is 1.000; in that run it is 0.064, and the scenario fails.

The same audit (AUD-004) found that S10's "no worse than the best single modality" read the ATE of the isolated runs
as `report.values.at(1)`, which is `floor_accuracy_all` (always about 1), so the criterion could not fail and the
published `ate_camera_only_m`/`ate_lidar_only_m` were not ATEs. Values are now looked up by name
(`report_value`, which throws on a missing name).

## ADR-0047 · Image files are read without OpenCV's imgcodecs

On Ubuntu, `libopencv_imgcodecs` loads GDAL, and with it poppler, jbig and rttopo (GPL): every process that links it
carries GPL code (audit AUD-002: `strataslam_tum_run` and `strataslam_vocab_train`, 146 libraries, 113 of them not
registered). The core never needed it; only those two tools read image files. They now use `strataslam::image_io`, a
small static library next to the core (`io/image_io.hpp`): PNG through libpng (8 and 16 bit; colour converted to
gray by libpng with the weights 0.299/0.587, as OpenCV's `IMREAD_GRAYSCALE` asked it to), JPEG through libjpeg, and
binary 8-bit PGM. No package asks OpenCV for imgcodecs any more, and `strataslam_ros` no longer depends on OpenCV.

Measured: the two tools load 36 libraries, none of GDAL/poppler/jbig/rttopo; the 8931 images of TUM fr1/xyz and
fr2/xyz decode byte for byte as `cv::imread` decoded them, and the fr1 trajectory is identical to the previous
binary's. libpng (libpng-2.0) and libjpeg-turbo (IJG, BSD-3, Zlib) are permissive but not on the specification's
allowed list; ADR-0051 accepts them (stb_image, MIT, was the alternative within the list). Tests: `ImageIo.*`.

## ADR-0048 · The LiDAR registration gives the same bits with any number of threads

Spec 12.9 asks for bit-identical runs with one thread and differences below 1e-6 m with several. The audit
(AUD-014) measured 5.3 mm between two 6-thread runs of S11 and 7.9 um on the Tiago bag; `threads: 0`, the default,
uses half the machine's cores, so results also changed from one computer to another. The only parallel code is
small_gicp's, and two of its OpenMP helpers hand out work dynamically (`schedule(guided)`): the reduction of the
GICP normal equations sums each thread's share in the order threads took them, and the parallel voxel grid writes
its output in the order blocks finish.

`lidar_frontend.cpp` now builds the same GICP from small_gicp's parts with two changes: the downsampling is the
sequential voxel grid (small_gicp's one-thread path; it is a small part of the time), and the reduction splits the
factors into 16 fixed contiguous chunks summed in chunk order, the threads only choosing who computes a chunk. Normal
estimation stays parallel: each point's is independent of the others. The grouping of every floating-point sum no
longer depends on the threads, so any thread count gives the same bits. Measured: S11 (1000 keyframes, three
floors) with 1, 3 and 6 threads, and twice with 6, writes 2019 identical files. Test:
`Scenario.MultiThreadIsIdenticalToSingleThread` (S02 with 1, 4 and 7 threads, equality, not a tolerance).

## ADR-0049 · Anchors enter every formulation as points

`lie4` received each anchor set as point correspondences (`AnchorFactor`), while `se3soft` and `euler` received one
pose pre-aligned from the set with a heuristic yaw covariance. The 2026-11-04 audit (AUD-016) showed with a mutant
that gave `lie4` that same pose that it then reproduced `euler` seed by seed: the published advantage of `lie4` came
from how the anchors entered, not from the formulation. `se3soft` and `euler` now have the same point residual in their
own parametrization (`ablation::Anchor3Factor`, `ablation::EulerAnchorFactor`; tests `AblationFactors.*`), and the
ablation table is regenerated with it.

Considered and rejected: making anchor sets known inliers of GNC. In S07 seed 7012 GNC drops the building-corner set
when it disagrees with the elevator-shaft set (each floor map is distorted by a few decimetres), and keeping both
improved that seed (0.367 m / 2.54 deg -> 0.255 m / 0.39 deg; S07 17 of 20 instead of 16). But it removes the
protection against a set that is wrong as a whole, which `Fusion.GncRejectsAFalseFiveMeterConstraintAmongThreeCorrectOnes`
requires, and it made S11 seed 7002 fail (0.103 m). S07's remaining failures are translation errors of camera maps
that are themselves distorted; they are open (AUD-008).

## ADR-0050 · Deviations from the development specification, in one place

The 2026-11-04 audit (A13-05, AUD-036) asked for every deviation from the development specification to be stated
with its reason. The specification itself is not part of this repository; this list is the reference.

| Deviation | Why | Where |
| --- | --- | --- |
| The project is called StrataSLAM: packages `strataslam_*`, namespace `strataslam`, topics `/strataslam/...`, command `strataslam`, variables `STRATASLAM_*` (the specification says `easyslam`) | Renamed on 2026-11-04 (name clash). Maps written before still load: the manifest's `easyslam_version` is read as `strataslam_version` | `MapIo.MapsSavedBeforeTheRenameStillLoad` |
| `fusion.odometry_from: external` is an error; the external odometry is the motion prior of the camera tracking | A wheel odometry alone drifts in heading and cannot close loops; as a prior it carries the camera through losses and vetoes wrong tracking | ADR-0043 |
| Two scenarios beyond the twelve of section 12.4: S13 (a gentle ramp, 2.9 deg, slower than the calm speed; criteria: a `Ramp` transition, ATE <= 0.15 m, two floors, floor height error <= 0.25 m) and S14 (S12 with wheel odometry: ATE <= 0.15 m, one floor, one session) | S13 found the gentle-ramp defect of ADR-0021; S14 is the external odometry of ADR-0043. The 0.25 m of S13 is S05's (an elevator measured by the barometer): a 3 m climb over 60 m of ramp is measured as much by the odometry's slow vertical drift as an elevator is by the barometer | ADR-0021, ADR-0043 |
| Anchor sets reach `se3soft` and `euler` as point correspondences, with factors of their own | So that the ablation compares formulations and not how the anchors enter | ADR-0049 |
| The ablation runs in the nightly CI, not in the per-commit CI | S07 and S11 over 20 seeds and three formulations take about an hour | nightly workflow |
| The scenarios' ATE aligns each floor on its own and requires a map coverage of 90 % | Before fusion every floor has its own frame | ADR-0046 |
| No camera presets: the profile is the whole configuration (the specification merges a `preset` into the profile) | A saved map keeps the profile text, which did not hold what the preset filled in; one merge in C++ and another in Python had to agree | ADR-0053 |
| Image files are read with libpng and libjpeg, not OpenCV's imgcodecs | imgcodecs loads GPL code on Ubuntu; libpng and libjpeg are permissive but outside the list of section 3.2 | ADR-0047, ADR-0051 |
| The licence rule of section 3.2 holds for what StrataSLAM builds, includes or redistributes; weak copyleft (LGPL, MPL-2.0) is accepted in system libraries that a dependency's package loads, and libpng-2.0, IJG and Zlib count as permissive | METIS and Spectra arrive inside the GTSAM of ROS 2 Jazzy and Ubuntu, unused; a GTSAM of our own would remove METIS only | ADR-0051, `scripts/license_audit.py` |

## ADR-0051 · Licences: weak copyleft in system libraries, permissive equivalents, Apache-2.0

The 2026-11-04 audit (AUD-001, AUD-002, A2-04) found four libraries that the built artifacts load outside the list of
section 3.2 of the specification (MIT, BSD, Apache-2.0, MPL-2.0 for Eigen only; GPL, LGPL and AGPL forbidden).

- **METIS** (Apache-2.0, with two GKlib files from glibc under LGPL-2.1-or-later) is loaded by
  `libstrataslam_core.so` because libgtsam lists it as needed, on both install paths. StrataSLAM never calls it:
  iSAM2 orders with COLAMD.
- **Spectra** (MPL-2.0) is compiled inside libgtsam (Shonan averaging); StrataSLAM never calls it.
- **libpng** (libpng-2.0) and **libjpeg-turbo** (IJG, BSD-3-Clause, Zlib) read image files since ADR-0047.

**Decision.** The rule of section 3.2 holds for everything StrataSLAM builds, includes, links statically or
redistributes: that code stays MIT, BSD, Apache-2.0 or MPL-2.0 (Eigen). Beyond it:

1. Weak copyleft (LGPL-2.1, LGPL-3.0, MPL-2.0) is accepted only in a library that a dependency's system package loads
   (`transitive`) or compiles in (`embedded`), linked dynamically and never redistributed by this project. The LGPL
   asks that a user can replace the library, which a shared system library already allows; MPL-2.0 binds only the
   files of Spectra.
2. Strong copyleft (GPL, AGPL) and non-commercial terms stay forbidden however a library arrives: that is why
   imgcodecs, which loads GDAL and poppler, was replaced (ADR-0047).
3. libpng-2.0, IJG and Zlib are permissive and compatible with Apache-2.0; they are accepted for any dependency.
4. The project licence is Apache-2.0 (no longer provisional).

**Alternatives rejected.** A GTSAM built with `GTSAM_SUPPORT_NESTED_DISSECTION=OFF` removes METIS but not Spectra,
adds a long build to every install, and conflicts with the `ros-jazzy-gtsam` that other ROS 2 packages use.
stb_image (MIT) instead of libpng/libjpeg: its author warns that it is not hardened against malformed files, and the
two system libraries are maintained.

**Consequence.** Whoever distributes binaries that include these libraries (a Docker image, a static build) must
meet the LGPL for METIS: offer its source, which Ubuntu's source package does. `scripts/license_audit.py` applies the
rule (`WEAK_COPYLEFT` only for `transitive` and `embedded` rows; `FORBIDDEN_PATTERNS` for every row), with tests in
`strataslam_tools/tests/test_license_audit.py`.

## ADR-0052 · TF: map above the floors, and `output.publish_tf`

The node published `floor_<k> -> odom` and nothing above it: `robot.map_frame` was only the header of `floor_state`, so
RViz with the fixed frame `map` could not place the floors. And with a localizer that owns `map -> odom` (AMCL in the
Summit simulation with EasyNav), `odom` had two parents and TF kept the localizer's: the floors hung loose.

**Decision.** As other SLAM stacks do (slam_toolbox, Cartographer, RTAB-Map publish `map -> odom`), the node owns the
frames above the robot's odometry, REP-105: `map -> floor_<k> -> odom -> base_frame`. `map` is the first floor; every
other floor hangs from it where the odometry entered it (height included), which `strataslam fuse` refines offline.
`output.publish_tf: false` (RTAB-Map's `publish_tf`, Cartographer's `publish_to_tf`) leaves `map` and `odom` to another
node: the node then publishes only its own branch `floor_<k> -> strataslam_odom`. The node warns, once, when `odom` has a
parent that is not one of its floors, and says which option to set; it does not change what it publishes on its own
(none of those stacks anchors itself to another node's `map`: two maps that need not agree would be overlaid).
With `publish_tf: false` the branch is left apart from `map` on purpose: the only place to join it without a second
parent is under `odom`, and a world frame (`floor_<k>`) hanging from a drifting one is against REP-105; RViz shows it
from the fixed frame `floor_0`.

**Tests.** `strataslam_ros/test/test_tf_tree.py`: `map -> floor_0` in both trees, the warning with a localizer publishing
`map -> odom`, and with `publish_tf: false` nothing on `map`, `odom` or the robot's frames.

## ADR-0053 · The profile is the whole configuration: no camera presets

Camera presets (`camera: {preset: realsense_d435i}`, files in `strataslam_ros/presets/`, ADR-0001) filled in a camera's
topics, depth range and IMU noise, merged under the profile's own values.

**Why they go.** (1) A saved map keeps the profile's text (`profile.yaml`), and that text did not hold what the preset
filled in: a map did not say with which topics, range and IMU noise it was made, and a later change of the preset
changed what an old profile meant. (2) The merge, with its rules for the IMU (an `imu:` section present took the
preset's IMU unless `noise_preset` said otherwise), was written twice, in the C++ loader and in the doctor's Python,
and both had to agree. (3) The launch, the doctor, the bag exporter and the tests each found the preset folder. (4)
Since the generic profiles became templates with every option (2026-11-05), what a preset said can be read in the
profile itself.

**Decision.** The profile is the whole configuration. The tested cameras' values are written in the example profiles
and listed with their drivers in `docs/user/profiles.md`. `preset:` and `noise_preset:` are removed keys: a profile
that has them is refused with what to write instead (not "unknown key"), so that no old profile runs silently with other
values. Without `imu.noise` the nominal defaults are used. `LoadOptions` and the `preset_dir` parameter of the node and
of `validate_profile` are gone; `strataslam imu-noise` prints the `sensors.imu.noise` block.

**Cost.** The D435i's values are written in every template that uses it (four since ADR-0056). Tests:
`Rules.PresetKeysOfOldProfilesSayWhatToWriteInstead`, `Rules.TheImuNoiseIsTheProfilesOrTheNominalDefaults`,
`Rules.ACameraNeedsItsThreeTopics`, and the template tests (`Profiles.*`).

## ADR-0054 · A visual vocabulary ships with the package (`fusion.vocabulary: default`)

Camera loop closures need a vocabulary, and none was shipped: a camera profile run as documented closed no loop (a
Tiago corridor recording), with one warning at start-up.

**Decision.** `strataslam_ros/vocabularies/tum_rgbd.bin` (9964 words, 527 kB) is trained with `strataslam vocab train`
on every fifth colour image of TUM RGB-D fr1/xyz and fr2/xyz (892 images of indoor offices). `fusion.vocabulary:
default` (or `vocabulary:=default`) names it; the example profiles with a camera use it. It is derived data of images
under CC BY 4.0, which allows redistribution with attribution: the attribution and the changes are in
`strataslam_ros/vocabularies/README.md` and `THIRD_PARTY.md`. `scripts/train_default_vocabulary.sh` rebuilds it byte for
byte: `strataslam_vocab_train` now reads the images in name order (the order of a directory depends on the file
system, and the k-means, with its fixed seed, starts from the descriptors in the order they come).

**Limits.** Offices are close to most indoor robots' rooms and corridors, not to warehouses or outdoors: a vocabulary of
one's own environment is documented as the better choice there. A forward camera still closes no loop on a route that
only comes back the other way (troubleshooting).

**Tests.** `Rules.TheVocabularyComesFromTheProfileRelativeToItsFolder` (`default` is a name, not a path);
`test_node_with_profiles.py` loads it from a profile (`vocabularies/tum_rgbd.bin (9964 words, from the profile)`).

## ADR-0055 · The C++ code is formatted by `.clang-format`, and CI checks it

`.clang-format` (Google style, 100 columns, the line length of the Python code too) existed but had never been applied
(audit AUD-097). It is applied to every C++ file in one commit of its own, listed in `.git-blame-ignore-revs` so that
`git blame` skips it, and the CI job `format-cpp` fails on any file it would change. The version is pinned
(clang-format 18, Ubuntu 24.04's): another version can format the same file differently. The commit changes no
behaviour: the build has no new warning, the unit and ROS tests pass, and S01, S07 and S11 give the same values bit
for bit before and after (seed 42, one thread).

## ADR-0056 · One template per kind of robot

The generic profiles were named after a camera or a mix (`handheld_rgbd`, `lidar_only`, `combined_aerial`), and
`lidar_only` also had an IMU and a barometer, so none started a ground robot with a camera, or with its LiDAR alone. The
templates are now one per kind of robot, named `<platform>_<sensors>`: `ground_camera` (with the wheel odometry as the
motion prior, TF `odom -> base_link`), `ground_lidar`, `ground_lidar_camera_imu` (LiDAR odometry, camera and LiDAR loop
closures, IMU for gravity only: ADR-0032), `handheld_camera_imu` and `aerial_lidar_camera_imu`; `handheld_oak_d_lite`
stayed as the example of another camera (removed later, like the robot profiles: its values are in
`docs/user/profiles.md`). Nothing was released with the old names, so they are not kept as aliases.
Every template holds every option (`Profiles.TheTemplatesHoldEveryOption`) and stays valid when any commented option
is uncommented; `external_odometry.topic` and `.frame` are alternatives, so uncommenting one comments out the other.
Each template runs the node on a simulator bag (`test_node_with_profiles.py`); the bag exporter writes the wheel
odometry when the profile enables it (TF, or `nav_msgs/Odometry` on its topic).

## ADR-0057 · LiDAR loops: the residual is judged against the scan's own

`loop_max_mean_error` (0.12) is the GICP residual per inlier, whose scale depends on the sensor, the voxel and the
scene. Outdoors it rejected nearly every right loop (ADR-0022): on KITTI right revisits registered with fitness 0.99
and residuals of 0.10-0.44. A right registration of the same scan sets the scale: the current keyframe against the
submap of its predecessors (as many keyframes as the loop submap), from their graph poses.

- A loop is accepted when the residual is under `loop_max_mean_error`, as before, or at most `loop_max_error_ratio`
  (4) times that reference. The reference is computed only for a candidate that passes fitness and degeneracy, once
  per keyframe.
- No indoor/outdoor setting in the profile: the residual depends on the sensor and the scene, not on a label, and the
  reference measures it on each scan.
- **Evidence.** On the KITTI bags with ground truth the right loops have a ratio of 0.4-2.9 (a few up to 8.6, still
  rejected) and every wrong candidate (repeated straight streets) 6.8 or more, and degenerate too. ATE improves where
  loops were missing (KITTI 07: 0.81 -> 0.41 m) and is unchanged elsewhere. Indoors (Summit, Tiago) 3-17 times more
  loops are accepted, with the same floors, each within 0.2 m of the distance the map already gave its keyframes; the
  simulated scenarios are unchanged.
- **Limits.** Without ground truth single loops cannot be labelled; a place that repeats with the same geometry (a car
  park of identical bays) can still give a low ratio, so fitness and the degeneracy check stay in front.

## ADR-0058 · The IMU's heading on a ground robot comes from its accelerations; its gravity bounds the LiDAR

A LiDAR odometry's pitch drifts, and on a long drive a degree of pitch is a climb of a metre per 60 m: on a ground
robot that is a false floor over the same ground. The IMU's gravity can bound it, but only the visual frontend used
it. On a ground robot there is a catch: its turns are all about the vertical, so learning the IMU's mounting from them
leaves its heading about the vertical free, and a TF with the IMU turned (a driver reading x and y backwards, for
example) reverses the sign of every slope the IMU reports.

- The LiDAR frontend keeps the base's roll and pitch within `max_tilt_error_deg` (1 deg) of the IMU's gravity
  (`GravityTracker`), as the visual frontend does with its own bound (2 deg); within it they are the registration's.
- `ImuMount` also pairs, over the same 1 s windows, the base's acceleration by the odometry (dv/dt + w x v in the base
  frame, the velocity at the window's edges a mean of the last 5 frames: differentiated per frame, the registration's
  jitter is ten times the signal) with the accelerometer's mean specific force minus gravity. The turn about the
  base's z that best maps one onto the other is the IMU's heading. It is decided once the horizontal acceleration adds
  up to 4 (m/s^2)^2 and the accelerometer explains half of it. An error e of the heading tilts a slope only by
  tilt * sin(e).
- Until the heading is seen, the IMU of a ground robot does not bound the LiDAR (its tilts have no known direction);
  the visual frontend keeps using it as before. The mounting check goes on until then (`imu_learned`), and a mounting
  learned from the turns alone is applied at once, as before, then refined.
- **Evidence.** On the Summit XL's recordings (an IMU whose TF has it turned half around) a false floor disappears and
  the ramps come within a few decimetres of the climb given by the wheel speed times the IMU's pitch; once decided, the
  heading stays near its final value. A 2 deg bound left a spurious step; 1 and 0.5 deg do not.
- **Limits.** A ramp driven before the heading is learned is the LiDAR's alone. A robot that only turns in place never
  shows its heading, and its IMU then stays out of the LiDAR.

## ADR-0059 · Elevator rides the IMU measures while the odometry is lost, or still in the cabin

An elevator ride is the IMU's to measure when the odometry does not see it. The odometry, though, often opens a
transition of its own just before the ride (its drift while walking, a jump as the doors close) and is then lost in
the cabin, or sees the cabin still. The IMU never took such a transition over, and the ride was lost, or closed as a
short ramp; the floor reached was mapped into the one left.

- **Takeover.** An odometry-opened transition is taken by the IMU when its 1 s mean of vertical acceleration passes
  the departure threshold for `imu_depart_s`, it has gained a cabin's speed (0.3 m/s) and the odometry did not follow:
  lost all along, or tracking at less than half that speed (a cabin is still to it), with the IMU smooth as a cabin
  is (`kCabinSpread`: under 0.45 m/s^2 of spread over 1 s; cabins measure 0.1-0.4, stairs and steps, which the
  odometry tracks half-way and whose 1 s means look like a push, 0.5-4.4). What the odometry's transition held until
  the onset ends on the floor it left (`ride_follows`), with any session lost before it; the ride counts from its onset.
- **The ride.** Push and brake are the integrals of the 1 s mean beyond 0.2 m/s^2 (a cruising cabin vibrates by about
  +-0.16), counted from the onset, from the mean of the 5 s before it (the slow bias estimate drifts while walking).
  It ends braked (60 % of the push) and calm for `ride_stop_s`, or when the odometry walks out once the cabin has
  slowed to half its top speed and its last pulse is over (not out of a cabin still moving or braking). A ride that
  never comes back to rest was one pulse: a jolt, or the brake of a ride whose push stayed under the threshold. It is
  dropped once the IMU jolts as steps do for 3 s while the odometry walks (a cabin does not, even when the odometry
  drifts in it), or after 30 m; first, the push is looked for in 60 s of history (an opposite pulse of most of its
  speed before a cabin's calm) and the ride measured from it. A ride whose height is no floor's goes back to the
  odometry. The level it reaches is known to 5 % of the ride (per-level sigma), so a stair back down closes on the
  level it left.
- **The map.** The frontend restarted after the ride is raised by its height, which the manager is told is no motion
  (`odometry_rebased`): the odometry's z is the height again. Left at the height before the ride, a floor reached
  again by the stairs was linked to its keyframes a ride's height off and every loop with them was rejected (scenario
  S15, three floors up by elevator and down the stairs: ATE 3.45 m and no loop, now 0.05 m and 22). The keyframes
  taken in the cabin of such a ride are dropped, as when the odometry is lost there: they have the height it left. A
  restart is turned by what the gyroscope measured while the odometry was blind.
- **The IMU itself.** A mounting learned from the motion turns the gravity tracker's state instead of resetting it
  (reset, a moving body waited tens of seconds for gravity and missed a ride); a heading under 20 deg from the TF keeps
  the TF (the learned heading is that noisy on an IMU that is the base frame).
- **Validation.** Recorded rides come closer to their measured rises and simulated rides, lost before, are measured;
  single-floor recordings are unchanged, and a ground robot's ramps move by decimetres with the tracker turn, both
  ways.
- **Limits.** On the simulator's walks without a ride its IMU's gravity errs by 2-5 deg (0.5-0.9 on real IMUs) and the
  LiDAR's 1 deg bound (ADR-0058) follows it: a simulated walk keeps a false floor of about 2.5 m. Loosening the bound
  or the tracker's gate fixed those walks and lost real rides.

## ADR-0060 · In a confined space the rotation is the gyroscope's

In a space a metre or two across, such as an elevator cabin, a LiDAR registration has little geometry, often reflective
walls and moving doors: as the person turns round in it, or walks in and out, its rotation can go wrong by tens of
degrees within a few scans. After an elevator ride the floor reached was then mapped turned against the one left, live
and in the saved map, with no loop closure to correct it. The gyroscope measures those turns to a fraction of a degree
over a minute. Registering the floors on each other (`floor_stacking`, ADR-0027) does not help: the area explored
around a lift lobby is too small for an unambiguous match.

- **Confined.** A scan whose points lie within `confined_range` (3 m, 95th percentile of their range) sees a confined
  space; it is out of it once it sees twice as far (a half-open door still shows mostly the cabin). 3 m separates a
  cabin (its scans mostly under 2.5 m) from open spaces: corridors, streets and car parks never come under 5.9 m on
  the bags checked, lift lobbies down to about 4 m; a rig laid on the floor can (see Limits).
- **The rotation.** There, with a trusted IMU, the scan's rotation is the gyroscope's turn since the last pose, with
  its heading drift against the odometry over the minute before taken out, projected on the rotations (nothing else
  re-estimates it, and a product of matrices drifts off them); the registration solves the translation only
  (small_gicp's `RestrictDoFFactor`), on a scan sampled twice as finely (a cabin has too few cells of 0.4 m to be
  tracked). A frontend started some scans after its restart is turned by the gyroscope since. For 10 s out of a
  confined space, a registration turned away from the gyroscope by more than 10 deg and half the turn takes the
  gyroscope's rotation: the local map is still the cabin. Elsewhere the gyroscope is not used, and the result is the
  same bit for bit.
- **The gyroscope's record.** Its attitude is kept every 20 ms; a turn asked for past the last record goes on to the
  last sample's attitude. Without it up to 20 ms of turn was lost at every scan, and in a fast turn those add up.
- **The floors.** A confined scan tells the floor manager that its odometry does not observe the vertical
  (`FloorSample::vertical_observed`): in a moving cabin it tracks the cabin, or sees the shaft move through the gaps
  of the door. The altitude is held there and taken up again from where it was held. Lost during a ride once its scans
  are no longer confined (out of the cabin), the frontend restarts turned by the gyroscope instead of waiting for the
  ride's end: its local map is the cabin, it would stay lost, and the ride would not see the walk out.
- **Validation.** Recorded rides whose arrival floor was turned by tens of degrees against the one left now arrive
  close to it; the floor changes are mostly the same, one worse (see Limits). Recordings without a confined space give
  identical maps; the scenarios with an elevator (S11, S15) change by less than a millimetre.
- **Limits.** A confined scan does not always mean an unobserved vertical: a rig laid on the floor gives confined scans
  while its lift is visible, and the IMU can take that lift for a short ride (one sequence, a false floor). Telling them
  apart by the agreement of the odometry's vertical motion with the IMU's fails on glass lifts, whose scans see out. The
  gyroscope's residual heading drift accumulates on long rides (2-3 deg a minute in simulation); estimating it more
  finely (a line over the window, the bias at rest) did not hold on real data. The 3 m range is checked on a few
  platforms only; the exit guard (10 deg, 10 s) and the restart out of the cabin rest on few cases and are the least
  validated parameters.

## ADR-0061 · A degenerate LiDAR registration moves no further than a physical acceleration allows

Where the registration is degenerate (`Degraded`, ADR-0012), the scan's geometry barely constrains one direction, and
along it GICP can slide to a structure that repeats, such as the next flight of a stairwell between identical floors.
Going down such a stairwell in scenario S15 the weak direction is the vertical: in two scans the registration left the
constant-velocity prediction by +0.6 and +0.5 m upwards (about 60 m/s^2), the velocity model took that as a climb at
over 5 m/s and carried it on, and the scans locked onto the flight above. The descent was not measured, the floor
below took the height of the one above, the walk back was not recognised. Pinning the weak direction to the prediction
(`pin_degenerate`) was rejected in ADR-0012: the prediction itself is wrong through a turn.

- **Decision.** When `Degraded` and not pinned, the registration leaves the prediction along the weak direction by at
  most `max_acceleration` x (scan interval)^2: 30 m/s^2, 0.3 m at 10 Hz. A sensor carried by a robot or a person does
  not accelerate at 3 g; a turn (1-2 m/s^2) or a step is taken as registered, and after a gap in the scans the bound
  grows with it. Elsewhere nothing changes. `0` turns it off.
- **Evidence** (seeds 1001-1020, against `c7eaa80`). S15 passes on 20 of 20 seeds (16 before; its failures, like the 3
  of `3fe1a90`, share one signature, and the five looked into were that slide); S11 20 of 20 (19), its fused error
  unchanged on average (0.069 m) and lower at worst (0.101 -> 0.092 m); every other scenario identical. 10 and 20 m/s^2
  also fix S15, but leave a seed of S11 just over its 0.10 m threshold. Recordings without such a slide give identical
  maps; in recorded elevator cabins a few scans are bounded each, with effects downstream both ways.
- **Limits.** The bound acts along the weakest direction only, and only when the registration is `Degraded`; a slide
  slower than the bound, scan after scan, is not stopped. A platform that does accelerate harder (a drone's flip, a
  dropped sensor) needs a larger value.

## ADR-0062 · Per-keyframe clouds are saved in the keyframe's base frame

A map saved each keyframe's cloud (`clouds/<id>.pcd`) as the sensor took it, in the camera's optical frame or the
LiDAR's, but recorded neither that frame nor the sensor's mounting: a reader could not place the clouds, and the
format did not say which frame they were in. With a LiDAR mounted near the base the error went unnoticed; a camera
cloud placed by the keyframe's pose alone lands turned by 90 deg (3 % of its points on the floor's cloud, in S01).
Nothing in StrataSLAM reads those clouds back (the floor and global clouds were always placed with the mounting), so
only other readers of the format were affected.

- **Decision.** The clouds are saved in the keyframe's base frame, so the keyframe's pose places them, and the floor's
  `metadata.yaml` says so: `cloud_frame: base`. A map without the field, written before it, reads as
  `cloud_frame: sensor`, its clouds as they were; any other value is an error. The floor and global clouds are
  computed as before, bit for bit.
- **Not a new format version.** The files and their layout are those of version 1, and a version-1 reader still reads
  every map; it only learns from the new field how to place the per-keyframe clouds. Recording the mounting instead
  would have needed it per keyframe (a camera + LiDAR map can hold clouds of either sensor) and every reader to apply
  it.

## ADR-0063 · The wheel odometry may move a frame above the base

`external_odometry.frame` took only the transforms `odom -> robot.base_frame` themselves. A robot whose odometry moves
a frame above the one the profile names (the Kobuki: `odom -> base_footprint` from the driver, `base_footprint ->
base_link` fixed in the URDF, `base_frame: base_link`) gave the node no odometry at all, and nothing said so:
`strataslam doctor` found a TF path `odom -> base_link` and passed, the node's start-up log said the TF came from the
robot, and the camera tracked on its own. In the simulated Kobuki every tracking loss then opened a session and, with
no relocalization, a floor: three floors in a one-storey house.

- **Decision.** A transform `odom -> X` is the robot's motion when X is the base or one of its ancestors below `odom`
  (followed up the base's parents in TF): it is composed with the fixed chain `X -> base` (looked up at the latest
  time: the robot's own joints). A transform from `odom` to a frame that is not above the base (another robot's, a
  sensor's) is skipped. The start-up log says which chain the odometry comes through.
- **Said when it does not arrive.** After 2 s of camera frames (their time) that went on without any odometry, the node
  warns once, with the frames TF has under the odometry frame, and the camera keeps tracking on its own as before.
- **Not a frame of the profile.** Naming both frames (`frame: odom`, plus the frame the odometry moves) would have put
  in the profile what TF already says.

## ADR-0064 · The map keeps the building as the odometry left it

A map held every floor in its own frame and, of their placement, only each floor's height: the building the live view
shows at the end of a run (every floor where the odometry left it) could not be rebuilt from the saved map, and the only
whole cloud was `strataslam fuse`'s. Fusing with the defaults at save time was considered and set aside: it is not
always better than the odometry (on a recorded map a floor's fused height and its height in the live view
differed, with no ground truth to tell which), and a floor no constraint links it left at the origin, on top of floor 0,
which would read as the building.

- **Decision.** Each floor's `metadata.yaml` records its `placement`: where the odometry left it (the origin of the
  floor frame in the odometry frame, yaw and translation) relative to the lowest floor of the map. `write_map` also
  writes the root `global_cloud.pcd`: the floor clouds placed by it, the building as the live view showed it,
  with the odometry's drift. `strataslam fuse` stays an explicit step and writes `fused/` as before;
  `strataslam export` takes the fused building when there is one, the saved one otherwise.
- **Fusion uses it only where nothing was measured.** A floor that no measured relative pose (a transition tracked
  without a break, a cross-floor match, anchors) links to the root gets a constraint `odometry_placement` to it,
  the weakest of all (0.1 rad, 1 m), and a warning; heights from a barometer, a declared level or a height prior
  still override its height. A floor already linked is not given one, so the placement never counts twice.
- **Not a new format version.** A new optional field and an optional file: version-1 readers ignore them, and maps
  written before them read with no placement (no root cloud, and `fuse` as before).

## ADR-0065 · Closing the live view: reopen, stop and save, or stop without saving

Closing the viewer's window while the SLAM ran offered to reopen it, to close only the viewer while the SLAM went
on, or to stop the SLAM and save the map. Stopping without saving was missing: Ctrl+C always saves, so a false start
or a failed test left a map to delete by hand. Closing a window while the SLAM goes on is rarely what closing it
means, and mapping without a window is launching without `viewer:=true`.

- **Decision.** The question offers to reopen the viewer (also when the question itself is closed), to stop the SLAM
  and save the map, or to stop it without saving. Discarding asks again, with the floors and keyframes that would be
  lost: one wrong click must not throw away an hour of mapping.
- **The node decides what it saves.** The viewer cannot prevent the save, which the node makes as it stops: it calls
  the node's new `~/discard_map`, after which the node does not save when it stops (live or at the end of a bag) and
  logs it. An explicit `~/save_map` still saves. If the node does not answer, stopping saves, which loses nothing.
  Ctrl+C keeps saving.

## ADR-0066 · A planar laser scanner (`lidar.type: 2d`)

Many ground robots carry a planar laser scanner and no 3D LiDAR (a Tiago's base laser, a Kobuki's RPLidar), and v1
refused `type: 2d`: such a robot was mapped by its camera alone. On a Tiago recording (laps around a room with tables,
its base laser's `/scan` at 10 Hz) the camera's map is worse than the odometry it is given (PAL's own laser odometry in
`odom -> base_footprint`): its walls come out doubled.

- **Decision.** `lidar.type: 2d` reads sensor_msgs/LaserScan (each ray a point in the scanner's plane, its time from
  the driver's `time_increment` for the deskew) and goes through the LiDAR frontend, with its keyframes, local map,
  loop verification and graph. Ground robots only: a sweep measures the motion in its plane.
- **Registered in its plane.** GICP solves the sensor's x, y and heading; height, roll and pitch are held at the
  prediction (small_gicp's `RestrictDoFFactor`), so nothing a sweep cannot see is estimated from noise. A sweep is one
  line of points, whose covariances cannot tell a wall's normal from the vertical: for the registration only, it is
  stacked in three copies 10 cm apart along the sensor's z, every wall a vertical strip. The kept clouds are the
  sweep itself. The degeneracy test looks at x and y only (z is the restraint's, not a measurement).
- **Sampling of an indoor map.** Voxels of 5 cm (the scanner's own spacing at a few metres; 0.4 m for a 3D LiDAR),
  correspondences within 0.5 m, a local map within twice the range. A sweep facing an obstacle at arm's length keeps
  some 60 cells: the minimum to track is 30 (100 for a 3D LiDAR). With 100, that recording lost sweeps while the robot
  turned, and the registration that followed converged wrong.
- **Loop closures.** A camera's candidates are verified and refined by the scans (`auto`), their guess put in the scan's
  plane first: the camera's estimate has centimetres and tenths of a degree out of it, which the registration would hold
  and the graph's consistency check refused (the right loop of that recording was refused until then). Without a camera,
  Scan Context on the sweeps (`lidar`).
- **Result** (the room recording, one thread; no ground truth: the consistency of the walls, cells of 5 cm the sweeps
  occupy placed by each trajectory, fewer is sharper): the scan, alone or with the camera, is sharper than PAL's laser
  odometry, and that much sharper than the camera alone; the scan alone closes many more loops than with the camera's
  candidates. The camera-only and 3D LiDAR runs are unchanged to the bit (on the room recording and on a Tiago corridor
  recording).
- **Not done.** The wheel odometry is not the scan's prediction (constant velocity, as for a 3D LiDAR): in a long
  corridor a sweep is degenerate along it, and only the bound on the acceleration keeps the registration there.

## ADR-0067 · An occupancy grid per floor for navigation (`strataslam export --format grid`)

A map gave point clouds only, and a ground robot that navigates with nav2 needs an occupancy grid: with a planar
scanner (ADR-0066) the cloud is a thin slice that a planner cannot use as it is, and a 3D cloud has the floor and the
ceiling in it.

- **Decision.** `strataslam export --format grid` writes one grid per floor, `export/floor_<k>.pgm` and `.yaml` in
  nav2 map_server's trinary format, in the frame of that floor's cloud. Offline, from what the map keeps: the
  keyframes' poses and their clouds (in the base frame, ADR-0062). Nothing changes in the node or the map format.
- **Obstacles: a band of heights above the base.** A point is an obstacle when it lies between `--min-height` and
  `--max-height` above the base of the keyframe that saw it (0.05-2.0 m by default: above the floor, below a lamp),
  measured from that keyframe so that a floor whose height drifted keeps its obstacles. A planar scanner's sweep is
  inside the band (0.09 m on the Tiago); a 3D LiDAR's or a camera's cloud is cut to it.
- **Free space: the rays from the sensor, in layers.** A ray goes from the sensor (its position in the base frame is in
  the floor's metadata, ADR-0068) to its point, and clears at each step the layer of 0.1 m it is at: the scan passing
  under a table at 0.3 m and the camera's rays passing over it to the wall do not clear the table top the camera saw
  (with one layer for the whole band, a room's tables came out free). Rays to points outside the band clear the layers
  they cross. A cell counts once per keyframe; one that a keyframe saw as an obstacle is not also free for it (rays
  grazing a wall cross its other cells). In each layer a cell is as dark as the fraction of its observations that hit it
  (a person who walked by leaves it free); the cell is the darkest of its layers, unknown where none was observed. A map
  written before the sensors' positions has its rays start at the base, horizontal at each point's height: right for a
  planar scanner, an approximation for a 3D sensor.
- **Refused:** a map written before `cloud_frame`, whose clouds are in a sensor frame it does not place.
- **Result.** A Tiago's room with the scanner alone: the walls and the legs of the tables, in under a second; with the
  camera's depth (ADR-0068) the table tops too, in seconds; a Tiago corridor (3D LiDAR and camera): corridors and
  doorways. Not loaded in nav2 in these tests.

## ADR-0068 · A planar scanner with a camera maps in 3D; a camera's map has its colours

With a planar scanner (ADR-0066) the scan tracks and the camera only proposed loop closures: the map was the scan's
slice at 9 cm, the camera's depth was thrown away, and `colorize_cloud` coloured the few slice points the camera saw.
With camera odometry `colorize_cloud` did nothing at all: the map had no colour. On the Tiago's room recording
(ADR-0066) the camera's depth placed by the scan's poses is the room in 3D with straight walls, where the camera's own
poses fan them out (an offline composition first, to check that it was worth it).

- **Decision: a second cloud per keyframe.** With a planar scanner and a camera, each keyframe keeps, beside its scan,
  the camera's depth (every 8th pixel, as a camera keyframe's cloud) in its base frame and with its pixels' colours:
  `depth_clouds/<id>.pcd`, an optional folder of the map. The scan stays the keyframe's cloud for the loop verification
  and Scan Context; the floor and global clouds, the live view and the grid take both. Nothing in the tracking or the
  graph changes: the keyframes and edges of that recording are the same to the bit with it.
- **The image nearest in time, moved to it.** The camera's stamps can run ahead of the scanner's (100 ms on the TIAGo):
  the newest image was within 60 ms of a sweep for few keyframes. The frames of the last half second are kept and the
  nearest one within 150 ms is taken (most keyframes); the keyframe's base is moved to its time along the motion of the
  last scan interval (at 0.5 rad/s, 50 ms is 1.4 deg, 12 cm on a wall 5 m away). The loop candidates keep their pairing
  (the newest image within 60 ms), so that the 3D LiDAR mode does not change. Composed offline, the walls are slightly
  sharper with the camera's stamps a little earlier: a profile option for a camera-to-scanner time offset was left for a
  case that needs it.
- **Colours from the pixels.** With camera odometry, every point of a keyframe's depth cloud takes the colour of the
  pixel it came from; a LiDAR's points keep theirs from the image taken with the scan. The per-keyframe clouds are
  saved with their colours too. Points no image saw stay grey.
- **Where the sensors sit.** The floor metadata records `cloud_origin` and `depth_origin`, the sensors' positions in
  the base frame, so that the grid casts its rays from them (ADR-0067). Optional: maps written before read without.
- **Not done.** A 3D LiDAR with a camera keeps its own cloud only (it is 3D already).

## ADR-0069 · The camera's colours: from the images around, and in the live view

With a 3D LiDAR and a camera the saved map was coloured, but only the points inside the camera's field of view at each
keyframe's own instant (about a third of a Tiago corridor recording's cloud), and the live view never showed colours:
the node published the floor cloud as x y z, and the viewer coloured it by floor or by height. It read as
`colorize_cloud` doing nothing.

- **Decision: more views at save time.** Each keyframe's colours from its own image are kept as it is inserted (also
  for the live view). When the map is saved, the points they left grey are coloured from the images of up to 8 other
  keyframes of the floor within 6 m, nearest first, with the final poses. A view colours a point only where it lies
  on the surface that view measured: a valid depth at its pixel within 0.3 m of the point's, and within the camera's
  `depth_max`, so that a view never colours what was hidden from it or where it saw past the point. The own image
  keeps its looser rule (an occlusion test where the depth is valid), as before.
- **Live.** With `colorize_cloud`, `/strataslam/floor_cloud` carries an `rgb` field (PCL's packing, as RViz reads)
  with the own-image colours; the viewer adds a tab **3D: colour** with the first coloured cloud. Without colours
  the message and the viewer are as before.
- **Result.** The keyframes and edges of the Tiago's room recording (camera only, scanner and camera) and of its
  corridor recording (3D LiDAR and camera) are the same to the bit. The corridor's coloured share grew only a little:
  its camera depth has few valid pixels in the corridor, and the LiDAR's points and the camera's depth disagree by
  decimetres even with each keyframe's own image, whatever the time offset, so that the surface test turns most views
  down. That is the recording's camera-LiDAR alignment (the head camera's extrinsic or its depth registration), which
  the test is there to catch; a rule without it would have spread wrong colours. In the room with the scanner nearly all
  of the cloud is coloured (the camera's depth carries its own colours), and the live view received it.
- **Its cost, in the profile.** The images of the other keyframes are those already kept for colouring at save time (a
  whole RGB-D frame per keyframe, about 2 MB at 640x480), and trying them takes time at save. Two options trade colour
  for resources, never the geometry: `fusion.colorize_views` (8; 0: each keyframe's own image only) and
  `fusion.colorize_image_scale` (1.0; 0.5, 0.333, 0.25: the kept images decimated, the intrinsics to match; a keyframe's
  own colours always come from its full image). On the corridor recording, one thread, the same trajectory in all,
  `colorize_image_scale: 0.5` halves the peak memory and keeps every colour, and `colorize_views: 0` (no images kept)
  needs under a third of it and runs faster, with the own images' colours only.

  The defaults keep the colours as they were; a long run is where the memory matters (the images grow with the
  keyframes). ADR-0134 bounds them with `fusion.colorize_memory_mb`.
- **Not done.** A doctor check of the LiDAR-depth agreement (the median distance of the LiDAR's points to the depth
  image), which would have told the misalignment above before mapping.


## ADR-0070 · A ground robot rides an elevator standing still; its IMU bounds the size of a tilt before its heading

A Summit XL with a 3D LiDAR and an IMU rode an elevator one floor up, drove around and rode back down (a recording of a
few minutes, no barometer). With `imu.floor_changes: false`, as its profile had it (ADR-0032), nothing measured the
rides: the LiDAR odometry was lost in the cabin, the session after it relocalized on floor 0, whose elevator lobby looks
the same, and the floor reached was mapped into floor 0. With `floor_changes: true` the IMU measured both rides (the
cabin's pushes and brakes stand out of a still robot's noise), but a recording of the same robot on ramps gained a false
elevator, and the two ramps of each of its ramp recordings merged into one. Three rules for `robot.platform: ground`
(`FloorManagerConfig::ground_platform`), and one for its LiDAR:

- **A cabin carries a ground robot standing still.** The IMU opens a ride, or takes over a transition the odometry
  opened, only while the base has not travelled 0.3 m in the last 2 s (or the odometry is lost). A ride that has not
  braked when the odometry has driven 3 m (deeper than a cabin) was none: it goes back to the odometry. On a ramp
  recording the base's vibration held the 1 s mean off zero, as a cabin's push does, for tens of seconds while it drove
  tens of metres. The travel counted is out of confined spaces: in a cabin a degenerate registration slides while the
  robot stands (with the gyroscope holding its rotation there, ADR-0060, the Summit XL's odometry tracked the cabin and
  slid during a ride, which started the ride late and measured it short).
- **The IMU's calm is a ride's.** A transition waited for the 1 s mean of the vertical acceleration to fall under
  0.1 m/s^2 too, which a driving ground robot's base never does: a ramp measured by the odometry ends by the
  odometry's calm alone, as without the IMU (the second ramp of each bag came back).
- **The LiDAR's tilt, bounded in size.** The IMU's gravity bounds the LiDAR's roll and pitch once the IMU's heading is
  known (ADR-0058). The elevator recording is too short to show it (the accelerometer explained less of the base's
  acceleration than the half needed), and out of the cabin the odometry took degrees of pitch on the level floor: a
  false ramp and a third, false floor. The size of the IMU's tilt (its angle to the base's z axis) does not depend on
  that heading: until the heading is learned, the registration's tilt is kept within it plus `max_tilt_error_deg` (1
  deg), in the direction the registration has it (`SensorFrame::up_tilt_only`).
- **Result** (offline, one thread, Summit profile with `floor_changes: true`): the elevator recording has its two rides
  and no other transition (floor 0, floor 1, back on 0); the ramp recordings keep two ramps each, within a few
  decimetres of the climb by the wheel speed times the IMU's pitch, and the same with `floor_changes: false`. A Tiago
  with its camera and with its scanner and camera: keyframes and edges the same to the bit; the simulator's scenarios
  unchanged (none is a ground robot).
- **The floors' placement.** Floor 1 lies on floor 0 only as the ride's transition places it: no structure aligns
  stacked floors (ADR-0031), and this building's are alike. Its walls lie metres and degrees off floor 0's. Against the
  gyroscope's heading the ride adds little; the rest comes on floor 1, driven once without a loop: the LiDAR odometry
  miscounts a fast turn in place (1 rad/s) by degrees, with either sign from run to run. Turning the restarts in the
  cabin by the gyroscope's turn about the vertical (which the IMU's unknown heading does not change) moved the ride's
  share by as much the other way and was not kept. The robot's wheels, as the LiDAR's prior, bring floor 1 onto floor 0
  (ADR-0071).
- **Limits.** The heading learned from the accelerations stays fragile: on a ramp recording, the run's slightly
  different odometry left it undecided until the second ramp, where the gravity taken out with the odometry's pitch
  turned it tens of degrees off (decided near the end of the recording, no effect on its floors). Leaving the windows on
  a slope out fixed that recording and kept the other from ever deciding it, so it was not done: open work. The ground
  rules rest on one robot's recordings; a robot that drives in a cabin, or one lost while driving, is not covered.

## ADR-0071 · The wheel odometry as the LiDAR's motion prior, when the profile says so

`external_odometry` was the camera tracking's prior only (ADR-0043): with LiDAR odometry it was ignored, on the ground
that a LiDAR does not lose the motion. The Summit XL's elevator recording (ADR-0070) shows where it does: lost in the
cabin (sessions opened and relocalized), out of it with a tilted attitude, and off by degrees on each fast turn in place
(1 rad/s); floor 1, driven once without a loop, ended degrees and metres off the floor below it. Its wheels knew: still
in the cabin, and turning as the gyroscope did.

Other systems let the profile say it, mostly as the registration's initial guess: Cartographer `use_odometry` (its
pose extrapolator; in the graph, `odometry_translation_weight` and `odometry_rotation_weight`, its guide noting that
wheels err most in rotation), RTAB-Map `guess_frame_id`, lidarslam_ros2 `use_odom` (off by default), slam_toolbox
the odometry TF it requires, Autoware's `gyro_odometer` (wheel speed with the IMU's turn rate, the NDT's initial
guess through an EKF); LIO-SAM, FAST-LIO and GLIM have none upstream.

- **The option.** `external_odometry.prior: auto | true | false`. `auto`, the default, is the behaviour before: the
  camera's prior, not a LiDAR's; `true` makes it the LiDAR's too; `false` none. `ResolvedModes::odometry_prior`
  says which; the profile is warned when an enabled odometry is not used, with the setting that uses it.
- **For a LiDAR** it is what it is for the camera. It predicts each scan (the registration's initial guess, instead
  of the constant velocity, which at the start of a turn in place predicts none) and deskews it. A scan the
  registration loses, or with too few points (also before a local map, restarted in a cabin where the LiDAR's minimum
  range leaves little), is carried by it, degraded, and the local map starts again from it: the loss never reaches
  the pipeline, which then opens no session. It vetoes a `Degraded` registration that leaves its motion by more than
  0.1 m plus 20 % of the step, or 3 deg plus 20 % of the turn; a `Good` one is the LiDAR's (wheels slip, and turn
  worst on a skid-steer base). In the node a scan waits for the odometry to cover it, in arrival order with the
  camera frames, as camera frames did (they now wait only when the odometry is their prior).
- **Not done.** No odometry factor in the graph (Cartographer's weights): it needs each robot's noise. The
  gyroscope's turn in place of the wheels' (Autoware's `gyro_odometer`) is left for a robot that needs it.
- **Result** (offline, one thread). The Summit XL's elevator recording with `/robotnik_base_control/odom` and `prior:
  true`: no tracking loss and no session opened (there were several, and still some with the wheels before a local map
  was carried), the same rides, and floor 1's walls on floor 0's for most of their points (under half without the
  wheels; far from the elevator too). Its ramp recordings: nearly the same ramps as without the wheels. The simulated
  Kobuki (Gazebo, 42 m route, ground truth), whose simulated wheels slip on turns (6.3 m off the start at the end of a
  closed route): the scan alone 0.003 m ATE, with those wheels as its prior 0.003 m (and with a real odometry's errors
  added, 0.003 m): the veto leaves a well-registered scan alone. A Tiago with its camera (its odometry `auto`) and with
  its scanner and camera: keyframes and edges the same to the bit.

## ADR-0072 · The accelerometer's offset, measured against the floors; a sensor picked up from a table

> What was mapped before the offset was measured is levelled with it since ADR-0274.

A hand-held rig (a RoboSense Helios on a mast with an OAK-D Lite in front), recorded picked up from a table, on floor 0,
up a staircase, on floor 1, down other stairs to a part of floor 0 already mapped and back to the table, came out as
three floors: the start on the table, floor 1, and floor 0 again as a third floor above the first, with no loop closure.

- **The accelerometer's offset.** Each floor rose with the distance walked, in every direction, with or without the
  camera. On the table the IMU's up was off the floor's normal by the LiDAR (mostly in pitch), and along the walks the
  difference stayed the same, the floor below at the same distance all along: the floors are level, the IMU's gravity is
  not. A BMI270 is specified to +-20 mg of offset: 0.3 m/s^2 is 1.75 deg, and since the IMU bounds the LiDAR's roll and
  pitch (ADR-0058; the start is levelled by it), every metre walked climbs tan(1.75 deg) = 3 cm. Without the IMU the
  floors rose too (the start's attitude is the sensor's, and nothing levels it), so the IMU is right to bound the
  attitude; it needs its offset. `imu.accel_bias: [x, y, z]` (m/s^2, the IMU's own frame) is subtracted from every
  sample before anything reads it. Estimating it online was tried: the IMU's specific force against the gravity turned
  by the gyroscope over 5-40 s windows, which separates an offset fixed in the body from gravity fixed in the world as
  the body turns, gave the lateral components wrong by more than the offset itself (a walk's centripetal accelerations
  in the turns), and an offset learned after the start would need the map re-levelled. So the node measures it and says
  so, and the profile applies it: once a second, the accelerometer's mean over the last 2 s against the normal of the
  floor below the LiDAR (the gravity tracker's up turns an offset round with the gyroscope at each turn), both in the
  base frame; over a minute of scans at all headings (a sloping floor turns with the heading, an offset does not) the
  median is said in the log, with the `accel_bias` it asks for, or that the IMU agrees. It applies nothing: a floor that
  is not level, or a LiDAR mounted off its TF, would read the same. On real hand-held rigs it reads offsets of about a
  degree. Tests:
  `AnAccelerometerOffsetTiltsTheStartAndItsCalibrationLevelsIt`,
  `TheAccelerometerOffsetIsMeasuredAgainstTheFloorAndSaid`,
  `TheAccelerometerBiasIsThreeNumbersInMetresPerSecondSquared`.
- **Picked up from a table (tried, reverted).** Lifted from the table, the rig opened a transition that stayed open
  until the stairs. The keyframes of floor 0's walk still end on floor 0 when the climb closes (they are under half its
  height, ADR-0025), but the walk is out of the map and of the loop closures meanwhile, and floor 1 is measured from the
  table. A plateau under 1 m, lived on 20 s and 10 m by the odometry's calm (a carried IMU never calms) and through 2 s
  flickers, closed such a transition on its floor. It also closed transitions the odometry's drift had opened just
  before an elevator ride, which then started on the floor instead of being taken over by the IMU in the open
  transition, and was measured worse; restricted to a step (the height kept since the first 3 s) and kept out of a ride
  the IMU had taken, it still did, so it was removed. With the offset calibrated, the
  table's lift carried into floor 1 no longer keeps the return from floor 0 (ADR-0073).
- **Result** (offline, one thread). The hand-held rig with the `accel_bias` of its rest on the table against the floor
  (the node's estimate over the run, uncalibrated, close to it; calibrated, it says a fraction of a degree): floor 0
  walked level, stairs up, stairs down back to floor 0: two floors. Recordings without `accel_bias` in their profiles
  are unchanged.
- **Limits.** The offset is said, not applied (ADR-0074 applies it). A hand-held sensor's transition closes only once
  the IMU calms (the person stands) or after `max_transition_s` (ADR-0076 tells a lift from a floor change): the
  hand-held rig's walks are in the map, but out of its loop closures, until then (no loop closure on its return to floor
  0), and in the live view they are a transition's (a rig lifted off the ground, put down and lifted again before a
  ride). Closing it when the sensor rests (5 s calm, odometry and IMU, under 0.5 m travelled, under 1 m from where it
  started) was tried too: it closed where the rig was put down, but the next storey was then placed from the ground, so
  it was removed.

## ADR-0073 · A calibrated IMU's gravity on every keyframe; a level near an existing one is decided by the place

Two defects of the hand-held rig's map (ADR-0072) once its accelerometer was calibrated.

- **A floor bent by the graph.** Floor 0 sank by metres from the table to its far end (degrees), while the odometry had
  it level, and the climb to floor 1 began with a jump. Its graph held a cycle that did not close in height (the two
  staircases): the odometry out, the bridge from the foot of the first stairs to the return (tens of metres through
  floor 1; 0.2 rad and 1 m sigmas) and the loop at the table. The cheapest way to close it was to tilt the chain: a
  systematic bend over hundreds of odometry edges costs almost nothing, and a few degrees over the bridge's lever are
  metres. Nothing in the graph held the attitude: a keyframe got the IMU's gravity only quasi-static
  (`quasi_static_up`), which a walk never is (none of the rig's walking keyframes, nearly all on the table). Holding the
  bridge's roll and pitch (0.035 rad) did not stop it: the chain behind it bent instead. With a calibrated accelerometer
  (`imu.accel_bias` given) a keyframe in motion now takes the accelerometer's mean over the last 2 s as its up, with
  `moving_gravity_sigma` (0.05 rad, against 0.02 at rest); not in a ride the IMU measures, nor on a ground robot before
  its IMU's heading is learned. Not the gravity tracker's up: with an offset it turns the offset round with the
  gyroscope at each turn and brings it back over its time constant, a heading-dependent tilt. And not with an
  uncalibrated accelerometer: with offsets of about a degree (real hand-held rigs) the prior tilts every floor by its
  offset, where the frontend's 1 deg bound leaves the LiDAR room to find the level. Floor 0 stays level and the jump is
  gone.
- **A floor reached again opened a level.** Up one staircase and down another, the arrival can be farther from the level
  it left than the 0.6 m tolerance without a height prior (the hand-held rig: its two staircases measured that far apart
  by the odometry); the node reported it as the same level (ADR-0031) but applied nothing. Widening the tolerance by the
  stairs' height (an uncertainty of 10 % of each climb, as ADR-0059 gives a ride the IMU measures) was rejected: it
  accumulates level after level (two storeys apart in a tall building) and would merge a mezzanine within a metre of a
  floor. The height now decides in three bands: within the tolerance it is that level; a whole level's change or more
  (`min_vertical_change`, or half the prior) away it is never that level (two identical floors stacked are a storey
  apart); in between, the manager opens the new level but flags the near one (`FloorEvent::near_level`), and the
  pipeline looks for the place: the last keyframes of the transition against that level's (scan context and the LiDAR
  registration, or BoW and PnP), accepted only if the registration itself puts them within the tolerance of its keyframe
  in height. That height is measured against the structure, not through the odometry's stairs, so a mezzanine looking
  down onto the floor below registers a metre or more above it and stays a level (a Summit XL recording's). Accepted,
  `FloorManager::revise_arrival` withdraws the new level and the transition ends on the old one; no factor joins two
  floors. With the hand-held rig's lift still in floor 1 the return falls within the tolerance; measured from the hand
  it is the band's case ("floor 0 reached again: its place is seen ... m from it (the stairs measured ... m)"). Test:
  `AFloorReachedAgainByOtherStairsIsFlaggedNearItAndCanBeRevised`.
- **Result.** The hand-held rig, calibrated: two floors and floor 0 level; recordings without a calibrated
  accelerometer unchanged.
- **Limits.** The gravity in motion needs the calibration; uncalibrated (most IMUs), a floor can still bend when a
  loop does not close in height. The place is looked for once, when the transition closes: an arrival where the level
  was not mapped keeps its new level. Deciding later needs a level's keyframes moved into another's graph online
  (what `fuse --same-level` does offline).

## ADR-0074 · The accelerometer's offset measured against the floors is applied by default

> What was mapped before the offset was measured is levelled with it since ADR-0274.

Hand-held round trips by elevator, compared with a reference LIO that stays level within a floor, came back with a
third level under the floor returned to. It was no ramp: the odometry's height drifted with the distance walked while
the LIO stayed level. That is the IMU's gravity about a degree
off, which the node already measured (ADR-0072: "its gravity is ... deg from the floors the LiDAR sees ... set
imu.accel_bias") and only said; the frontend's roll and pitch are bounded by it, so every metre walked climbs or sinks,
up to the 2.5 % that the floor manager takes for a gentle ramp (`calm_slope_long`). Once a transition opens (0.3 m) its
keyframes are in no graph, so no loop closure corrects it.

- **Decision.** `imu.accel_bias` is `auto` by default: the offset measured against the floors (the IMU's mean up against
  the LiDAR's ground plane, once a second, median over 60 scans at headings all round) is applied from then on, and said
  in the log with the list to set so that the next run has it from the start. The objection of ADR-0072 does not hold: a
  sloping floor is fixed in the world and turns with the heading, so over headings all round it cancels and cannot read
  as an offset; a LiDAR mounted off its TF does read as one, and then levelling the IMU on the LiDAR's floors is still
  what keeps the floors level in the map (unapplied, the map climbs as it does now). Beyond 3 deg it is no
  accelerometer's offset (an OAK-D Lite's BMI270 reads under 2) but a TF to fix: only said. What is already held moves
  with it: the samples of the last seconds and the gravity tracker's up (`GravityTracker::shift_up`), which would
  otherwise take three time constants (30 s). With the offset known, ADR-0073's gravity on every keyframe applies from
  then on. `accel_bias: false` keeps ADR-0072's behaviour (only said); a list is the calibration.
- **Tried and reverted first.** (1) A gate on loop closures that tilt two keyframes against gravity: on real hand-held
  recordings a share of the LiDAR loops were degrees off in tilt against a reference LIO, and the worst pass the
  Mahalanobis check, the odometry chain being loose in rotation, and tilt the floor behind them (by degrees, sinking it
  by metres). The loop's tilt against the two keyframes' odometry up (bounded by the IMU) tracks the LIO's, but the
  simulator's IMU errs 2-5 deg on walks: at 3 deg it refused right loops, at 6 deg the drift above made false ramps fall
  elsewhere. (2) Handing the floor graph's height corrections to the manager: the ramp opens before a loop corrects
  anything.
- **A level reached again at the end of the run.** With the transition decided by `resolve_at_end` and its arrival
  revised to a level seen again (ADR-0073), the climb's keyframes went to the new level the manager had withdrawn, and
  the transition was not recorded: `on_floor_event` revised its own copy of the event. It now returns the event as
  decided. A round trip returning by stairs is now on floor 0 and recorded (two levels, not three).
- **Result.** Where the floors are seen at all headings the offset is measured (about a degree on real hand-held
  rigs) and the height drift of the walks falls; a ride measured short that a floor's climb used to make up now comes
  out short. The scenarios over seeds 1001-1020 (`docs/results.md`) are unchanged, and so are the recordings without a
  3D LiDAR or with a calibrated accelerometer. Tests:
  `ImuMount.TheAccelerometerOffsetMeasuredAgainstTheFloorIsAppliedByDefault` (1.6 deg of offset: 0.59 deg left in the
  odometry without it, 0.07 with it).
- **Limits.** The first minute (until the floors have been seen at all headings) runs uncalibrated. A building of
  sloping floors only, or a rig that never turns, gives no measurement. The tilted loop closures remain: with the
  drift gone they can be measured again.

## ADR-0075 · `floor_<k> -> odom` carries the graph's correction

The node published `floor_<k> -> odom` as the floor's anchor: where the odometry was when the floor was opened, fixed
from then on. The loop closures corrected the floor's graph but never reached the TF, so everything that draws the robot
through it (the live view, RViz, a navigation stack) showed it off the optimized map by the drift corrected so far. On
the Summit XL's elevator recording the robot stood off the map on floor 0 before the ride and metres off after it, while
the loop closures had put the keyframes right; in the live view it looked as if the robot did not move with the loops.

**Decision.** As `map -> odom` in slam_toolbox, Cartographer or RTAB-Map (REP-105), `floor_<k> -> odom` is the graph's
correction of the odometry: the heading and position that take the odometry's pose of the floor's latest keyframe to its
optimized pose (`SlamSystem::floor_from_odom()`). It changes with every loop closure. Level: the keyframes' own roll and
pitch differ between the two (a robot on a ramp), and in the correction they tilted the whole odometry frame about the
keyframe (degrees on a Summit XL ramp, metres of height for a robot tens of metres from the odometry's origin). The
anchor (`floor_anchor_from_odom()`) stays for the relative placement of two floors in the node's same-level check. The
map itself does not change: the TF is only published.

`map -> floor_<k>` places each floor once, when it appears: the first floor is `map`, and any other goes where the floor
the robot came from has the robot then, through that floor's correction at the departure and the odometry across the
transition (`map -> floor_from -> odom` of that moment times the new floor's anchor). Placed by the anchors, the floors
carried the odometry's drift since the start against the corrected map, and the robot's height jumped by it where the
floor changed: on a Summit XL ramp recording by decimetres to more than a metre, with the tilt and without it, and not
at all with this placement (the floors within decimetres of the floor manager's levels). A floor reached again keeps its
placement: the jump there is the drift the floor's loop closures correct (on a hand-held round trip, metres on the
stairs back to floor 0, whose lower half joined floor 0 and was corrected, the upper half drawn as the odometry left
it).

The live view drew everything in the odometry frame, each floor moved with its `floor_<k> -> odom`: with the correction
in it, each floor would sit where the odometry was on its last visit, and the odometry's drift between visits came
between the floors (on the Summit XL's elevator recording, degrees and metres gathered over the two rides turned floor 0
against floor 1). It draws in `map` instead, as the TF tree has it: each floor with `map -> floor_<k>` (the anchors: the
floors keep their placement against each other) and the robot and the sensors through `map -> floor_<k> -> odom` (the
correction: the robot on the optimized map). Without `map` (`output.publish_tf: false`) it places each floor as the node
does, from the floor the robot came from and the new floor's first `floor_<k> -> odom` (its anchor).

**Result.** The Summit XL's elevator recording: the robot on its latest optimized keyframe all along (metres off at most
before), the same map, the floors as before in the live view. The saved maps of the three recordings checked (a ground
robot's ramp and elevator recordings, a hand-held round trip) are byte for byte the same.

**Tests.** `strataslam_core/test/floor_revisit_test.cpp`: on a walk whose loops move the latest keyframe, the TF puts
the odometry's pose on it (within 1e-6 m) where the anchor misses it, and is level. `strataslam_ros/test/test_viewer.py`:
the floors keep their placement while the robot takes the correction; a new floor continues the robot where the floor it
left had it.

## ADR-0076 · A hand-held rig picked up or put down is no floor change

A hand-held rig is picked up from a table or the floor and put down again: a hand-held rig recording at its start (off a
table), or at each stop of a survey (off the floor). The odometry measures the height and the floor
manager opened a transition on it, which a carried IMU, jolted by the steps, never let calm down: that recording's walk
on floor 0 stayed minutes in a transition (out of the map's loop closures, and in the live view), and an elevator ride
that followed was measured inside it. ADR-0072 tried closing such transitions by their plateau and by rest and
reverted both.

**The signal.** The LiDAR sees the floor under the rig. Picked up or put down, the sensor's height changes and the
floor's does not; on stairs or a ramp the floor goes with the sensor (or, in a stairwell, jumps to another flight); in a
cabin the odometry sees no vertical motion at all. Measured off-line on recorded pick-ups: about a metre in under a
second with the floor under it within centimetres, and nothing alike on stairs.

**Decision.**
- *Detection* (`SlamSystem::detect_lift`, hand-held platforms with a LiDAR). The floor under the LiDAR: the lowest dense
  horizontal layer of returns within 2.5 m around and at least 0.2 m below it, past `min_range`. Triggered strictly:
  within 0.8 s the sensor moved 0.3 m or more up or down, at least twice as much as across, the floor within 0.10 m
  (stairs go at 0.2-0.3 m/s and mostly across; a lift at 1-1.5 m/s). Then measured whole, from the rest before it
  (lowest or highest height in the 2 s before) to where the sensor settles (0.4 s within 6 cm), less what the floor
  under it moved, up to 0.4 m (a sensor put on the floor sees it at a grazing angle). Also in confined scans: a sensor
  on the floor sees only what is near.
- *Effect* (`FloorManager::device_lifted`). The altitude is held (as for a rebased odometry); a transition the lift
  opened (since 3 s before its start: the IMU's window opens on its push) ends on its floor; in one open before it, the
  lift is taken out of its height. The IMU opens no ride for 2 s: a rig picked up in a cabin made its brake a false
  ride.
- *A carried rig's stairs end when its bearer walks on.* The transition's calm no longer waits for the IMU's when its 1
  s spread is the steps' (`kCabinSpread`), no ride's push begun and the odometry level: the hand-held rig's climb up and
  the one down had made one transition, floor 1 lost, once its start no longer kept a transition open.
- *A ride brakes as it pushed.* Braked now also means no more than 1/0.6 of the push: a cabin loses the speed it gained.
  A rig handled in a standing cabin braked twice the speed it pushed: a false ride and a level; recorded rides brake
  within that bound.

**Result** (offline, one thread). Recorded rides with pick-ups and put-downs: the height errors fall, most of them, with
no false level; the simulated rides and the scenarios over seeds 1001-1020 (`docs/results.md`) are unchanged. A few
recordings lose a little: the floors open at other times, and with them the anchors and the loop closures. The
hand-held rig: the lift detected, the first staircase measured without the table's lift, floor 0 reached again by its
place, two floors, one loop closure more. The Summit XL's recordings (a ground robot) are unchanged.

Tried on the way: no lift taken out of a transition open before it (a false level went, but other recordings lost what
they had gained), and the lift detection without confined scans (a rig put down on the floor unseen: a ramp and a
level).

**Limits.** A rig whose floor is not visible (a camera alone, a LiDAR looking up) is not covered. The per-sequence
results move with the times the floors open.

**Tests.** `floor_revisit_test.cpp`: a sensor picked up from the floor and put down again opens no transition; the
ramps of the other tests are no lift. `floor_manager_test.cpp`: a carried rig's stairs end while its bearer walks on.

## ADR-0077 · A height sensor that falls silent is said, and sees no floor change

A hand-held rig recording: its camera and IMU (one device, the OAK-D Lite) stopped sending shortly before an elevator
ride down several floors. Nothing said so, and the session lost in the cabin was kept on the floor it left, as a height
sensor that saw no change keeps it: a height sensor was one the profile declared, not one that sent.

**Decision.** Per frame (the frontend's clock, not the sensor's), the IMU (with `floor_changes`) and the barometer are
watched: silent for 2 s, the log says so ("IMU: no data for ... s"), and again when they come back. A session lost
while no height sensor sends (or one fell silent since the loss) is an unobservable change: every floor is a
relocalization candidate and a failure to relocalize opens a new floor, as without height sensors. While they send,
nothing changes.

**Result.** The scenarios (`docs/results.md`) and the recordings whose sensors never stop are unchanged.
The hand-held rig's recording says that its IMU stopped; its session lost in the cabin is still relocalized, by the
place, onto the identical lobby it left, which is the ambiguity no sensor was left to resolve.

**Tests.** `floor_revisit_test.cpp`: a session lost after the IMU or the barometer fell silent opens a new floor, also
when the sensor comes back after the loss, and the log says it stopped and came back; with the sensor sending, the
session stays on its floor.

## ADR-0078 · Ramps between identical floors (S16, S17)

No scenario had a ramp between identical floors: S08 and S13 climb to a floor that does not look like the one left,
and S03, S11 and S15 join their identical floors by stairs and elevators.

**Decision.** Two scenarios join the suite: S16, two identical floors joined by the 11.3 degree ramp, the same ring
walked on both, camera; S17, the same with a gentle ramp (2.9 degrees, 30 m flights, as S13). Both require no
collapse, two submaps, a ramp transition, no cross-floor candidate and an ATE under 0.15 m; the floor height error must
stay under 0.40 m in S16 (S08, on the same ramp: 0.10 m on average and 0.34 at worst over seeds 1001-1020) and 0.25 m
in S17. `scripts/run_seeds.py` runs S01-S17 by default (it stopped at S15).

**Result.** S16 passes in every seed of 1001-1020 and S17 in 15: no collapse in any, but in five the floor height is
off by 0.26-1.16 m. In two of them the visual odometry reads 1.84 m at the landing between the ramp's two 1.5 m
flights, a valid floor change, so the transition closes there and the second flight (1 m) is taken as no floor change;
in the other three the drift along 60 m of gentle ramp reaches the height. Merging a climb that resumes right after a
new level was reached into the same transition would cure the first case, but it changes how consecutive floors
passed by stairs are counted (S15), so it is left for later. With 1 px of camera noise (seeds 1001-1005) neither
collapses, but the floor height error passes in 4 and 3 of 5 runs at 640x480 and in 4 and 1 at 320x240, as S13 does
on the gentle ramp of S17 (4 and 2): the height of a ramp is the visual odometry's, and its noise adds up along the
flights. `docs/seeds_baseline.json` holds S16 at 20 of 20 and S17 at 15 of 20.

## ADR-0079 · Code that only evaluated the method leaves the repository

Two parts of the repository served to evaluate the method, never to map with it. The fusion ablation (spec 12.5,
ADR-0040, ADR-0049) optimized the floors with two other formulations besides `Pose4`: `se3soft` (Pose3 nodes with a
soft roll/pitch prior) and `euler` (a plain (x, y, z, yaw) vector), selected by `strataslam fuse --formulation`, with
their own factors (`ablation_factors.hpp`), two simulator tools and a script that tabled them. `lie4` had the lowest
rotation error where they differed and was the default; a user had no reason to choose the others. The negative
control S04 ran S03 with `BackendConfig::debug_disable_floor_gating`, one graph for every floor and no gate, to show
that the scenario detects the collapse the gate prevents; the flag was never in a profile, and its branches ran
through the backend and the pipeline.

**Decision.** Both leave the repository. The fusion has one formulation, `Pose4`: `--formulation` is gone from
`strataslam fuse` and from `strataslam_fuse`, and `floor_transforms.yaml` and `fusion_report.yaml` no longer carry a
`formulation` key. The backend always keeps one graph per floor. S04 is retired and the other scenarios keep their
numbers; `scripts/run_seeds.py` runs S01-S17 without it, and `scripts/make_results.sh` has six steps (the fourth, the
ablation, is gone). What they checked stays checked: the fusion by S07 and S11 (every seed of the nightly and of
`docs/results.md`) and by `fusion_test.cpp`; the gate by its three layers' tests (`BackendGating.*`), by the layer-1
check of every scenario (no candidate from another floor) and by the scenarios with identical floors (S03, S11, S15,
S16, S17), which fail on a collapse.

**Result.** The mapping path is unchanged: the scenarios over seeds 1001-1020 and the camera-noise runs give the tables
of `docs/results.md` line for line (without S04's rows), and the recordings the same maps. The core's line coverage goes
from 87.4 % to 87.3 % (the ablation's factors were tested); every area stays over its threshold (spec 12.9).

## ADR-0080 · Out of confined spaces the gyroscope vetoes the turns it did not see

ADR-0060 gave a confined space's scans the gyroscope's rotation and, for 10 s after one, gave it also to a scan turned
away from the gyroscope by more than 10 deg and half the turn. Elsewhere the gyroscope was not used. Three cases
escaped it.

- *A ground robot backing into an elevator cabin.* Its registration turned 21 deg in one scan at the door, before the
  scans were confined, and the floor reached was mapped turned by as much against the one left. Its IMU's heading was
  not learned yet (ADR-0058), so there was no gyroscope turn at all: `gyro_turn` waits for it, since a TF turned half
  round reverses the roll and pitch rates.
- *A hand-held rig walking out of a cabin.* Just out of it the local map is still mostly the cabin, and the
  registration turned 3-4 deg a scan at the door with the gyroscope still: under the 10 deg bound, scan after scan.
- *The heading drift.* The gyroscope's turn in a cabin is corrected by its drift about the vertical, measured against
  the odometry over the minute before (ADR-0060). A frontend restart cleared that record, and so did an IMU mounting
  learned or confirmed from the motion (the gyroscope's record was cleared with it): for up to a minute the drift was
  0, or measured over the few seconds after, where one scan's heading error of 3 deg is 0.1 deg/s. In a simulated
  sequence a 0.2 deg/s bias, well measured before, turned a 28 s cabin ride by 5.5 deg.

**Decision.**
- *Everywhere, with a gyroscope.* A scan whose turn about the vertical differs from the gyroscope's by more than
  `gyro_snap_deg` (10) plus `gyro_snap_fraction` (0.5) of the gyroscope's turn snapped to a wrong match: it takes the
  gyroscope's rotation and the registration solves the translation only, as in a confined space. The gyroscope errs by
  hundredths of a degree in a scan; smaller differences are mostly the registration correcting itself against its
  local map (2-4 deg after a fast turn of a hand-held rig) and stand. Where it does not act the result is the same bit
  for bit.
- *For 10 s after a confined space* the bound is `gyro_gate_deg` (2) plus `gyro_gate_fraction` (0.2) of the turn, and
  the whole rotation is still checked as before (10 deg and half the turn: its tilt).
- *A ground robot whose IMU heading is not learned yet* gives the LiDAR the gyroscope's turn about the vertical alone,
  which that heading does not change.
- *The heading drift survives.* A frontend restart keeps the drift measured before until the new frame has 20 s of it:
  the drift is the gyroscope's, not the odometry's. A mounting learned turns the gyroscope's record into it instead of
  clearing it: through a mounting turned by dR the rates are dR times the old ones, so each recorded turn R becomes
  dR R dR^T, as the gravity tracker is turned (ADR-0044).
- Tried and dropped: the tight bound everywhere (after a fast turn of a hand-held rig it locked in the registration's
  error, which the local map corrects over the next scans); an allowance for the turn made in the cabin (10 % of it) on
  top of the tight bound, which won back the simulated rides but lost most of what the tight bound gained on recorded
  ones; holding the drift across a mounting learned instead of turning the record (it kept a drift measured over a few
  seconds).

**Evidence** (offline, one thread, against `6658ff6`).
- *A ground robot's elevator recordings* (two): the floors reached now lie square with the ones left, their walls
  within a few degrees where they were 13-21 deg off, and one closes many more loops. Its other recordings (outdoor
  and indoor, without a cabin) give the same maps. A hand-held rig with a camera: see ADR-0081, which its maps share.
- *Recorded and simulated elevator rides*: the same levels in simulation, fewer round trips left open on a third level
  in the recordings; single rides move both ways as the floors open at other times (ADR-0061).
- *Scenarios*, seeds 1001-1020: only S11 and S15 change, every seed passing as before; S15's worst ATE goes from 0.089
  to 0.062 m. With 1 px of camera noise at 640x480 every run passes; at 320x240 one run of S15 (of five) fails. It is
  the slide of ADR-0061's Limits: going down the stairwell, degraded scans climb by less than the bound, scan after
  scan, and the first good one registers the flight above; a heading drift of 0.01 deg/s now held through the cabin is
  all that differs. Keeping degraded scans from speeding up the velocity along their weak direction cured it, but left
  a seed of S11 over its threshold (a cabin entered 0.3 m lower): not done.

**Tests.** `lidar_test.cpp`: out of confined spaces a turn a few degrees off the gyroscope is the registration's, and
one many degrees off is the gyroscope's.

## ADR-0081 · A LiDAR keyframe's image is the one its motion places

With LiDAR odometry and a camera, a keyframe took the newest image received: its keypoints for the visual loop
closures and relocalization, its pixels for the colours of the scan (ADR-0068, ADR-0069). On a ground robot with a ZED
camera the images arrive 130-150 ms after their stamps, and the newest one received was 100-240 ms older than the
sweep: only a planar scanner's depth looked for the image nearest in time (within 150 ms), and a 3D LiDAR's keyframes
mostly had no image, or one taken from somewhere else. The map had almost no colour, and relocalization rarely had an
image to try. It tried the camera alone when there was one, unverified, and never the LiDAR.

**Decision.**
- *For every LiDAR*, the frames of the last half second (a bound on memory) are kept with the poses of the last
  second of scans. A keyframe takes the image nearest to it in time that the LiDAR's motion places: older, between the
  poses of the scans around it, as far back as they go (an interpolation holds at any age); up to 150 ms newer, along
  the motion of the last scan interval (an extrapolation, ADR-0068's bound); without a motion yet, one within 150 ms. The camera when the image was taken, in the keyframe's base frame, is kept with it (`T_base_cam`) and
  used wherever that image is: the colours, the depth of a planar scanner, the visual loop's relative pose. This
  replaces both ADR-0068 pairings: the newest image within 60 ms for the loop candidates, and the nearest within
  150 ms moved along the last scan interval for a planar scanner's depth.
- *Relocalization as the loop closures*: the LiDAR first, then the camera, each as `loop_closure_from` says, and a
  camera's candidate verified and refined by the LiDAR's registration (`verify_loop_with_lidar`). The camera's odometry
  relocalizes by the camera, as before.

**Evidence** (offline, one thread, against `6658ff6`).
- *A ground robot with a 3D LiDAR and a ZED*, through an elevator: every keyframe but the first has an image, and the
  floors' clouds are in colour, where few keyframes had one and the map was grey. The keyframes and the graph are as
  without the camera.
- *A TIAGo* (a 3D LiDAR or a planar scanner, with a camera): the same maps.
- *A hand-held rig with an RGB-D camera* (with ADR-0080): of three recordings, one gives the same map, two straighter
  walls on a floor, and one of them no longer has a spurious floor of six keyframes.
- *Scenarios*, seeds 1001-1020 and camera noise: S10 (a LiDAR with a camera) moves in the sixth digit; the others are
  the same.
- A fixed limit on how much older the image may be (300 ms) gave the same results: the poses kept are the limit.

**Tests.** `lidar_test.cpp`: a planar scanner's camera two sweeps behind gives each keyframe an image, its depth placed
by the motion (walls in place); without the motion it fails.

## ADR-0082 · A hand-held rig's plateau is lived on, whatever its calm

A hand-held rig picked up from a table slowly, while its bearer walked off, rose 0.5 m in two seconds: under the lift
detection's trigger (ADR-0076), which asks for the rise within 0.8 s and twice what is walked. The transition it opened
was never closed: a plateau between `depart_dz` (0.3 m) and `plateau_min_change` (1 m) had no rule, and the plateau's
own clock restarted every few seconds, because it counted only uninterrupted calm and a carried rig's odometry bobs a
few centimetres with each step, over `calm_vz` and the slope windows' bounds in single samples. The walk on the first
floor and the stairs that followed closed together, minutes later, as one ramp.

**Decision.**
- *A plateau is the height kept.* It starts calm, and ends when the altitude leaves it by `depart_dz` (a stair in a
  second, a gentle ramp within a few metres) or with a ride the IMU measures; single samples over the calm bounds do
  not end it.
- *A plateau lived on decides* (`plateau_s` long, `plateau_travel_m` walked; no new parameters), without waiting for the
  settle: from `plateau_min_change` up a level, as before.
- *Below it, on a hand-held rig*, the plateau is the device's height, taken out as a lift's: the floor the LiDAR sees
  under the rig (median over 2 s, `FloorSample::ground_z`) still the floor it left, within 0.4 m as for a lift, or no
  floor seen and a rise steeper than any ramp (15 degrees over the run to the plateau's peak). A floor that moved with
  the rig is a floor change of its own: the transition ends there on its floor. Reached at a ramp's slope, the plateau
  is a landing on the way and the transition goes on, as it does for any other platform, whose sensor keeps its
  height: closed on a gentle ramp's landing 0.7-0.9 m up, the climb that followed was measured from the landing and
  the floor came out low.
- `odometry_rebased` (the odometry's frame moved: the floors seen in it too) and `shift_altitude` (only the altitude's
  offset: a lift, a plateau) are told apart.

**Evidence** (offline, one thread, against `49c9284`).
- *The hand-held rig picked up slowly*: the pick-up ends on its floor and the stairs that follow close as stairs of
  their own, the first floor's walk no longer inside a transition.
- *Recorded and simulated elevator rides* (with ADR-0083 and ADR-0084): fewer floors too many.
- *Scenarios*: the same as before over seeds 1001-1020 but for S17, whose landing closed as a floor of its own (a
  collapse in two seeds) until the ramp's slope kept the transition open.

**Limits.** A table that hides the floor under the rig at the start leaves no floor to compare: the rise decides.
Stairs of under a metre to a split level, climbed steeply, read as a device picked up.

**Tests.** `floor_manager_test.cpp`: a carried rig picked up slowly stays on its floor and its stairs are their own; a
hand-held rig on a gentle ramp's landing reaches the whole floor.

## ADR-0083 · The IMU's gravity is not tilted by a person's gait

On a hand-held rig the map's corridors went down 2-3 cm a metre, whatever the heading: each 0.3 m opened a floor
transition and the map took ramps and floors that were not there. Without the IMU, the LiDAR odometry kept the same
corridors level. Two parts of the IMU's gravity were tilted by the gait.
- *The gravity tracker* (a Mahony filter, ADR-0058) corrected the gyroscope with each accelerometer sample whose
  magnitude was within 10 % of gravity. A person's step, accelerations of a few m/s^2 at about 2 Hz with a harmonic at
  the heel strike, kept only some phases of the step, and their mean was tilted by the gait's fore-and-aft surge: up
  5-8 degrees off the floors the LiDAR sees while walking, and the integral term took it for a gyroscope bias. The
  LiDAR's attitude, bounded within 1 degree of that up, followed it.
- *The keyframes' gravity in motion* (ADR-0073, the accelerometer's mean over 2 s, with a calibrated accelerometer)
  read 1.5 degrees off the floors in the bearer's hand, where on a table it agreed with them within 0.2: every keyframe
  walked by was tilted by as much in the graph.

**Decision.**
- *The tracker's correction is the specific force low-passed over 1 s in the turning body* (carried by the gyroscope,
  as gravity is seen from it), gated by its magnitude as well as the sample's: the gait averages out, and a sustained
  acceleration is still no tilt. The time constant (10 s) is kept: shorter, a robot's start tilts it.
- *The keyframes' gravity in motion is corrected by what the accelerometer's 2 s mean has differed from the floors the
  LiDAR sees, in motion, over the last three minutes* (`TiltOffset`: the median of the differences once their headings
  go all round, where a sloping floor cancels and an offset of the IMU's stays; up to 3 degrees, beyond which it is a
  TF to fix, ADR-0074). The calibration holds the accelerometer at rest; this is the IMU as it is in motion, kept up to
  date, also when the profile sets `accel_bias`.

**Evidence** (offline, one thread, against `49c9284`).
- *The hand-held rig*: the tracker's up within 2-3 degrees of the floors while walking; with the corrected keyframes'
  gravity, every floor of the map level within 1 cm a metre (it learns 1.6 degrees), where they went down 2-3.
- *Two other recordings of the same rig*: their floors, which went down 1.8-2.8 cm a metre, go down 0.6-1.7; one loses
  two false ramps and their floors, the other has a different staircase cut.
- *Simulated walks without a ride*, which kept a false floor (ADR-0059's limit), have one floor; the simulated rides'
  trajectory errors fall (with ADR-0082 and ADR-0084).
- *A ground robot* (the Summit XL, ten recordings, elevators, ramps and outdoor drives) and *a TIAGo*: the same floors and
  rides, but one long outdoor descent, cut into one ramp more.
- *Scenarios* over seeds 1001-1020: S11 and S15 lose one seed each, a fused floor's translation over its bound and a
  stairwell's third flight the odometry did not follow (the degenerate stairwell of S15). Over twenty more seeds
  (1021-1040) both pass all, with the tracker as before and as now: fragile seeds, not a trend. The other scenarios are
  the same. `docs/seeds_baseline.json` holds S11 and S15 at 19 of 20.

**Limits.** The keyframes' correction needs a LiDAR that sees the floor and headings all round: a camera alone, or a
walk along one corridor, keeps the calibration's. What is left of the tracker's tilt while walking (1-2 degrees, the
gyroscope under the gait) stays within the LiDAR's bound.

**Tests.** `imu_mount_test.cpp`: a walking gait does not tilt the tracker (sample by sample it did, 1.2 degrees in the
test); `TiltOffset` learns the IMU's own offset and not a slope, nothing at one heading, nothing beyond 3 degrees.

## ADR-0084 · A ride the IMU opens late is counted from where its push began

A ride the IMU opens or takes over was counted from one second before its 1 s mean crossed the departure threshold. When
the crossing came late (a robot still rolling into the cabin, a person still settling, an odometry still moving), the
start of the push was lost: half of a 0.6 m/s push was counted, the brake that followed never matched it, and a 19 m
ride was measured as 3 m. The head's walking drift had hidden it: the odometry opened those transitions first.

**Decision.** The onset is found back from the crossing while the 1 s mean stands clear of the rest level before it
(by 0.1 m/s^2, up to 5 s back), and a second before where that ends. The rest level is a low quantile of the 1 s means
over those seconds: zero, or what a ride leaves of the bias, often a tenth or two; measured from zero, such a flat
offset read as a push seconds long and a floor that was not there. Without that history, a second before the crossing,
as before.

**Evidence** (with ADR-0082 and ADR-0083). The simulated rides lost with ADR-0083 alone are measured again within
decimetres; the scenarios are the same.

**Tests.** `floor_manager_test.cpp`: a ride opened late (a gentle cabin leaving while a robot rolls in) is counted from
where its push began; counted from the crossing it came out a sixth of its height.

## ADR-0085 · A link across a frontend restart loosens with the time the body moved unseen

A session that starts after a tracking loss is linked to the last keyframe of its floor by a bridge, the odometry's
new origin taken as where the old one ended. The bridge's uncertainty was fixed, 1 m and 0.2 rad. The body went on
moving while the frontend was blind (the tracking loss's timeout, the relocalizations that failed): after a 10 s
camera blackout on a walking robot it was 12 m and 47 degrees away, a pose the fixed bridge made so unlikely that the
Mahalanobis gate refused every right loop back to the earlier session, and the floor's map stayed in two pieces, its
second half where the restarted odometry put it. A 3 s blackout, under the bridge's metre and a few degrees, rejoined.

**Decision.** A bridge across sessions spans the blind time between the keyframes it joins: its translation sigma
grows with that time at the speed before the loss (the last two keyframes of the earlier session), and at least at
walking pace (`bridge_speed`, 1.4 m/s); its rotation sigma at `bridge_turn_rate` (0.3 rad/s), up to pi. Neither falls
below the fixed sigmas. A bridge within one session (a floor revisited) is measured by the odometry all along and keeps
them. Amended by ADR-0086: the blind time is that of the sessions started in between, not the whole time
between the keyframes (a robot back from another floor by elevator had been followed all along).

**Alternatives.** A looser fixed bridge: it lets the graph slide wherever a short restart already knows where it is.
No bridge across sessions: the new session floats until its first loop, and a floor that never closes one has no pose.

**Evidence** (offline, one thread). *The simulated 10 s blackout* (S14's walk, planar): the loops back are accepted and
the trajectory's error falls from metres to centimetres. *Scenarios* over seeds 1001-1020: the same passes and values,
within a millimetre, and one loop more in a run of S15.

**Tests.** `backend_test.cpp`: a loop after a 12 s blind gap passes the gate and puts the keyframe where it was; the
bridge loosens with the blind time and the speed before it, not over a short gap nor within one session.

## ADR-0086 · An elevator ride is one frame for its relative pose, its arrival height and the link back

A Summit XL with a 3D LiDAR, an IMU, its wheels and a barometer rode an elevator one floor up, drove the same
circuit on the floor above (identical to the one below) and rode back down, 25 minutes in all. Three faults showed:

- **The ride's relative pose mixed two frames.** The frontend restarts at the depart from the pose the graph has
  corrected (the loop closures of eight minutes on the floor), and again at the arrival. The relative pose of the
  transition took the keyframe before the ride in the odometry's frame of then and the first one after it in the
  restarted frame: it carried the graph's correction, 1.45 m. `strataslam fuse` rejected the ride as an outlier and
  left the floor above turned 146 degrees.
- **The floor reached took the cabin's height error.** In the cabin the LiDAR sees its walls: its registration rose
  0.2 m as the robot drove in and 0.25 m more as the doors opened, and the arrival raised the odometry by the
  barometer's 3.89 m on top of that. The floor above was mapped 4.34 m over the one below (3.92 m measured).
- **The link back was loosened by the time spent on the other floor (ADR-0085).** Back on the floor it left, the new
  session's bridge to that floor's last keyframe counted the 527 s since then as blind time: 3.1 rad and 738 m, no
  constraint at all. A loop closure 100 degrees off in the elevator hall was accepted and the whole return turned.

**Decision.** The transition keeps the frame from its start (`TransitionFrame`): every frontend restart in it takes
the keyframe before the ride, and the body where the transition began, into the new frame, and the relative pose is
read between poses of one frame. A ground robot arrives as high above the new floor as it left the old one plus the
height the ride measured: it rode standing on the cabin's floor (ADR-0070), so the odometry's z inside the cabin is
not motion. A hand-held rig keeps the odometry's: it may be raised or lowered in the cabin. A session declares how
long its odometry was blind when it started (`Backend::start_session`): a tracking loss its blind time, a restart for
a ride none; a bridge spans the blind time of the sessions in between, and the whole time between its keyframes only
for sessions not declared.

**Evidence** (offline, one thread). *The 25-minute recording*: the two rides place the floor above within 1.7 degrees
and 0.5 m of each other (they disagreed by 90 degrees), `strataslam fuse` accepts both and puts it 4.00 m over the floor
below and on it within 1 degree and 0.6 m (it was turned 146 degrees); the saved map has the floors 3.99 m apart (4.34
m); the return on the floor below lies on the first lap, its loops back to it accepted. *An earlier ride of the same
robot* (up, a corridor, down, the corridor back): the return was pulled to the start by two loop closures 25 m off and
its rides placed the floor above 90 degrees apart; it now retraces the corridor with seven loops back to it, the rides
within 12 degrees and 0.3 m. *Its ramp recordings*: the same to the bit. *A three-floor recording without a barometer*:
its second ride 3 degrees and 0.9 m different. *Public hand-held sequences with elevator rides* against 0.3.0: back to
their errors before it, a false level gone (ADR-0085 had loosened the link across their rides too). *Scenarios* over
seeds 1001-1020: the same passes and failures, the values within a millimetre (0.1 degree in one fusion of S11) and one
loop more in a run of S15.

**Tests.** `elevator_ride_test.cpp`: a ground robot rides up and down a synthetic building, its registration rising
0.25 m in the cabin at the arrival; the floor reached starts the ride's height above the one left, the rides' relative
poses are the body's motion, and the link back keeps the base sigmas (each fails without its change: 0.25 m higher,
3.1 rad and 99 m); a keyframe taken through two restarts gives the body's own motion, read in its old frame it is 1.45 m
off. `backend_test.cpp`: only the blind time of the sessions in between loosens a bridge; undeclared sessions count the
whole time.

## ADR-0087 · The floors can be fused when the map is saved, the fused building in a view of its own

At the end of a run the map holds every floor where the odometry left it (ADR-0064), and that is what the live view
shows. The building fused from it took three more commands and another viewer: `strataslam fuse`, `strataslam export`,
a cloud opened by hand.

**Decision.** `output.fuse_on_save` (false by default): when the node saves the map it also fuses it, as
`strataslam fuse <map>` with its defaults (`fuse_and_write`, which the command uses too), into `<map>/fused/`; the map's
own files are not touched, and each warning of the fusion is logged. Saved or not, the node says where on
`strataslam/map_saved` (latched), and the live view, when that map was fused, opens its building in a 3D tab of its
own in front, each floor in its colour, with the warnings in its log; the live map stays one tab behind.

**Why not the default, nor in place of the saved map.** ADR-0064's reasons hold: the fusion can be wrong without
showing it. On a recorded elevator ride it turned the floor above 146 degrees (ADR-0086), and on another it placed a
floor by one ride after rejecting the other. Shown alone, such a building reads as the building; the warnings and the
live map beside it are what tell. **Why a tab, not a layer of the live 3D view.** Rerun 0.22 cannot start the floors
under `world` hidden, and the two buildings drawn over each other at once do not compare.

**Tests.** `fusion_test.cpp`: a map fused when saved gets `fused/` beside it, the transforms of fusing it in memory,
its own files untouched, and nothing for a map that cannot be fused. `config_test.cpp`: the option reads back.
`test_live_view.py`: the fused building is every floor placed by the fusion in its colour, with its warnings, and a
saved fused map opens it in its tab. `test_viewer.py`: `strataslam/map_saved` reaches the view. `test_sim_export.py`:
a profile with the option leaves `fused/` beside the map of a bag and the node says so.

## ADR-0088 · The transitions decide a stacking that the structure alone leaves ambiguous

The structural registration of two floors (ADR-0027) is used only when its best pose scores 1.25 times the best at a
distinct pose (3 m or 6 degrees away) within 25 m and 30 degrees of the pose the transitions chained. Identical floors
along a long straight corridor fit slid by a bay nearly as well: on a 25-minute Summit XL recording between two such
floors the best scored 0.954 and the best elsewhere 0.764, a ratio of 1.249, and the stacking was left out. The two
elevator rides that placed one floor on the other agreed within 0.5 m and 1.7 degrees: a pose metres along the
corridor was ruled out by them.

**Decision.** The fusion carries the variance of each floor's initial pose along the relative constraints that chained
it (the yaw's uncertainty swinging the step), and the registration of a pair gets the variance of their relative pose.
Within 3 sigmas of it (at least 1 m and 3 degrees), the best pose is chosen when it scores at least 1/1.25 of the best
anywhere, and only poses also within that region compete with it; a pose outside that scores clearly better is the
structure's answer, judged against every other as before. A floor placed by its height only has no variance and is
registered as before. The report names a stacking so decided with the score of the pose it ruled out.

**Why not narrow the search to the region.** Searched only there, a structure could confirm a transition that is wrong
(the frame mix of ADR-0086 put a ride 1.45 m off) and the fusion could no longer reject it; searched as before and
only judged in the region, a pose the structure clearly prefers elsewhere still wins or is refused.

**Evidence** (offline). *Scenarios* over seeds 1001-1020: the same passes and failures; S07's fused rotation error
0.092 degrees on average instead of 0.12 (worst 0.25 instead of 0.78), S11's without anchors 0.13 m and 0.66 degrees
instead of 0.22 m and 1.34 degrees. *Public hand-held sequences* (their maps fused): the stacking is used in
about a third of them, in none before; the simulated ones a little closer to their truth, none worse by more than a
centimetre, the real ones as before within decimetres; the heights the same (the stacking leaves z to the
transitions and the barometer). *Summit XL recordings*: the stacking is used
in four of five, the floor above laid on the one below within 0.5 degrees instead of 1.

**Tests.** `stacking_test.cpp`: a corridor of identical bays is matched where the transitions put it, the bay beside
ruled out; between two bays, outside what the transitions allow, it stays ambiguous; with a loose prior nothing is
ruled out. `fusion_test.cpp`: two floors of that corridor joined by a ramp measured within centimetres are stacked,
and not when the ramp is known to metres.

## ADR-0089 · A ground robot's sustained turn is taken out of the IMU's gravity

The IMU's gravity (ADR-0058, ADR-0083) is the specific force low-passed over a second and followed with a 10 s time
constant: a robot's own accelerations average out. A turn held longer than that does not: a car up the spiral ramp of a
car park (a recorded one: a 128-beam LiDAR and an automotive IMU, a navigation-grade reference) turns at
25 deg/s at 5 m/s for half a minute, 2 m/s^2 towards the centre, and the accelerometer's vertical leaned 11-13 degrees
into the turn while the ramp is 3.5 degrees. The LiDAR, its roll and pitch bounded by that vertical, climbed the spiral
as 21 m for 14 and never came back down to the floor it started on. Without the IMU the same run was right.

**Decision.** On a ground robot the odometry gives the turn's centripetal acceleration, w x v of the base's mean rate
and velocity over its last five frames (base frame), to the gravity tracker. Once a turn above 0.3 m/s^2 has lasted
3 s it is taken out of the specific force. Before the IMU's heading on the base has been learned (a TF turned half
around would read the turn the other way) it is never taken out: while it is large the accelerometer does not correct
the vertical, which the gyroscope carries, and the low-pass takes none of those samples. A hand-held or flying sensor
is left as it was.

**Why not every turn, or every platform.** On hand-held rigs every variant tried moved the results both ways and
opened a false level, with no gain overall: taking out the gyroscope's rate of the moment times the odometry's
velocity (which lags it), or the mean turn, put the simulated walks farther from their truth; holding the
accelerometer back through every large turn let a MEMS gyroscope's bias tilt the vertical; taking out only sustained
turns opened a false level. A person's turns are short and the time
constant averages them; a vehicle's are the ones that last. A drone's coordinated turn would need it too, but there is
no data to check it: left open.

**Evidence** (offline, one thread). *Recorded car parks* (a car; three spiral ones and a flat one): the spirals climb to
their reference height and come back down to the start floor, which they ended metres above before (a fourth level
opened in two); the flat one the same, one level. *Public hand-held sequences*: identical to before. *Scenarios* over
seeds 1001-1020: 306/320 as before, the same failures. *Summit XL recordings* (ground robot, 0.5 m/s): prueba_00, the
elevator ride and the hand-held portable rig unchanged; prueba_03's last ramp -2.88 m instead of -2.78; on the six
recordings of an elevator and ramp campaign between two identical floors (and a third) the marks' heights are as before
or better, none worse by more than 0.06 m, no floor collapsed in any.

**Tests.** `imu_mount_test.cpp`: a turn held a minute leans the tracker unless taken out, and a turn given once a
minute before does not count; a short turn is left as before even with a wrong estimate; not aligned, a fast turn
holds the accelerometer back. `turning_car_test.cpp`: a car circles a hall at 5 m/s for half a minute through the whole
pipeline; without this the flat circle climbed 6.4 m tilted 4.4 degrees (20 m and 6.5 degrees in a minute), now it
stays within 0.3 m and 1 degree.

## ADR-0090 · With a barometer, a walked climb it did not see is the odometry's drift

A transition's height was the larger of the odometry's and the barometer's (and the IMU's): an elevator ride is
invisible to the odometry and the barometer measures it. The rule also took the odometry's drift for a climb. A Summit
XL's 3D LiDAR with the wheel odometry and the barometer but no IMU, on the two elevator recordings of the campaign
between two identical floors, "climbed" 15-27 m in two minutes of driving on one floor while the barometer stayed
within 1 m: stairs up and down to floors that are not there, 8 and 5 levels for 2.

**Decision.** When the transition had the barometer all along and the odometry's height exceeds the barometer's by more
than 1.5 m plus a quarter of the odometry's height, the difference is the odometry's drift: the transition takes the
barometer's height and the tracked altitude drops the drift, so the next transition starts from it. 1.5 m covers the
barometer's noise and the weather over a transition; the quarter, the odometry's own drift over a long ramp (stairs of
3 m with the barometer 0.4 m short are still 3 m). Only that way round: a height the barometer measured and the odometry
did not is still a ride.

**What it does not do.** The drift stays in that floor's map: the LiDAR's height within one floor is held only by the
barometer's differences between consecutive keyframes (`baro_sigma`), weaker than the odometry. On the same two
recordings the marks of one floor are now 1.3 and 6.5 m high where before each piece of the floor lay on a false floor
of its own, aligned by the fusion (height error 1.65 and 0.70 m RMSE instead of 0.24 and 0.23 m, with the right two
floors and three times the loop closures on the first). Holding the height within a floor to the barometer is left
open.

**Evidence** (offline, one thread). *Summit XL recordings* (3D LiDAR, wheel odometry, barometer, no IMU): two floors
for two on both, every change of floor the elevator's; with the IMU and the camera as well, the six recordings of the
campaign identical to before (the rule never fires). *Scenarios* over seeds 1001-1020: 306/320 as before, the same
failures. *Hand-held sequences without a barometer*: unchanged by construction.

**Tests.** `floor_manager_test.cpp`: an odometry drifting 20 m over 100 m of driving with the barometer still stays on
one floor with its altitude back at 0, and real stairs with the barometer 0.4 m short still go to the floor above,
3 m.

## ADR-0091 · The frontend restarted for a ride starts a session of its own

When the IMU feels a ride the odometry does not see, the frontend restarts at once, from the pose the graph has
corrected (so that the old floor's map cannot be matched against an identical arrival floor). Every other restart
starts a new session, and the backend relies on it: keyframes of one session are chained by the odometry's relative
pose, across sessions only by a bridge. This one did not. When the ride proved false and the keyframes after it
joined the floor they never left, the odometry edge across the restart carried the graph's correction as motion. On
a hand-held LiDAR walked 1 km over the roofs, stairs and courtyard of a building (14 rides suspected by its IMU) loop
closures had corrected the drift by 3 m and 2.2 m in height: two such edges made the body jump 4.4 m in
0.2 s, the floor revisited lay 4.5 m above itself and its loops back to the first visit were never found. On the
hand-held portable rig the same edges sank the frame 1.1 m at each of the eight suspected rides of its second floor.

**Decision.** The restart at a suspected ride starts a session, not blind, like the restart at the arrival of a ride.
A false ride's keyframes join the floor through the bridge, a climb broken by it splits at the restart.

**Evidence** (offline, one thread). *The walk over the roofs*: its height error less than half, and it ends close to its
start. *Summit XL campaign* (ground robot, every ride real): the eight recordings identical. *Scenarios* over seeds
1001-1020: 306/320 as before, the same failures. *Public hand-held sequences*: one that never reached its second floor
now does; one whose rig is put down opens a level under its floor where before it closed one over it (a level threshold
between the two); the simulated ones as before. *Portable rig, recording of 2026-11-17*: the registration snapped 0.7 m
up a stair flight in 0.2 s (it did not before, by chance of the frame), the descent from the second floor measured 2.92
m for 3.8 and opened a level: a registration fault of its own, left open.

**Tests.** `elevator_ride_test.cpp`: a ride felt by the IMU alone, the body standing in a hall, restarts the frontend
in a later session and the floor's keyframes are joined by a bridge, with no transition.

## ADR-0092 · A floor reached again takes its level, not the odometry's height

A floor reached again by a transition joins its own graph through a bridge from its last keyframe, as soft as one
session's odometry can drift (1 m). The keyframes of the arrival keep the odometry's height, and with it all the drift
it gathered on the other floors. On a Summit XL ramp round trip through a mezzanine (the barometer had the levels
right, the odometry climbed 3.7 m too much on the way up to the top floor) the mezzanine came back 2.5 m over its first
visit, and the lowest floor stood 2 m over its level (-1.63 m for -3.67); the floors' fusion took the bridge for the
truth and rejected the ramps' transitions between them.

**Decision.** When a transition ends on a floor that has a graph, and the arrival is on that floor's level, the
keyframes of the session that join it are shifted in height in its frame so that the first one is at the height of the
floor's first keyframe. The odometry between them is unchanged. The arrival is on the level when its place was seen
there (ADR-0073), or when the level reached by the transition's height is within the level tolerance of the floor's
(0.4 of the prior, 0.6 m without one). A level matched only through the uncertainty the transitions gathered is left
alone. On the hand-held portable rig a descent closed on a landing 3.3 m down a 4.6 m flight, 1.05 m from the floor's
level. Shifted, the landing would sit on the floor, and the floor itself, reached 20 s later, 3.3 m under it.

**Evidence** (offline, one thread). *Ramp round trip*: height error 0.40 m RMSE fused and 0.42 m unfused, instead of
1.51 and 0.80. *Summit XL campaign*: fused height error 0.05 m RMSE on E2 instead of 0.09 and 0.29 on E4 instead of
0.30, the other recordings within 0.01 m. *Public hand-held sequences*: closer on the
whole, a false level gone, two a few centimetres worse; the simulated ones as before. *The walk over the roofs*: as
before. *Portable rig, recording of
2026-11-17*: the top floor revisited at -0.06 m instead of +3.10, its first visit at -0.03; the landing left as before.
*Scenarios* over seeds 1001-1020: 306/320 as before, the same failures, and 67/80 with 1 px of pixel noise. The
recordings prueba_00 and prueba_03 (one floor): the same maps.

**Tests.** `elevator_ride_test.cpp`: a floor reached again after the odometry drifted 1 m upstairs takes the height of
its first keyframe; a level matched outside its tolerance (an IMU reading 10 % short on the way down a 10 m shaft) keeps
the odometry's height.

## ADR-0093 · A bridge loosens across the floor with the distance the odometry went

A floor reached again joins its graph through a bridge from its last keyframe there (ADR-0086). Only the time the
odometry was blind loosened it: an elevator ride the odometry followed kept the base sigmas (1 m, 0.2 rad), however
far the robot went on the other floors before coming back. On a Summit XL recording through three floors of 100 m
corridors (450 m between leaving the first floor and coming back to it) the odometry put the robot 27 m from the
elevator it rode down. The bridge held it there: the loop closures at the arrival, which measured the real place,
were refused by the Mahalanobis gate, the floor's second visit lay bent across the first, and the floors' fusion,
taking that arrival for the truth, turned the first floor 15 deg against the two others.

**Decision.** A bridge's horizontal sigma is at least 0.05 m per metre the odometry carried the base between its two
keyframes (`bridge_drift`), summed over the steps between consecutive keyframes of one session (a restart is a new
frame, not motion). Its heading and height keep their sigmas: a loop 100 deg off still cannot turn a return
(ADR-0086), and the height of a floor reached again is its level (ADR-0092).

**Evidence** (offline, one thread). *Summit XL, three floors by elevator (2026-12-03)*: the elevator's marks on the
three floors of the fused map 1.33 m apart instead of 12.97, 161 loop closures instead of 138, fused height error 0.09 m
RMSE instead of 0.06; the floor's second visit lies on the first. *Summit XL campaign*: the other recordings within 0.02
m in height and 0.2 m at the marks. *Ramp round trip*: unfused the same; fused 1.10 m RMSE instead of 0.40, the fusion
picking the other of two ramps between the same floors that disagree by 0.7 m in height with the same residual (the
ramps' heights are the odometry's, not the barometer's: left open). *Public hand-held sequences*: closer on the whole,
one worse by decimetres; the simulated ones as before. *The walk over the roofs*: as before. *Scenarios* over seeds
1001-1020: 306/320 as before, the same failures, and 67/80 with 1 px of pixel noise. The recordings prueba_00 and
prueba_03 (one floor): the same maps.

**Tests.** `backend_test.cpp`: a floor reached again after 390 m on another one, the odometry 20 m from the elevator,
has a bridge 19.5 m wide across the floor and 1 m and 0.2 rad otherwise; the loop at the elevator passes the gate and
places the arrival, a loop 100 deg off is refused, and with no allowance for the distance the right loop is refused.

## ADR-0094 · A stacking competitor needs a peak of its own

The floors' fusion registers the structure of one floor on another's (ADR-0031) and refuses the match when a distinct
pose scores almost as well (`peak_ratio`, 1.25): a pose farther than 3 m or turned more than 6 deg from the best
(`exclusion_m`, `exclusion_deg`). The candidates were the best translation of every heading of the search and the
local maxima of each heading's response, each heading on its own. The structure is turned about the floor's origin,
where the floor was reached: on a Summit XL in a building of 100 m corridors, the elevator at one end. A heading a
step off swings the far end of the corridor metres sideways, and that heading's best translation lies metres from the
best pose, on the side of the same peak: 3.2 m and 3 deg, 3.6 m and 4.5 deg on two recordings, beyond the 3 m. The
score fell steadily from the best pose to it, with no valley between. The match was refused as ambiguous (0.98
against 0.87, 0.91 against 0.82), and the fused ground floor kept the heading of the elevator rides, 5 and 6 deg
turned under the floors above (10 m at the far end of the corridor).

Two more things kept the headings apart. The fine search, around the coarse optimum, turned the structure about the
same origin within 1.1 m: a quarter of a step (0.4 deg) moved the far end farther than that, so it refined the
position and never the heading. And the score of every heading was a count over the cells of the structure unturned:
a turned raster occupies a few more cells, and a heading two steps off the true one could outscore the one next to
it, a valley the structure does not have.

**Decision.** A candidate competes with the best pose only from a peak of its own: no path joins the two, over
heading and translation together, on which the score stays at or above the lower of them (a flood from the lower one;
the next heading's response is read where the structure stays in place). A pose on the side of the best one's peak,
or on a plateau with it, is that peak; two peaks with a valley between them (columns along a corridor) still compete,
and the transitions still decide between them when they can (ADR-0088). Only a candidate that could make the answer
ambiguous is followed. The search window of every heading, coarse and fine, turns about the centre of the structure
instead of the floor's origin, and the score of a heading is the fraction of the structure's cells at that heading.

**Evidence.** On the Summit XL recordings of 2026-12-01/03 (scored against the marks pressed on the move), the fused
map's stacked marks went from 0.74 to 0.51 m (E4), 0.44 to 0.36 m (E3b, 2026-12-03) and 1.33 to 0.64 m (E4b,
2026-12-03): the ground floor now takes the heading of the structure, not the rides'. The ramp round trip, whose
floors were split by a ramp, kept its heights at 0.40 m RMSE instead of 1.10 m. R2 went from 0.73 to 0.90 m and R1
from 2.40 to 2.76 m: on R1 a match between floors 0 and 2 is now made, and its walls line up better to the eye than
before, which the marks do not show. E1, E2, E3 did not
change. On the hand-held portable's three-floor walk of 2026-11-17, the ground floor and the basement were turned
about 10 deg against the first floor; three stackings are now accepted and the floors line up. The seeded scenarios
pass as before (306 of 320; 67 of 80 with pixel noise); S11's floors fused without anchors turned 0.33 deg on
average instead of 0.66 (0.35 instead of 0.75 with noise), S07's fused rotation 0.10 deg instead of 0.09. Public
hand-held elevator sequences gave the same results; a public LiDAR walk over several roofs a slightly lower ATE.

**Tests.** `stacking_test.cpp`: a building matched on itself with the floor's origin 200 m away and the guess 3 m
off is matched and placed within 0.3 m and 0.02 rad for every heading of the guess from 0 to 4.6 deg off (refused as
ambiguous before, the best score 1.01 against 1.00 at another pose); the corridor of identical columns is still
ambiguous, and still decided by the transitions.

## ADR-0095 · A ride the odometry drifted through is still a ride

A ride that the barometer (or the IMU) opens while the odometry stays put is an unobserved transition: the
odometry measures nothing of it and the barometer gives its height. When the odometry's height then exceeds the
barometer's, ADR-0090 takes the difference out as drift and the transition keeps the barometer's height. That also
erased what tells a ride: closing it, the elevator test compares the odometry's height with the barometer's, and
after the drift was taken out they were the same, so the ride closed as stairs. Without the frontend restart of a
ride, the odometry kept its drifted height, and the new floor's keyframes lay where the drift had put them. A Summit
XL's 3D LiDAR with the wheels and the barometer but no IMU (no gravity to bound its pitch) drifted 25-83 m while a
ride stayed open (two minutes, until the forced close); on the campaign's three-floor elevator recording the floors'
marks came out tens of metres from their measured heights.

**Decision.** The transition remembers the drift taken out of it (`odom_drift`). An unobserved transition from which
drift was taken is a ride whatever the odometry's height: the odometry did not move with the cabin. Its frontend
restart moves the odometry's z by the measured height minus the odometry's, the drift included, so the new floor
starts at the barometer's height.

**What it does not change.** A transition opened by the odometry (stairs, a ramp), or an unobserved one without drift
taken out, closes as before; so does every transition without a barometer. The odometry's drift within a floor is
still held only by the barometer's differences (ADR-0090).

**Evidence** (offline, one thread). *Summit XL recordings, sensor ablation*: the LiDAR-wheels-barometer configuration
of the three-floor elevator recording now maps its floors within a few metres of their marks, against tens before;
the other 29 maps of the ablation (five recordings, three configurations, fused and not) are identical to before.
*Public hand-held elevator sequences*: identical results on all 32. *Scenarios* over seeds 1001-1020: every value
as before (306 of 320 pass, the same failures).

**Tests.** `floor_manager_test.cpp`: a 3.9 m barometer ride through which the odometry drifts down at 0.2 m/s closes
as an elevator at the barometer's height, restarts the frontend, and the odometry's height plus the restart's equals
the ride's.

## ADR-0096 · The building is published for any ROS viewer

The live view (`viewer:=true`, Rerun) drew the whole building from what only it could read. The node published the
cloud and the path of the current floor alone; the viewer kept every floor it had seen. The transitions were read
from the node's log with a regular expression (`floor transition ended: elevator 0->1 dz=...`), so the text of a log
line was an interface. The camera's image and keypoints went in a message of our own (`CameraView`). RViz2, Foxglove
or PlotJuggler, which a robot's operator already has open, showed one floor and its path. And the floor's cloud
carried the wall clock while the path, the odometry and the transforms carried the data's time: on a recording
processed offline the cloud was days after its transforms.

**Decision.** The node publishes the building in standard types, in its own TF tree:

- **`/strataslam/transitions`** (`strataslam_msgs/Transition`, latched, the last 100). One message per transition
  the map records (`SlamSystem::transitions`, what `transitions.yaml` will hold), sent when its first keyframe on the
  floor reached is in that floor's graph: type, floors, the measured height when there is one, and the keyframes
  before and after it as points in their floors' frames. The live view marks the transitions from it.
- **`/strataslam/markers`** (`visualization_msgs/MarkerArray`, latched), in `map`: every floor's optimized path
  twice, each in its namespace, for a viewer to draw the one that suits it: `path`, a white line, the live view's
  colour for it (in the floor's colour it did not show on the floor's cloud), and `path_band`, a flat white band with
  black borders in the path's plane (triangles). The line alone did not show in PlotJuggler: its background is white
  and it draws every line one pixel wide, whatever the marker's width. The shipped RViz2 configuration hides the
  band. Per transition, an arrow from its departure to its arrival with a label in the arrow's colour. The array starts
  with a `DELETEALL`, so each one replaces the one before. Rebuilt at most once a second, while someone listens.
- **`/strataslam/map_cloud`** (`PointCloud2`, latched), in `map`: every floor's view cloud placed with
  `map -> floor_<k>`, with a `floor` field and an `rgb` field. `rgb` is the camera's colour when the profile colours
  the cloud, and otherwise the floor's colour: a viewer that draws `rgb` shows each floor in its colour with nothing
  to set, and `floor` is there to colour or filter by. The current floor's cloud is the one already built for
  `/strataslam/floor_cloud`; another floor's is rebuilt only when its keyframes changed since its last cloud, and all
  of them after the final optimization. Built while someone listens, within the time share the floor cloud already
  had, and thinned evenly to 1.5 million points.
- **`/strataslam/camera/keypoints_image`** and **`/strataslam/camera/depth_used`** (`sensor_msgs/Image`): the camera
  view's image with each keypoint painted in the colour of its use, and its depth. `CameraView` stays for the live
  view, which shows a keypoint's class under the mouse.
- **`/strataslam/floor_cloud` carries the data's time**, that of the latest state published.
- **`config/strataslam.rviz`** is installed with the package.

**Where an arrow ends.** The map records the first keyframe on the floor reached. In a ride the odometry did not
see, with the tracking lost in the cabin, that keyframe can be one taken in the cabin, still at the height it left
(a simulated ride: the first two keyframes of the floor reached lay 2.9 m under it). The arrow then ends at the first
keyframe after it on that floor that is at least half the measured height from the departure. The message keeps the
keyframe the map records.

**Without the map frame.** With `output.publish_tf: false` the `map` frame is another node's (ADR-0075), so the
markers and the map's cloud, which are in it, are not published. The transitions are: their ends are in `floor_<k>`.

**What it does not change.** The pipeline: the node only publishes more. The map of a recorded elevator run of the
Summit XL (two floors, 2781 keyframes) is identical, file by file, to the one of the release before. The floors'
placement is still the live estimate (ADR-0075); the fused building is `strataslam fuse`'s.

**Left out.** A topic per floor, to hide one floor in a viewer: `floor` filters a cloud in Foxglove and
PlotJuggler, and the live view has its layers. Layouts for Foxglove and PlotJuggler: a PlotJuggler layout names the
recording it was made on, and none was tried in Foxglove.

**Evidence.** The recorded run above, its viewer topics recorded and played back: RViz2 with the shipped
configuration draws both floors in their colours, the paths in white (from above too, through the building drawn
see-through), the two rides as arrows with their labels and the robot; PlotJuggler 4 draws the same cloud by `rgb`
and by `floor`, and the paths as white bands with black borders, on its white background and on the cloud; the live
view marks both rides from the topic, as it did from the log.

**Tests.** `test_standard_views.cpp` (the message builders): the map's cloud with its fields, placement, colours
with and without a camera, thinning and a floor not placed yet; the markers with a second visit of a floor not
joined to the first; the arrow's end in a cabin; the keypoints' image in colour, in grey, without an image and at
the image's edge. `test_standard_topics.py` runs the node on a simulated bag of two identical floors and an elevator:
the transition as a message, the markers, the map's cloud with both floors, the floor's cloud at the data's time and
the two images. `test_tf_tree.py`: the map's cloud and the markers in `map`, and neither with `publish_tf: false`.
`test_color_encodings.py`: the plain image has the camera's colours in every encoding, and greys from a mono camera.
`test_viewer.py` and `test_live_view.py`: the live view marks a transition from the message, with or without a
measured height, and no longer from the log.

## ADR-0097 · RViz2 and PlotJuggler show what the live view shows

ADR-0096 published the building in standard types, but RViz2 and PlotJuggler still fell short of the live view. A
PlotJuggler layout had to be composed by hand and named the recording it was made on. The paths under a floor's
ceiling did not show from above, and nothing marked the robot. A transition was one arrow from end to end: seen from
above, a ride looked like a move along the floor. The floors were placed as the odometry entered them until the end,
while the live view opened the fused building once the map was saved. A bag read with `bag:=` ran before a viewer
started apart could listen. And the level line coloured by floor, the barometer and the IMU were the live view's alone.

**Decision.** The node publishes what a view needs, and the package ships the views:

- **`/strataslam/robot`** (`MarkerArray`, latched): the live view's robot, a ball where it is, a pole to above the
  building's top (99 % of the building cloud's points under it, or a storey above the highest keyframe), and there an
  arrowhead pointing where it faces with a dark outline. Seen from above it covers everything under it. Its length is
  4 % of the building's side, and at least 1.5 m (the live view's share), so it shows with the whole building in view.
  At most ten times a second, while someone listens.
- **`/strataslam/top_view`** (`MarkerArray`, latched): the paths and transitions of `/strataslam/markers` lifted to
  that top, for a view from above. Its transitions are flat there, and drawn at the robot's scale.
- **A transition goes up or down, then across**: an arrow from where it left straight to the height it reached, a
  line from there to where it arrived, a ball at each end and the label above. The arrow is given by two points: given
  by a pose and a length, PlotJuggler 4.2 widened its shaft with its length.
- **`/strataslam/level`** (`strataslam_msgs/LevelLine`): the live view's level line. The robot's height in the series
  of the floor it is on (`floors[k]`, one per floor found), in `transition` while it changes floor, NaN in the others.
  The sample where it changes series is in both, so the line goes on. The barometer's height is offset to the robot's
  at its first reading. Plotted as they are, the series draw each floor in its colour. A plot cannot derive them
  itself: PlotJuggler does not restore a series a script derives, when a layout opens before the stream sends data.
  It then drops the layout's whole plot tab. With one series per floor found, the legend lists the floors found.
- **`/strataslam/imu`** (`sensor_msgs/Imu`): the IMU the SLAM uses, as it came, while someone listens. With `bag:=`
  the node reads the bag itself and no topic carries it otherwise.
- **`/strataslam/map_cloud`'s `rgb` is always the floor's colour**, the live view's default. The camera's colours
  (`fusion.colorize_cloud`) go to **`/strataslam/map_cloud_camera`**, built only while someone listens. PlotJuggler
  colours a cloud by RGB only from the field `rgb`, and RViz2 likewise. With the camera's colours in it the building
  was grey wherever no image saw it, and the floors could not be told apart.
- **At the end of a bag, the building is shown fused.** With a viewer on the building, the node fuses the floors once
  the map is saved, in memory (`fuse`; written only with `output.fuse_on_save`). It then publishes the cloud, the
  markers, the top view and the robot once more as the fusion places the floors (`view_placement`). The TF tree keeps
  the live placement: a localizer or a navigation stack on `map` sees no jump, and the map's files keep the odometry's
  (ADR-0064). Only at the end of a bag: a map saved in the middle of a live run leaves the views live.
- **The node waits for any viewer.** With `wait_for_viewer_s` the bag starts once anyone listens to the odometry, the
  floor state, a cloud or the building, then a second more (a viewer subscribes to its topics one by one). It waited
  for the live view's odometry only.
- **Launch.** `rviz:=true` opens RViz2 with the package's configuration and waits for it. When the SLAM ends the
  window stays; closing it ends the launch, and closing it while the SLAM runs leaves the SLAM running.
  `wait_for_viewer:=true` waits up to 60 s for a viewer started apart.
- **`config/strataslam.pj4.xml`**, PlotJuggler 4's layout, written by `scripts/make_pj4_layout.py`. It is bound to the
  ROS 2 Topic Subscriber with the node's topics, so opening it starts the stream with no dialog: PlotJuggler
  subscribes to a topic only once a view shows it. One tab, as the live view: the 3D building with its paths,
  transitions, the scan, the camera's depth and the robot; a top view; the level line; the IMU; the log; the camera's
  two images. The RViz2 configuration gains the robot, the top view (off, for its saved view **Top**), the camera's
  colours (off) and the camera's images in panels.

**Left out.** RViz2 draws no plot nor log: the level line and the IMU are in PlotJuggler's layout. PlotJuggler 4.2
keeps no name of its own for a curve (a layout's `name` is dropped), so its legend shows each curve's path. A
namespace is not in the shipped configurations, which name `/strataslam/...`.

**Evidence.** The Summit XL's elevator run, public (LiDAR, IMU, barometer) and with its camera, read with `bag:=`:
- PlotJuggler opened with the layout before the launch subscribed to every topic, and the bag started then. It drew
  the building by floor, the path from above, the robot, the scan, the level line by floor with both rides in cyan
  and the barometer, the IMU, the log and the two images. It ended on the two floors aligned by the fusion.
- RViz2 with `rviz:=true` drew the same 3D, the two rides as vertical arrows with their labels, the camera's images
  in panels, and the fused building at the end.
- The fusion rejected one ride's constraint as an outlier and said so in the log, as `strataslam fuse` does.

**Tests.** `test_standard_views.cpp`:
- a transition up, down, flat and arriving aside;
- the top view lifted and scaled;
- the robot with and without a heading, and above or under the top;
- the mark's size, and the cloud's top without stray points;
- the level line's series, its joins, a floor not counted yet and a lost state;
- the map's cloud by floor and with the camera's colours.

`test_standard_topics.py` on the simulated two-floor building checks:
- the transition's vertical arrow;
- the building fused at the end, with the log line;
- the robot's pole above the cloud;
- the top view at one height above it;
- the level line by floor, joined at the ride;
- the IMU as it came, with gravity in it.

`test_viewer_configs.py`: the layout is its generator's; it subscribes to every topic it draws; every topic of both
configurations is one the node publishes. `test_viewer.py`: closing RViz2 ends the launch only after the SLAM.

## ADR-0098 · A ride the odometry did not see is closed on the keyframe after it

In a ride the odometry did not see, the tracking is lost in the cabin. An elevator's camera faces closed doors and the
LiDAR a box, and a session opens with its floor pending. Its keyframes are taken in the cabin, before the ride or
during it, as high as the odometry left them. When the ride ends, the frontend restarts raised by the height the
barometer or the IMU measured (ADR-0086). The pending keyframes go to the floor reached, and the transition was closed
on the first of them. Its relative pose (`transition_relative`) takes the measured height in place of the
odometry's, because the odometry did not see it. So it put that keyframe a whole ride over the keyframe before the
ride, although it was taken at the bottom. The floor's own frame, which starts at that keyframe, put the keyframes
after the restart a ride higher still. The climb was counted twice:
- `strataslam fuse` placed the floor reached a ride over its level, with no warning. On the simulated S05 (two floors
  3 m apart, a barometer) the upper floor stood at 5.9 m; on the node's run of it, at 5.7 m.
- Each keyframe of the floor in its own frame was right; the live placement (`map -> floor_<k>`, ADR-0075) and the
  scenarios' metrics, which read it, were right too.
- The live view drew the arrow of such a ride ending in the cabin (ADR-0096: "the first two keyframes of the floor
  reached lay 2.9 m under it").

**Decision.** When the arrival's restart raised the odometry by a measured height, the pending keyframes still join
the floor reached, where their own frame has them. The transition, and the floor's level (the keyframe a later visit
is levelled on, `level_kf`), wait for the first keyframe after the restart: the arrival, at the height the ride
measured. A ride the odometry tracked, and a ride without a session pending, are closed as before.

**Evidence.** S05 and S06, before and after:
- the keyframe after the ride stands 0.02 m over the one before (a 2.95 m ride), then as high as the ride measured;
- the fused upper floor stands 2.95 m over its level, then where the map's own placement has it.

S15 (an elevator up three floors, then stairs down) is the same before and after: it has no session pending at the
ride's end. Its fusion and its map's placement differ by up to 0.9 m on the upper floors for another reason: each
flight of its stairs is measured 0.2 m short of its 3 m, and the fusion follows those measurements. That is left for
its own decision.

**Tests.** `scenario_test.cpp`, `ARideTheOdometryDidNotSeeIsCountedOnce`, on S05, S06 and S15:
- every elevator's keyframe after the ride stands, in the saved building, `delta_z` over the one before;
- with one ride between two floors, the fusion places the upper floor where the map does.

It fails on the code before: in S05 the arrival keyframe stood 0.02 m over the departure, against 2.95 m.

## ADR-0099 · The scenarios judge where the floors are and whether a loop is right

The scenarios' acceptance (ADR-0035) judged a building by its keyframes floor by floor. The ATE aligns each floor
on its own, so it absorbs where the floor stands: an audit (TEST-01) moved one floor of a passing map 3 m, 5 m,
1.2 m up, a whole level up or 90 degrees round, and the ATE stayed 0.034 m. The collapse rate reads the floor labels
of a loop's ends, so a loop in the wrong place within one floor counted as right (TEST-02). And the LiDAR loop's
acceptance, the loop's weight against the odometry, its robust kernel, the stacking's heading in the fusion and the
deskew could each be removed without any test failing (mutants M12, M13, M14, M16 and M17).

**Decision.** Every scenario now measures, against the simulator's ground truth:
- **the live placement**: each floor's frame where the map puts it (`metadata.placement`, in the frame of the lowest
  floor) against where it stands in the building (the floor's keyframes aligned in 4 DoF to their true positions;
  by their headings when they stand within a metre of each other, as a flight up an atrium does). Reported as
  `placement_err_m`, `placement_rot_deg` and `placement_height_err_m`, the worst floor;
- **false loops**: a loop whose measured relative pose is more than 1 m or 10 degrees from the true one
  (`false_loops`, and the worst loop's error);
- **the levels**: how many the trajectory stands on (`true_levels`).

And every scenario requires: one floor per level, no false loop, and, with more than one floor, the live placement
within 1 m, 5 degrees and 0.5 m in height. Over 20 seeds of every multi-floor scenario the right placements turned
by 0.6 +- 0.5 degrees (worst 3.0, S06) and stood 0.2 +- 0.2 m off (worst 0.7 m and 0.7 m in height, S15's
stairs), the wrong ones 89 degrees round and 12 m away or more; the worst right loop was 0.54 m and 4.3 degrees (a
camera's loop, S06). The bounds sit between, under the misplacements the audit showed passing. A map that declares a ride
Unknown (S07: no sensor saw it) is not judged on its live placement: the fusion places those floors, and S07 judges
the fusion. S15 keeps 0.75 m in height, its own floor-height bound, while its stairs are measured 0.2 m short a
flight (audit ORQ-02).

Unit tests cover the five mutants:
- `lidar_loop_accepted` (the LiDAR loop's acceptance, taken out of `verify_lidar` so it can be tested) needs the
  fitness, a geometry that is not degenerate and a residual within its bound; a room seen again is accepted, a
  different room and a corridor slid along itself are not;
- a small loop error is shared by the covariances (0.79 of it moves the chain, within 3 %), and the Cauchy kernel
  holds a gross one to under a tenth;
- the fusion corrects by the structure a transition's heading that is 0.1 rad off and loose, to half a degree;
- a spinning LiDAR moving at 2 m/s and turning at 0.6 rad/s is deskewed: 0.003 m of error, 0.084 m without.

`strataslam eval` checks the loops of a real map the same way when its ground truth is of the base frame: each
loop's measurement (`edges.csv`) against the true relative pose of its ends, reported as `false_loops`,
`loops_checked` and the worst loop's error, with the same bounds. Its ATE already placed every floor where the map
put it and aligned the building once.

**Consequences.** The new criteria fail runs that passed before, as they should. Over seeds 1001-1020 (320 runs)
292 pass. No run has a false loop, and every one has one floor per level. Of the 28 failures:
- 16 are a floor first opened in a new session, after the tracking was lost on a ramp, that the live map places
  about 90 degrees round and 12 to 46 m away (S08 1001, 1009, 1010, 1018, 1020; S13 1005, 1006, 1011, 1013; S16 1001,
  1010; S17 1003, 1005, 1006, 1011, 1013), and one floor placed 1.5 m low after an elevator (S11 1005). The ATE and
  the old criteria passed them: it is a defect of the live placement (audit ORQ-03), for C-04 and C-07;
- 11 failed the old criteria already: S07's fused translation over its 0.10 m (7 seeds), S17's floor height
  (1010, 1012, 1015) and S15 1010, a level 3 m off.

The audit asked that S07, S13, S15 and S17 pass or fail with a margin of 2 sigma over 20 seeds. The new metrics do:
the right and the wrong placements of S13 and S17 stand 4 sigma or more from their bounds. Four checks do not, and
they measure the SLAM, not the metric: S15's placement height (0.46 +- 0.17 m against 0.75 m, the stairs measured
short), S07's fused translation (0.06 +- 0.02 m passing and 0.13 +- 0.03 m failing against 0.10 m), S17's floor
height (failing from 0.26 to 1.16 m) and S13's (one seed at 0.251 against 0.25 m). They are judged again after C-04
and C-07; the bounds are not loosened to hide them. The nightly baseline (`docs/seeds_baseline.json`) records the
pass rates of this run, so that a fix can only raise them: S08 0.75, S13 0.80, S16 0.90 and S17 0.60 hold the
misplaced floors above.

**Tests.** `scenario_test.cpp`, `AFloorPlacedWrongFailsTheCriteria`: S05 passes; its upper floor moved by each of
the audit's perturbations (3 m, 5 m, 1.2 m up, 90 degrees, a level up, all of them) and by 1.5 m, 8 degrees and
0.7 m in height fails, and the same result untouched still passes. The five mutants were each checked against the
unit tests: each is killed by its own test, and the code without a mutant passes them all. `test_evaluation.py`
and `test_cli_tools.py` check the loop test of `strataslam eval`: a loop 3 m off or turned the other way is false, a
right one is not, and a loop between the wrong places of one floor is counted.

## ADR-0100 · A bad sample costs that sample, not the session

An audit (2026-12-08: FUS-13, ROB-03, ROB-05, ROB-17, FUS-07) fed the pipeline one bad input in the middle of a
clean drive. One NaN IMU sample left the learned mounting and the pose NaN for good, the keyframes stopped and the
floor state still said "on_floor". One barometer reading of 0 Pa, NaN or a negative pressure left the filtered
height NaN; every keyframe after it threw inside ISAM2 and so did `finalize`: no map of the whole session. An
update ISAM2 threw on left the floor graph half changed (the node, its edge and its factor recorded, ISAM2 without
them), and every later update of that floor threw as well. A NaN loop passed the Mahalanobis gate (`m2 > chi2` is
false for NaN). A camera frame whose depth or colour was shorter than its width and height said was read past its
end. And an IMU or a barometer that stopped left its last gravity and height in use for the rest of the session.

**Decision.**
- **Inputs are checked where they enter `SlamSystem`**, and a refused one is dropped and counted by cause
  (`SlamSystem::input_rejections()`, a warning at the first, tenth, hundredth... of each):
  - IMU: finite, |accel| < 1000 m/s^2 (100 g) and |gyro| < 100 rad/s, far beyond any sensor's range;
  - barometer (rover and base station): finite and within 30-120 kPa (9 km up to beyond any sea-level record) in
    the sensor's unit, found from its first sample (see the amendment below);
  - odometry: a finite pose;
  - camera: depth and colour of the size they say, intrinsics and keypoints finite;
  - LiDAR: the points that are not finite are taken out of the scan, with their time offsets;
  - every stream: a stamp after the previous one received (repeated or backward stamps are dropped; the previous
    is the last received, kept or not, so a single stamp that jumps costs one more sample, not the stream). The
    odometry keeps its rule: after the last pose kept, which its interpolation needs.
- **A frontend pose that is not finite is a tracking loss**, not a pose.
- **`BaroFilter` ignores a pressure that is not plausible** itself, so that no caller can poison it.
- **Every change to a floor graph is one step.** `FloorGraph` checks a keyframe's pose, its odometry step and its
  noise before changing anything; a non-finite barometric height difference drops its own factor only; a gravity or
  plane direction that is zero or not finite is refused; a loop that is not finite is refused, and the gate is
  written `!(m2 <= chi2)`. The update itself goes through `commit`: if ISAM2 throws, or returns a pose that is not
  finite, the graph and the estimate are put back and ISAM2 is rebuilt from them. `add_keyframe`, `add_gravity`,
  `add_plane` and `optimize_batch` return a `Result`; a batch optimization that fails keeps the incremental
  estimate. The backend removes a refused keyframe from its registry (and a floor graph made for it), and
  `SlamSystem` does not make it: its id goes to the next one. A refused gravity prior is logged, its keyframe kept.
- **Gravity and height are used while fresh.** At each frame the pipeline notes whether the IMU and the barometer
  sent since the previous one, on the frame's clock (a sensor's own clock may be another). The IMU's gravity bounds
  the frontend's attitude and becomes a keyframe's attitude prior only within 1 s of its last sample; the
  barometer's height goes to a keyframe and to the floor manager only within 2 s. Before, a barometer that stopped
  before an elevator left the manager reading no change of height through the ride.
- **The node publishes no pose that is not finite** (the odometry and the floor's correction), with an error
  message; after the checks above it cannot happen, so the message asks for a report. The counters reach
  `/diagnostics` with C-14.

**Consequences.** The audit's hostile inputs (`robustness_test.cpp`, its harness ported) now cost only themselves:
the pose stays finite, the keyframes and the final pose are those of the clean drive (within 2 cm), and the map is
written. Clean data is unchanged: the 20 seeds of every scenario
(320 runs, one thread) give the same values as before this change, to the last bit, and the same 292 pass.

**Tests.** `robustness_test.cpp`, 21 tests: the floor graph (a NaN odometry step, barometric step, loop, keyframe; a
zero gravity vector; an update the solver refuses, rolled back), the barometer filter (an impossible pressure), the
system (NaN and impossible IMU samples, impossible pressures, a camera frame whose sizes do not match, stamps that do
not advance, non-finite LiDAR points, a barometer that stops, the counters by cause), the backend (a keyframe the
graph refuses leaves no trace; one refused on its way from a transition to a floor stays on no floor
and the others go on) and the checks themselves (`InputChecks.*`). On the code before this change, without
the counters and the new API, 10 of them fail; the camera, stamp and LiDAR-point cases fail only on their counters:
the old code read past the buffer or kept the point without a sign that tests can see (only a sanitizer would).

**Amendment (same release).** As first written the check refused a pressure in hPa, taking sensor_msgs/FluidPressure
at its word (Pa). Drivers do not: the ZED 2's barometer publishes 9.48 for 94.8 kPa (units of 1e4 Pa). Every sample
of the Summit's recordings was refused, the barometer was lost, and their elevator rides were measured by the IMU
alone (3.50 m for 3.92 m on E2, where the barometer gave 4.31 and 3.91). A height is a ratio of pressures: any unit
measures it once known. The unit is now the power of ten that makes the sensor's first finite, positive sample
30-120 kPa (`pressure_unit_scale`; the range spans less than a factor of ten, so at most one does), kept for the
run (base station apart); later samples must be plausible in it. A unit other than Pa is said once, and
`strataslam doctor` says it instead of failing. Limit: a first sample that is broken yet plausible in some unit
(0.5, read as 50 kPa) fixes the wrong one, and the barometer is then refused for the run, said by the count of
refusals. Tests: `InputChecks.APressureInADecimalUnitHasThePowerOfTenToPascals`,
`BaroFilterRobustness.APressureInAnotherDecimalUnitMeasuresTheSameHeight` and
`SlamSystemRobustness.ABarometerInAnotherUnitIsRead` (both fail as first written: no height).

## ADR-0101 · A map saved during the run is a copy

`~/save_map` called `finalize()`, the end of the run: it decided whatever was still open (a floor change the
odometry was measuring, a session not relocalized yet) and optimized every floor in batch on the live graphs. An
audit (2026-12-08: ROB-01, MULTI-16) saved during runs: a save in the elevator cabin left a ghost floor of one
keyframe and the floor reached at 6.0 m instead of 3 m; a save on the stairs closed the change there and the rest
was mapped on the floor left (one floor, 28 false loops); saves every 60 s in S15 left 114 keyframes out of the map
and floor 0 twice. Whoever saves during the run (an operator, an autosave, C-09) changed the run.

**Decision.**
- **Two operations.** `SlamSystem::snapshot()` is the map as it stands, and is `const`: every floor is optimized
  in batch on a copy (`FloorGraph::batch_poses()`, the same Levenberg-Marquardt as `optimize_batch` on the stored
  graph and estimate, which stay as they are). `finalize()` is the end of the run, as before: it decides what is
  open, optimizes the live floors and writes the map from them; called once, when the run is over.
- **What is undecided stays out, and stays open.** A transition not finished and a session not relocalized are not
  closed by a save: their keyframes are on no floor yet and are not in the saved map
  (`undecided_keyframes()` counts them; the node says how many). The map saved at the end of the run has them.
  The cabin's keyframes of a ride that ended are on no floor too, but for good (they never join a floor), so they
  are not counted: "on no floor" and "undecided" are not the same.
- **The node** saves with `snapshot()` on `~/save_map` and with `finalize()` when the run ends (Ctrl+C, the end of a
  bag).
- `finalize()` writes the same map as before, bit for bit: it builds the map from the live estimates after its own
  optimization, as it did (the 20 seeds of every scenario, 320 runs, give the same values as before, to
  the last bit).

**Consequences.** Saving is free of side effects: the audit's acceptance (saving at every phase of S07, S11 and
S15 gives the same final map, bit for bit) holds: a save every 5 s through the three runs leaves every keyframe on
the same floor, the same transitions and the same map. A map saved mid-ride holds the floor left,
optimized, and not the ride. Autosave (C-09) can call it.

**Tests.** `MapSnapshot.SavingDuringTheRunLeavesTheRunAsWithoutSaving` (two rides, a save every 2 s, some in the
cabin: the final map equals the one without saves, bit for bit; with the old save, `finalize()`, it fails with 4
floors instead of 2), `MapSnapshot.ARideStillOpenStaysOutOfTheSavedMapAndOpen` (a save in the cabin: one floor, no
transition, the cabin's keyframes left out and counted; the ride then ends on the floor above, nothing undecided),
`FloorGraphBatch.BatchPosesAreTheBatchOptimizationsAndLeaveTheGraphAsItWas`, and
`Scenario.SavingTheMapDuringTheRunChangesNothing` (S07, S11, S15, a save every 5 s, over 10 saves each: the
same keyframe floors, transitions, keyframes and placements as without saves; with the old save, `finalize()`, it
fails on S07 already: 298 keyframes on another floor, other transitions and another number of floors).

## ADR-0102 · The IMU's calibration is checked before it is trusted, and said

The IMU's mounting was learned from the motion (ADR-0058): the gyroscope's turns against the odometry's (Wahba), and
the heading about the vertical from the accelerations. An audit (2026-12-08: FUS-01, FUS-02, FUS-04, FUS-12, FUS-14,
ORQ-01) found it trusted too easily. A TF 5 deg off read 2.5 deg off and was "confirmed" (anything within 10 deg
was), and S06 got a false floor. A gyroscope's bias of 0.01-0.02 rad/s, integrated over turns mostly one way, read
as a tilt of the mounting, and a ground robot learned its IMU 26.8 deg off. On a recorded run (NUFR-M3F ISEC, the
Ouster's IMU) a right factory TF was replaced by a mounting 10 deg off from the turns, then 48.5 deg off with the
heading, and the map got 4 false transitions, 7 floors for 5 and a closure of -13.7 m. The node started without
the IMU when its first message came after the first scan, and took an empty `frame_id` silently. A vibrating IMU
measured rides with no warning. An IMU whose gravity disagreed with the LiDAR's floors was blamed on the
accelerometer even when a TF was off. Nothing in the map said which calibration the run had used.

**Decision.**
- **The gyroscope's bias is estimated with the mounting.** Each turn's gyro integral is `R^T r + b dt`; the
  least-squares `R` and `b` together are Wahba's problem on the sums less their bias part, `B - S Q^T / D`, and
  `b = (Q - R^T S) / D` (closed form, as Procrustes with a translation). The TF is a prior weighted on all the
  turning, so turns at one rate, where a bias and a tilt read the same, keep the TF's tilt.
- **The TF is replaced only if it explains the motion clearly worse.** The residual of the turns with the learned
  mounting and with the TF's, as a part of the turns: the TF is wrong only if it leaves more than twice the
  residual plus 3% (`Estimate::tf_fits()`). The same holds for the heading: the residual of the IMU's specific
  force, turned by a heading, against the base's (gravity along its up plus its acceleration), at the heading the
  accelerations ask for and at the TF's (`heading_tf_fits()`, twice plus 5%). The whole specific force is turned, not
  only the motion's part: a slope driven with the IMU half around leaves twice its gravity in the horizontal, which
  shows the heading. A gyroscope's bias the odometry took in tilts its up by a couple of degrees, and the
  accelerations then ask for a heading 20-30 deg off that explains them no better than the TF's.
- **"Confirmed" only within 1 deg of the TF.** Clean simulated runs measure at most 0.5 deg; on a walk the turns see
  only part of a TF's error (5 deg read 2.5, 3 deg read 1.5). Between 1 and 10 deg, or above 10 when the TF still
  fits, a WARN gives what the turns see and both residuals, keeps the TF, and asks to check it.
- **What makes the IMU's gravity disagree with the floors** (check_accel_bias) is named by the turns: if they put
  the IMU at least 1 deg (and a third of the disagreement) off the LiDAR too, a TF is off, the LiDAR's or the IMU's;
  if not, an accelerometer offset is more likely. The offset is applied as before (`accel_bias: auto`).
- **A vibrating IMU is said.** The vertical acceleration's noise density is measured on runs of samples (median of
  `var * dt`); if a 10 s ride's height error from it (`density * T^1.5 / sqrt(3)`) passes a quarter of the smallest
  floor change, a WARN gives it next to the profile's. Report only: nothing changes in the run.
- **The node waits for the IMU** when `sensors.imu.enabled` (a throttled WARN while it does), and warns once when its
  messages carry no `frame_id` (taken as mounted like the base).
- **The map keeps the calibration the run used**: `calibration.yaml` (manifest key `calibration`) with the
  extrinsics as given, and the IMU's mounting (learned, the TF's, or not trusted), accelerometer sign, scale and
  offset, the gyroscope's bias, the angle the turns put it from the TF, and its vertical noise density.

**Consequences.** On the audit harness (29 cases: S02, S06, S11 with IMU rotations of 1-12 deg, gyroscope biases
of 0.005-0.03 rad/s, a LiDAR 2 deg off, vibration) floors and ATE are the same in 27 cases. The two with a bias of
0.02 rad/s keep the TF (confirmed 0.3 deg from it), where they learned 26.8 and 35.8 deg wrong; S11's worst floor
height error goes from 2.75 to 2.18 m (its false floor stays: the bias tilts the odometry itself). TFs 2 deg off or
more are said, not "confirmed"; 1 deg off is confirmed (read 0.6-1.0). On NUFR-M3F ISEC (6 elevator rides, 5 floors) the Ouster's IMU is confirmed 0.4 deg from its TF:
6/6 rides, 0 false transitions (were 4), 5 floors (7), closure +0.12 m (-13.66), ends on the floor it started on.
The VN-100 is unchanged; the ZED is unchanged but for a closure of 1.10 m (1.05). Their TFs read 1.2 and 1.5 deg
off, with the accelerometer's gravity 1.4 and 1.3 deg off the floors: they are now said, not "confirmed".

**Tests.** `ImuMount.AGyroBiasOnTurnsOneWayIsNotTakenForATilt` (fails without the bias: 1.2 and 2.4 deg),
`TheTfIsWrongOnlyIfItLeavesClearlyMoreOfTheTurnsUnexplained`, `TurnsAtOneRateOnlyKeepTheTfsTilt`,
`AnOdometryTiltedOffGravityIsNotTakenForAHeading` (fails without the heading residual: the heading is learned some 30 deg off),
`TheMountingIsConfirmedOnlyWithinADegreeOfTheTf` (a TF 1.5 deg off: fails at 2 deg),
`ALidarOffItsTfIsNotBlamedOnTheAccelerometer`, `VerticalNoise.MeasuresTheNoiseDensityOnRunsOfSamples`,
`AVibratingImuIsSaidAndACleanOneIsNot`, `MapIo.TheCalibrationTheRunUsedIsSavedWithTheMap`, and the node's
`test_imu_start.py` (it waits for a late IMU; an empty `frame_id` is said).

## ADR-0103 · What the scans do not observe comes from elsewhere, or the loss is said

The LiDAR odometry flagged degeneracy (`Degraded`, ADR-0012) but gave it no consequence beyond an isotropic x10 on the
keyframe's odometry sigma. An audit (2026-12-08: MAT-01, MAT-02, MAT-06, PIPE-02) drove a featureless corridor
longer than the sensor's range: once its end wall was out of range the registration froze at 12.8 m while the robot
drove on to 53 m, with a "valid" pose, and with perfect wheel odometry as the prior too, below 1.25 m/s (the veto
was 0.10 m + 20 % of the step). A round room turning in place held the heading at 0 while the robot turned 860 deg,
`Good`. The x10 loosened the five directions a corridor measures well as much as its axis, and every keyframe of a
corridor with pillars in view, tracked to 2 cm, was `Degraded`.

The Hessian of the registration cannot tell these cases apart: GICP's regularized covariances give a direction
seen only along planes about 1e-3 of the best one's information, and the edges of what the sensor sees, which move
with it, add more (the frozen corridor's ratio was 0.0025-0.003, a corridor with pillars every 6 m 0.006). Nor can
the point-to-plane information alone: the noise of the normals, a few degrees, gives every wall point
(n . d)^2 ~ 0.007, as much as a wall 15 m away spread over a corridor's points.

**Decision.**
- **Observed = faced by surfaces.** For each scan, the directions of its translation and of its rotation, each with
  the other marginalized out (Schur complements of sum J J^T, J = [p x n; n], the rotation's against its reach
  sum |a x p|^2), and for each how many points lie on a surface facing it within 60 deg (|n . d| > 0.5; for a
  rotation, the motion a x p it gives the point). Fewer than `min_facing_points` (20): not observed. The frozen
  corridor has 2-8 (its normals' noise), the round room's turn none; an end wall 15 m away 41-50, pillars 48-154.
  `TrackingQuality::translation_facing` / `rotation_facing`.
- **Along what is not observed, the prediction.** The registration's motion along it is a false minimum; it takes
  the prediction's: the robot's odometry, the gyroscope for a turn, else the constant velocity. The scan is then
  `Degraded`.
- **Carried by nothing but the constant velocity, for one second** (`unobserved_carry_s`); then the scan is `Lost`
  (no pose), and the session restarts where it was (ADR-0013). It does not restart in the corridor: a frontend
  lost this way starts again only on a scan that observes every direction (with the wheels or, for the turn, the
  gyroscope, at once).
- **The odometry step's covariance follows what was not observed.** Each scan reports, in the base frame, the
  directions no surface faced; between keyframes their mean projector is accumulated in the odometry frame and
  given to the backend in the keyframe's frame (`KeyframeInput::unobserved`). The step's variance along a direction
  all scans missed is `degraded_scale`^2 times the nominal, a part of them that part of it, the rest nominal. A step
  whose scans faced every direction, or a camera's, keeps the rule of ADR-0012: x10 all round if its keyframe is
  `Degraded`. Shaping those too, along the Hessian's weakest translation, was tried and rejected: on the Summit's
  recordings the fused heights at the marks got worse on four of six (R2 0.19 -> 0.49 m); a Hessian weak by GICP's
  regularization says too little about the direction to tighten the other five.

ADR-0012 stands: the constant velocity is not pinned in a weak direction the scans observe (a stairwell's turn);
only where no surface faces it.

**Consequences.** Along a featureless corridor with the wheels, within 2 % of the distance at 0.5-1.5 m/s (it
froze: 1.8 m off after 15 m at 0.5 m/s, 16.8 m after 30 m at 1 m/s); without them, the loss is said a second after the end wall leaves
the range, where a "valid" pose was 1 m off and growing. On real recordings few scans lack a facing surface: on
NUFR-M3F ISEC 51 of 15397, all in the elevator cabins (their walls inside the 0.8 m minimum range), each among
observed ones; the six rides and the map score as before to the last digit. On the Summit's recordings (barometer
read, ADR-0100; tens of scans unfaced per run) the fused heights at the marks are 0.080, 0.021, 0.153, 0.084, 0.378
and 0.190 m on E1, E2, E3, E4, R1 and R2 (0.062, 0.082, 0.154, 0.280, 0.378, 0.190 before); the horizontal
metrics depend on where the marks were pressed and move both ways. Seeds 1001-1020 of the 16 scenarios: 292 of 320
pass, as before. S15 passes 20 of 20 (19), its worst ATE 0.17 m (0.87); S11's mean ATE is 0.103 m (0.114) with 18
of 20 (19): two seeds of its two-way floor placement trade places, and one fails a 4-DoF bound by 8 mm (0.108 m
against 0.10) with a lower ATE. The others score as before to the last digit.

**Tests.** `LidarDegeneracy.AlongAFeaturelessCorridorTheWheelsCarryTheUnobservedAxis` (20 m at 1.0 and 1.5
m/s, below and above the old veto's 1.25 m/s: within 2 % of the distance; before: 6.8 m off at 1 m/s), `AlongAFeaturelessCorridorWithoutWheelsTheLossIsDeclared`
(before: a "valid" pose more than 1 m off from 13.8 m on, never `Lost`), `PillarsInViewKeepTheCorridorObserved` (no
false alarm), `InARoundRoomTheTurnIsTheGyroscopesOrTheLossIsDeclared` (before: 23 deg off with the gyroscope),
`AStepAlongAnUnobservedCorridorIsUncertainAlongItOnly` (before: inflated all round).

## ADR-0104 · A loop whose scan fits as well elsewhere is refused

> A place that repeats beyond the map's edge has no rival in it: ADR-0272. RING5 has 41 loops in 1.4.1,
> not 158.

A LiDAR loop or relocalization was accepted on the registration of the scan against the candidate's submap alone:
enough of the scan within 1.5 m of it (fitness), a geometry that is not `Degraded`, and a small residual (ADR-0057).
None of these says whether the solution is the only one. An audit (2026-12-08, PIPE-03) registered scans of a
corridor with pilasters every 4 m to the candidate 4, 8 and 12 m away, or turned round: each was accepted at the
alias, fitness 0.98-0.99, residual 2 cm. End to end, a session relocalized after a blackout 17-64 m off and turned
180 deg, and without a blackout one loop left the path 4.15 m off, all without a warning.

**Decision.** Once a registration passes those tests, `LidarFrontend::rival_solution` looks for another solution
(`SystemTuning::loop_rival`): it registers the scan again, 10 iterations each, from seeds 2, 4, 6 and 8 m along
the submap's longer horizontal axis each way, 2 and 4 m along the other, and turned by 90, 180 and 270 deg about the
best solution.
One that converges at least 1 m or 15 deg from the best is a rival when it fits as well, by two tests, each blind
where the other sees:
- **The residual where the two overlap.** Of the scan's points within 0.5 m of the submap, at least 55 % (a loop's
  own `loop_min_fitness`), with a residual at most 6 times the best's (or 3 cm above it). With the registration's
  1.5 m reach the points of a scan shifted along a corridor past the candidate's find partners a metre off, and their
  residual hid the alias's fit: 0.13 against 0.015. A right solution of a scan taken elsewhere leaves 1-6 times the
  residual of one from the same spot; a wrong one, where the place differs, 10-100 times. What fits the residual
  but not the place is a solution slid along large planes: a room's floor, ceiling and walls fit 1.65 m off.
- **What the candidate saw through.** The submap is drawn as a range image from its origin: each point a disc a
  voxel across on its own plane (its normal), drawn into the 1 deg bins it covers, the nearest kept with the point
  it stands for. A point of the scan is judged against the plane of the surface its bin sees: more than 0.5 m in
  front of it, on the candidate's side, it lies where the candidate saw through and contradicts it; within 0.5 m it
  agrees; behind it, or in an empty bin, it says nothing. Of the points the image agrees with or contradicts, a
  rival contradicts at most 4 % more than the best. A right solution of a repeated place contradicts as much as the
  best, within 3 % in nine cases of ten (462 of them, 16 rings); a wrong one in a furnished room, 7.5 % or more
  above it (its end and its furniture in the candidate's free space).
  Only a point the candidate saw as a patch stands for a surface: its neighbours within two voxels spread across
  the view in both directions, the narrower spread at least a quarter of the wider. The points of one ring (a floor
  or a wall far along a corridor) lie on a line of the view, and the voxels of a corridor's far section on a plane
  facing it; their normals point anywhere across the view, and their discs stood across the corridor, 5 m nearer
  than its floor further on. With a 16-ring LiDAR they contradicted the right solutions of the audit's corridor
  6-12 %, the best under 1 %, and a session lost there was relocalized on a copy of it.
  Drawing points as round discs instead of on their plane stretched a floor seen at a grazing angle past the
  LiDAR's lowest ring, and comparing the range of the bin's centre ray instead of the plane misjudged a wall seen
  at a grazing angle, metres of range across a bin.

A rival refuses the loop or the relocalization (`SlamSystem::ambiguous_loops_refused`, and the `LOOPS` debug channel
logs it). The search runs only for a registration that passed: at most 15 more registrations, and the range image
only once a candidate passes the residual test. On a full 32 x 900 scan it takes 15-20 ms where a rival is found at
once and some 190 ms where none is (Release); keyframe clouds are sparser.
Three things keep that cost to the loops it could refuse. The backend's consistency test of the loop
(`Backend::loop_consistent`, the Mahalanobis gate `add_loop` applies) runs before the search instead of after it:
an inconsistent loop is refused without one, the same loops as before are accepted, and `add_loop` does not
compute the marginals again. The seeds register every fourth point of the scan (`RivalSearch::seed_stride`), the
tight registration all of them; and a seed that converges back to the best solution is not registered again.

**Consequences.** The audit's end to end (PIPE-03, 16 rings): without a blackout the path ends 0.03 m off, 4.15 m
before; its corridor repeats wholly, and its 8 loops, one at a copy, are all refused now. After a 4 s blackout at
55, 62 or 70 s the lost session is no longer placed on a copy (63.9, 19.7 and 4.1 m off before, at worst) and
stays a floor of its own: a session lost where the place repeats is joined to the map only where it differs. RING5
(seed 1): its 158 loops, none bad, as before. Seeds 1001-1020 of the 16 scenarios: 292 of 320 pass, as before;
S11 accepts one loop fewer in 11 of 20 seeds (an alias now refused) and moves by millimetres in the rest, S15 two
fewer in one (its worst floor 0.077 m, 0.087 before) and by less than a millimetre in four; the other fourteen
score as before to the last digit. The search made cheaper (the gate first, a quarter of the points for the seeds)
left the scenarios with LiDAR or loops (S01, S02, S10-S12, S15) as they were in 118 of their 120 seeds, and moved
two by 2 mm or less; the slowest test it made (a hand-held rig revisiting a room) takes 1.5 s, 2.9 s before and
0.9 s without the search.

**Tests.** `LoopAmbiguity.PilastersEveryFourMetresHaveARival` (the scans 4, 8 and 12 m on, and turned round: each
registers to the alias and passes the fit, as the audit found; each has a rival),
`LoopAmbiguity.WithSixteenRingsSeeingFarTheAliasContradictsAsMuchAsTheBest` (the audit's LiDAR, 16 rings seeing 40
m, and its 0.4 m pilasters: the alias is a rival with half the margin, 2 %; drawing every point against the bin's
centre ray, it needed 3.5-4 %),
`LoopAmbiguity.AFurnishedRoomHasNoRival` (revisits 1-2 m away, turned up to 57 deg: registered to the truth, no
rival), `LoopAmbiguity.ASessionLostInARepeatedCorridorIsNotPlacedOnAnotherCopy` (end to end: a session lost and
found again 12 m past what it saw; before, relocalized on a copy of the place, "relocalized" said; now refused, and
the session opens a floor of its own).

## ADR-0105 · A lost session is placed on another floor only when it could have changed floors, and only on one

Without a height sensor (no barometer, no IMU measuring floor changes, or one that fell silent) a tracking loss
may be a floor change nobody saw, an elevator ride, so relocalization looked at every floor: the first floor
where a candidate verified, in the order of their ids, took the session; and a session not relocalized opened a
new floor. An audit (2026-12-08, PIPE-01) walked three floors built alike with a LiDAR alone and covered it for 4 s
on floor 2, on a side it had walked on floors 0 and 1 but not yet on 2: the session was placed on floor 0, and the
rest of floor 2 was drawn in floor 0's map (142 keyframes, 18 loops across floors, ATE 2.44 m against 0.19 m
without the blackout), the log saying "relocalized".

**Decision.**
- **A floor change takes time.** A session blind for less than `SystemTuning::min_floor_change_s` (6 s) is on
  the floor it left, as with a height sensor: relocalization looks at that floor alone, and if it finds no place
  the session is kept there ("blind 4.0 s, too short for a floor change"). The shortest floor change is an
  elevator's: its doors close, it rides a floor, they open, 8-10 s (the simulator's, 10 s); a flight of stairs
  takes longer. Blind is from the last keyframe before the loss (or the last good frame, if later) to the first
  keyframe after it, the longest of the session's losses. A keyframe needs motion: a ride in a cabin the odometry
  tracks still (its walls move with the sensor) makes none, and may end in a short loss at its doors. Timed from
  the last good frame, the camera of S07 (no height sensor) was blind 1.8 s after its ride, and both floors were
  drawn as one: S07 passed in none of its 20 seeds (13 without the rule).
- **One floor, or none.** Otherwise every floor is a candidate, and each floor's first verified candidate is kept.
  A place that verifies on one floor places the session there; on two floors or more it does not tell them apart:
  the session is left unplaced (a warning names the floors, `SlamSystem::ambiguous_relocalizations` counts it) and,
  without a place of one floor, it becomes a floor of its own, merged with none.
- **Where it could have gone.** Kept on its floor, the session is also near where it was lost. Its keyframe before
  the loss, which the place recognition never offers (its 20 most recent places are not candidates), is tried
  first, registered from where the odometry puts the session. Any place that verifies is refused when it would
  move the session's start farther from where it was lost than `blind_speed_factor` (2) times the body's speed
  (the faster of its last 3 s before the loss and of the session since) over all the time blind, plus
  `blind_reach_margin` (2 m) and 5 % of the way since. The same audit's walk on the building with a ring
  corridor, blind 4 s, was relocalized on a bay 16 m along the corridor, and on floor 1 on the side across the
  ring, turned half round (15 loops 16-30 m off followed it): both copies fit as well, and the second is beyond
  the reach of the rival search (ADR-0104), whose seeds go 8 m. Neither is where a body walking 1 m/s could be.
- The log said "blind 0.0 s" of every session kept on its floor: it read the time after the session was cleared.

**Consequences.** The audit's walks with a 32-ring LiDAR: blind on floor 2 (seed 1), no loop across floors (18
before), its floor 2 ATE 2.03 m, which is the restart's (it leaves out the way walked blind); seed 3 is no longer
relocalized 16 m along the corridor (ATE 5.71 to 0.17 m); blind on floor 1, the session is no longer placed
turned round on the other side of the ring, and its wrong loops go from 15 to 2 (ATE 14.0 to 10.4 m): the two left
are within its floor, 90 deg off, accepted after the session was kept, a loop the graph cannot check without a
gyroscope (the bridge's 70 deg for 4 s blind). With 16 rings the stairs merge two floors before any loss, as before
(the odometry loses the climb, audit PIPE-04). Seeds 1001-1020 of the scenarios with losses, elevators or floors
built alike (S05-S07, S11, S12, S14-S17): as before to the last digit. A long loss on floors built alike where
only one other floor has walked the place is still placed there: only a height sensor tells the floors apart.

**Tests.** `FloorRevisit.ASessionBlindForLessThanAFloorChangeTakesIsKeptOnItsFloor` (blind 3 s: kept on its floor,
one floor; before, a new floor; blind 8 s: a new floor), `Scenario.ALidarLossOnFloorsBuiltAlikeIsNotPlacedOnAnotherFloor`
(the audit's walk, LiDAR blind 4 s on floor 1, 10 s on floor 2: every floor of the map holds one floor of the
building, no loop between two; 3 and 4 floors). `FloorRevisit.ASessionLostAfterAHeightSensorFellSilentIsNotKeptOnItsFloor`
now rides 8 s in the cabin (3 s before: shorter than any ride). `FloorRevisit.ASessionBlindForAFewSecondsIsPlacedWhereItCouldHaveGone` (a corridor whose bays
repeat every 30 m, blind 3 s at the copy of where the walk began: found again there, placed by its keyframe before
the loss; found 3 m on, kept where the odometry puts it; before, both placed in the bay 30 m back). `FloorRevisit.ARideTrackedStillInTheCabinIsNotTakenForAShortLoss` (tracked still for 10 s, then blind 3 s,
out in a hall never seen: a new floor; timed from the last good frame, kept on its floor).

## ADR-0106 · A floor change whose height the odometry lost is no evidence of the floor kept

Without a height sensor, a floor change is the odometry's height: a transition that ends back at the height it
left is no floor change, and its keyframes join the floor it left. An audit (2026-12-08, PIPE-04) walked three
floors built alike by their stairs with a 16-ring LiDAR alone: on each stair landing the registration lost the
height (Degraded, its z jumping 7-15 m/s between scans), and out on the floor above it took that floor for the
copy of it it had just left. On the second stairs it came back to the height it left: the transition ended as no
floor change, floor 2 was drawn in floor 1's map, and 26 loops joined them a storey off, without a warning.

**Decision.**
- **A height no body climbs is lost.** Between two samples of a transition whose odometry sees the vertical, a
  change of height faster than `FloorManagerConfig::max_body_vz` (2 m/s; stairs are climbed under 1 m/s, and a
  hand-held rig is lifted about as fast) is not motion: it is a jump. A transition that ends back at the height it
  left with its jumps adding up to `depart_dz` or more came back by jumps, not by a way down the odometry
  followed: its height is lost (`FloorEvent::height_lost`). Jumps that cancel (up and back) leave the height where
  it was: no floor change, as before. Not for an aerial platform.
- **Its floor is unknown, and so is a place that would tell it.** With no height sensor live, the climb's
  keyframes up to its last jump stay on the floor it left; those from it on, on the floor above until the
  transition settled (25 keyframes of the audit's walk), and the session that follows are a floor of their own,
  at the first keyframe after the transition, merged with none and chained to the floor left by no odometry; the
  log says it (`SlamSystem::height_lost_transitions`). It is not relocalized: floors built alike look the same at the same
  spot, and the floor left, the only one in the map when it happens on the first stairs, verifies. Placed by its
  place, the audit's walks put floor 2, and in two of three seeds floor 1 too, on floor 0 (25-42 loops a storey
  off).
- **Ambiguous once, ambiguous for good.** A lost session whose place verifies on two floors or more is a floor of
  its own at once. It waited for a place that verified on one floor only: on floors built alike that says only that
  the other floor's candidate was not found that time, and the audit's walk, ambiguous between floors 0 and 1 for a
  few keyframes, was then placed on floor 1, a storey off, with 25 loops after it.

**Consequences.** The audit's walks with a 16-ring LiDAR alone: no loop across floors (L3, seeds 1 and 2: 33 and
36 before; with a 4 s blackout on floor 2, seeds 1-3: 25, 41 and 36; on floor 1: 14), three floors, each holding one
level (four in one seed, whose second stairs lost the height too: a floor of its own), 70-72 keyframes of the
stairs on a floor (the 32-ring walks': 72-74; 354-559 before), the worst floor's ATE of L3 0.29 and 0.30 m (1.48
and 1.51 before). With 32 rings nothing changes. One loop 4.1 m off within a floor remains in the walks with a
blackout (none in those without, nor with 32 rings): it follows the session kept on its floor after the loss,
still open. The simulated scenarios (S01-S17, seeds 1001-1020): 292 of 320 pass, as before; 318 runs identical, two
differ in the fourth decimal of a floor's placement.

**Tests.** `FloorRevisit.AFloorChangeWhoseHeightTheOdometryLostOpensAFloorOfItsOwn` (a ground robot's odometry
climbs 0.6 m at 1.5 m/s and jumps back down a second later: driven on or back, a floor of its own; before, kept on
its floor, one floor; jumped up and back down instead: one floor, no warning);
`Scenario.StairsWhoseHeightA16BeamLidarLosesDoNotDrawTwoFloorsAsOne` (the audit's walk up three floors built alike,
16 beams, seed 1: one level per floor of the map, no loop across levels; before, floors 1 and 2 drawn as one, with
loops across them).

## ADR-0107 · An elevator's cabin is no place

In a ride the odometry did not see, the keyframes taken in the cabin, before the ride or during it, go to the floor
reached, under its level, where the cabin was (ADR-0098). They also became places of that floor: candidates of its
loop closures and of the relocalization of its sessions. A cabin looks the same on every floor. An audit (2026-12-08,
MULTI-18) rode an elevator up and back with a camera and a barometer (S05's building and ride, then a walk round the
floor and the ride down): the camera is lost in the cabin before each ride, and the session lost in the cabin
upstairs, kept on its floor by the barometer, was relocalized onto a keyframe of the cabin downstairs. A loop joined
the two cabins a storey apart (1.6 m between the two keyframes' true heights in the simulation), and `strataslam fuse`
received two contradictory measures of the floor's height: by default it rejected the ride down's (14.6 sigma), with
`--floor-height-prior` the ride up's, which was right, and the floor stood 2.9 m off.

**Decision.** The keyframes of a pending session that the end of a ride the odometry did not see assigns to the
floor reached (`open_tr.dz_from_sensor`) join its graph as before, but not its place databases (Scan Context, bag of
words): no loop closure or relocalization finds them. Keyframes taken in a cabin the odometry tracks through the
ride (an IMU measuring it) are transit keyframes, placed by height, as before.

**Consequences.** The audit's ride: no loop between the two cabins, and no relocalization in the cabin upstairs (one
visual loop more, within the floor). The simulated scenarios with rides and losses (S05-S07, S11, S12, S14-S17,
seeds 1001-1020): 180 runs identical; none rides back down.

**Tests.** `Scenario.AnElevatorCabinIsNoPlaceToRelocalizeOn` (the audit's ride, seed 5001: no loop between keyframes
more than 0.5 m apart in true height; before, the loop between the two cabins).

## ADR-0108 · A floor change's arrival that could be either of two levels is a level of its own

Each level's height is fixed by the first transition that reached it, from the level it left (ADR-0073): stairs
measured by the odometry and rides measured by the barometer or the IMU, each with its own error. A floor reached
again is the nearest level within a fixed tolerance (0.4 of the prior, 1.2 m for 3 m floors), or within twice the
uncertainty of the level and of the arrival when that is larger; only rides the IMU measures had any (5 % of the
ride). Stairs after stairs added their errors unseen. An audit (2026-12-08, MULTI-06) climbed eight floors built
alike by the stairs (the simulator's LiDAR odometry measures each flight 6-8 % short: the top level 1.5 m low) and
rode the elevator down six floors, which the IMU measured 5.6 % long: the arrival, 0.48 m over floor 0, was put on
floor 0 instead of floor 1, and 37 loops joined the two floors. The manager's own probe: stairs 0.25 m short a flight,
eight floors up, then a ride down to floor 1 or floor 2 arrived on the floor below.

**Decision.**
- **A climb the odometry measures has an uncertainty too:** 7 % of it (`kOdomClimbRelError`; stairs measured by the
  odometry differ by a fifth of a storey, ADR-0073; the simulator's, 6-8 %). A level's uncertainty is that of the
  level it was reached from and of the transition, as for IMU rides.
- **An arrival that could be either of two levels is neither.** The nearest level within the tolerance is the
  arrival's only while the arrival is known well enough to tell that level from the others: twice the uncertainty
  of the arrival and of the level under half the way to each other level. Otherwise it is a level of its own
  (`FloorEvent::level_ambiguous`), merged with none and not revised by the place (floors built alike look the same),
  with a warning naming both levels. Where the arrival lands does not decide: the audit's, 0.48 m over floor 0 and
  known within 1 m, looked surer of floor 0 than a ride of 9 m and three flights down (S15) of the floor it did
  reach, landing farther from it but known within about half a metre; a first rule, ambiguous when twice the
  uncertainty reached the half-way height, opened a fifth floor for S15's four. Without a model of the odometry's
  bias no rule tells which of the two it is; one level more is mapped, two are never drawn as one.
- The levels are not refined when a floor is reached again: the offline fusion (`strataslam fuse`) estimates them
  from every transition. A level reached again keeps the uncertainty it had.

**Consequences.** The audit's eight floors (seed 5001): no loop across floors (37 before), every map floor one
level, the worst floor's ATE 0.33 m (1.47 before), nine floors for eight: floor 1 reached by the ride is a level of
its own. Its six floors (the ride down to floor 1 arrived 0.99 m from it, under the 1.2 m tolerance by 0.21 m): seven
floors for six, as uncertain an arrival as the eight floors', where the 0.21 m margin was luck; no loop across
floors either way. Two floors by the stairs up and down twice: two floors, no loop across them. A long ride the IMU measures (5 %: past
about 15 m) to a floor known only through it now opens a level of its own. The simulated scenarios (S01-S17,
seeds 1001-1020): 320 runs identical.

**Tests.** `FloorManager.ARideDownFromStairsMeasuredShortIsNeverPutOnAnotherFloor` (eight floors by stairs 0.25 m
short a flight, then an IMU-measured ride down to each floor below: its floor or a level of its own; before, floors 2
and 1 were put on the floor below).

## ADR-0109 · A ride the barometer measures is known within a few tenths of a metre

A level reached by a ride the barometer measured carried no uncertainty of its own (ADR-0108 gave one to the rides an
IMU measures and to the climbs the odometry measures): an arrival matched an existing level within the tolerance
only. On the Summit XL's recordings the barometer reads a ride 0.01-0.60 m off (13 rides between floors 3.92 and
7.84 m apart, RMS 0.24 m, not growing with the ride: the 7.8 m one is 0.07 m off), the doors and the shaft's draught
moving the pressure while the cabin moves. In one recording (E3) the ride up read 4.52 m and the ride back down
3.84 m: the arrival, 0.68 m over the floor it had left, was over the 0.6 m tolerance. The place check of ADR-0073 put
it back on floor 0 until ADR-0104: its keyframes are the cabin's, which looks the same on every floor, and the
registration that matched them is now refused as one that fits as well elsewhere. The floor was mapped as a third
level, its loops with floor 0 lost.

**Decision.** A ride the barometer measures adds `kBaroRideM` = 0.3 m (one standard deviation, the worst recorded
ride at two) to the uncertainty of the level it reaches, as an IMU-measured ride adds its share of the ride: the
arrival matches a level within twice the combined uncertainty (ADR-0108), and is a level of its own when that
uncertainty cannot tell two apart.

**Consequences.** The recording (E3): two levels again, the ride back down on floor 0 by its height (no place check
involved), fused height at the marks 0.145 m RMS (0.447 m with the third level; 0.153 m before ADR-0104). The other
elevator recordings (E1, E2, E4: their arrivals within the tolerance) are unchanged, as are the simulated scenarios
(seeds 1001-1020: 320 runs identical; S05, the barometer's, rides once).

**Tests.** `FloorManager.ARideBackDownTheBarometerReadsAFewTenthsOffIsTheFloorItLeft` (the recording's two rides: back
on floor 0, two levels; before, a third level 0.68 m over floor 0).

## ADR-0110 · The floor a manual mark names is the floor reached

`~/mark_floor_change` takes the floor reached (`target_floor`: an existing floor, or -1 for a new one), but the node
never passed it on: every mark opened a new floor a storey above the current one. An audit (2026-12-08, MULTI-07)
marked a ride up and the ride back down to floor 0: the second mark opened floor 2, 3 m above floor 1, and the walk
back on floor 0 shared no loop or relocalization with its first visit. A target that does not exist also opened a
new floor, and a floor below the current one could not be opened at all.

**Decision.** The node passes `target_floor` on. `SlamSystem::mark_floor_change` returns an error, and changes
nothing, for a floor that does not exist or the floor the robot is on; the service answers `success: false` with the
message. A target of -1 opens a new floor a storey above the current one (the height prior, or
`min_vertical_change`), below it with the new request field `below`. On an existing floor the altitude continues from
its level, as a floor change detected by height does.

**Consequences.** A manual ride back to a mapped floor joins its graph and places. A client that sent a
`target_floor` other than -1 now gets that floor, not a new one; one that sent a floor that does not exist gets an
error.

**Tests.** `FloorManager.ManualChangeGoesToTheFloorNamed` (back to floor 0, a new floor below, a floor that does not
exist refused), `FloorRevisit.AManualMarkTakesTheRobotToTheFloorItNames` (a walk marked up and back: two floors, its
keyframes back on floor 0; before, three floors), and the node test of the handheld profile (`target_floor: 0`
answers floor 0, `target_floor: 9` is refused).

## ADR-0111 · A transition is closed by force only when its height neither settles nor moves

A transition was closed by force `max_transition_s` (120 s) after it opened, whatever it was doing. An audit
(2026-12-08, MULTI-02) waited 150 s on the landing half-way up S03's stairs: the transition closed there as no floor
change (1.5 m is half a storey), the floor's level moved to the landing, the second flight measured 1.5 m again, and
the two floors were mapped as one, with false loops between them (three seeds of three). A ramp climbed slowly, with
no stop at all, met the same limit before its top.

**Decision.** The limit counts from the latest of the transition's start, the last time its height settled (the calm
that decides a transition), and the last time its height moved by `depart_dz` from where it was then. The
height is the barometer's (its 1.5 s mean) when the transition had one, the odometry's otherwise: an odometry
drifting through a ride the barometer measures (ADR-0090) is no progress. A transition is closed by force when its
height has neither settled nor moved for `max_transition_s`, the case the limit is for (an odometry never calm on
terrain).

**Consequences.** A wait on a landing, however long, keeps the climb whole, and a climb the odometry follows is not
closed half-way however long it takes. While the robot stands on a landing the transition stays open: its keyframes
are transit keyframes until it ends. A climb slower than 0.5 m/s is still not seen as one (audit MULTI-17: the floor
reference follows it as drift); judging it per metre travelled took the odometry's drift for climbs on a recorded
elevator walk (Summit E2: a false ramp of -1.26 m and four levels for two), so it waits for a second sensor's
evidence (audit MULTI-05).

**Tests.** `FloorManager.AWaitOnALandingKeepsTheClimbWhole` (half a storey, 150 s on the landing, the other half:
one floor change of 3 m, two levels; before, closed on the landing).

## ADR-0112 · A ride that follows another within seconds measures from the first one's rest

A ride the IMU measures is integrated from the vertical acceleration at rest before it: the mean of the 5 s before its
push. Two rides with a stop of 1.5-4 s between them (a cabin that stops at a floor and goes on) put the first one's
brake in that window: the second ride's rest read about -0.2 m/s^2, its push 0.7 for 0.5 m/s^2 and its brake 0.3, which
never came back to rest; the ride was dropped and the robot left on the floor of the stop (audit 2026-12-08, MULTI-03,
a probe of the manager with an exact IMU; with 1 s the two rides were one, with 5 s and more each was right).

**Decision.** A ride whose push starts less than the window after the end of the last ride the IMU measured takes that
ride's rest as its own: the bias does not change in seconds.

**Tests.** `FloorManager.ARideThatFollowsAnotherAfterAShortStopIsMeasured` (two 3 m rides, up and up or up and down,
stops of 1.5, 2, 3 and 4 s: the robot 6 m up or back at 0 m, on a level there; before, left 3 m up).

## ADR-0114 · The floor height prior of the fusion holds between the levels

`strataslam fuse --floor-height-prior P` adds, between floors adjacent in height, a prior that they are a whole
number of P apart. It held between the floors' frame origins. A floor's frame is where its first keyframe was: on a
floor reached by elevator, in the cabin, which may not have reached the level yet (ADR-0098 keeps those keyframes on
the floor they arrive at). On S05 the floor reached by elevator was put 2.9 m from its place and the barometer's
right height was rejected as the outlier, in three runs out of three (audit 2026-12-08, MULTI-04).

**Decision.** The prior holds between the levels: the height the base stands at on each floor, in the floor's frame,
is the median height of its keyframes (most are on the level; a cabin's are a few). Between frame origins it is
`n P + h_a - h_b`, as the barometric height of a ride is applied between its keyframes.

**Consequences.** With floors whose frames begin on their level nothing changes. A map fused with
`--floor-height-prior` whose floors were reached by elevator fuses differently: the floors stay where the barometer
or the IMU put them.

**Tests.** `Fusion.TheFloorHeightPriorHoldsBetweenTheLevelsNotTheFrameOrigins` (a floor whose frame begins 2.9 m
under its level: it stays where the barometer puts it and every constraint is accepted; before, 2.9 m off).

## ADR-0115 · The fusion's covariances count only the constraints it kept

`fuse` rejects wrong constraints with GNC (a truncated loss) and reports each floor's covariance from the marginals
of the graph. The marginals were computed over the whole graph: a rejected constraint, no information at all,
narrowed them as much as a right one (audit 2026-12-08, MAT-07).

**Decision.** The marginals are computed over the factors GNC kept (weight over 0.5).

**Consequences.** With nothing rejected nothing changes. A floor whose constraints were rejected reports the
uncertainty of what is left, and a floor left with nothing says so (the marginals are unavailable).

**Tests.** `Fusion.ARejectedConstraintDoesNotNarrowTheUncertainty` (four anchor sets, one 5 m off and rejected: the
floor's covariance equals that of the three right ones alone; before, smaller).

## ADR-0116 · A transition's uncertainty is carried to the floors' origins

A transition records the relative pose between its last keyframe on the floor left and its first on the floor
reached, with its covariance there. The fusion's constraint is between the floors' frames,
`Z = T_fa_kfa * rel * T_fb_kfb^-1`, and it took that covariance as it was. Between the keyframes the yaw's
uncertainty is a rotation in place; at an origin metres away it is also a horizontal error of the lever arm. Right
transitions arriving 20 m from the origin were rejected in 27 % of the cases, 50 m away in 67 % (audit 2026-12-08,
MAT-03).

**Decision.** The covariance is carried with the adjoint: `rel * Exp(d)` gives `Z * Exp(Ad(T_fb_kfb) d)`, so the
constraint's covariance is `Ad S Ad^T`, the drift `fuse` adds included.

**Consequences.** A transition far from the origin of the floor it reaches weighs less on that floor's horizontal
position, as it should, and is not rejected for the lever arm. Near the origin nothing changes.

**Tests.** `Fusion.ATransitionsUncertaintyIsCarriedToTheFloorsOrigin` (stairs arriving 50 m from the origin: the
floor's variance across is that of the transition plus 50^2 times its yaw's; before, without the yaw's).

## ADR-0117 · A structure that fits as well slid along itself does not stack two floors

The fusion stacks two floors by their structure (ADR-0088): the best translation and heading of one's walls on the
other's, refused as ambiguous when another pose, apart from it, scores almost as well. Two straight walls slide
along each other: every translation along them scores alike for as long as the shorter stretch fits in the longer,
one hill and not two peaks, and the test saw no competitor. Of two walls 80 m long and 40 m of them, the answer was
an end of that ridge, 20 m off, "not ambiguous", with 0.4 m of uncertainty; with floors joined only by the
odometry's placement, `fuse` moved a floor 2-6 m along it (audit 2026-12-08, MAT-04).

**Decision.** The translations of the best heading that score within 5 % of it and join it are measured: their
spread along their longest axis, as the length of a uniform ridge (sqrt(12) times the standard deviation). Longer
than `exclusion_m` (3 m, what "elsewhere" means for the competitors), the structure does not say where along it the
floors stack: the match is ambiguous. With a prior from the transitions only the translations it allows count, so a
corridor is still stacked where they put it (ADR-0088).

**Consequences.** Floors whose common structure is a corridor or a straight facade are not stacked by it without a
prior that narrows them; they keep what their transitions or placement say, and are still listed as level
candidates. Structures with corners are not affected: their best translation is a peak.

**Tests.** `FloorStacking.AStraightCorridorDoesNotSayWhereAlongIt` (two walls 80 m long and 40 m of them: refused
as ambiguous, or flagged ambiguous when allowed; before, a pose 20 m off, not ambiguous);
`FloorStacking.TheTransitionsRuleOutThePosesTheyExclude` (a corridor with a narrow prior is still stacked).

## ADR-0118 · The fusion says when it moves a floor away from the live map's placement

The live map places every floor as it goes (ADR-0064); `fuse` places them again from all the constraints. When the
two differ, one of them is wrong: a transition measured short, a ride the barometer misread, a stacking. On S11 the
fused map left two floors 0.19 and 0.23 m low and its report said nothing (audit 2026-12-08, ARQ-02).

**Decision.** For every floor the live map placed, the fused pose relative to the root floor is compared with the
live one. Farther apart than three times the fused pose's standard deviation, and more than 0.2 m in height or
0.5 m across (closer, the two agree for any use of the map, however certain the fusion is), the report warns and
names the floor.

**Consequences.** A fused map that disagrees with the live view says so; which of the two is right is for the
transitions that reach the floor to tell. Nothing is changed in the result.

**Tests.** `Fusion.AFloorFusedFarFromWhereTheLiveMapPlacedItIsSaid` (the live map placed a floor 1 m too high and
the transitions put it right: a warning for that floor and none for the other; before, none).

## ADR-0119 · Same-level candidates are judged by the levels' heights

`fuse` lists two floors whose structure fits and whose heights are close as candidates for the same level, and warns
the user to confirm it with `same_level` (which releases the height of the transitions between them). It compared
the heights of the floors' frame origins. The frame of a floor reached by elevator begins in the cabin, at the
height of the floor left: two real floors 3 m apart were listed, their origins 0.01-0.06 m apart (S05, three seeds;
X02b, X04b; audit 2026-12-08, MULTI-11). Confirming it would have merged them.

**Decision.** The height compared is between the levels, where the robot stands on each floor: the origins' plus
the base's height on each floor in its frame (the median height of its keyframes, as for the floor height prior,
ADR-0114). The warning for an ambiguous stacking also says when the structure slides along itself (ADR-0117)
instead of naming a competitor it does not have.

**Consequences.** A floor reached by elevator is no longer a candidate for the level it left. Floors whose frames
begin on their level are judged as before.

**Tests.** `Fusion.FloorsWhoseFrameOriginsAreCloseButNotTheirLevelsAreNoCandidates` (origins 0.1 m apart, levels
3 m: no candidate, no warning; before, listed).

## ADR-0120 · A map is written beside its directory and put in its place whole

`write_map` wrote into the map directory in place, file by file, and removed only the global cloud. A map saved
where another was (a fixed `output.map_dir`, two saves within a second, a map saved again after `strataslam fuse`)
kept the other's floors, keyframe clouds and `fused/` folder; the readers took them as part of the new map, and the
export and the viewer used the old fusion (audit 2026-12-08, ARQ-01: a 2-floor map written over a 3-floor one read
back with the third floor and 176 orphan clouds). The old `manifest.yaml` stayed while the new map was written, so
a run killed then left a mix that looked complete.

**Decision.** The map is written whole into a hidden directory beside its own (`.<name>.writing-<pid>-<n>`), the
file system is flushed (`syncfs`), and the new directory takes the old one's place in one step
(`renameat2(RENAME_EXCHANGE)`; on a file system without it, the old one is moved aside first). The old map is then
removed. Files in the old directory that are not the map's (a user's anchors, notes) are copied into the new one
first. A directory that is not empty and holds no `manifest.yaml` is refused rather than written into. A hidden
directory left by a run killed while it wrote is removed by the next write.

**Consequences.** A map directory always holds one map, the last one saved whole. Saving costs a flush of the file
system and, when a map is replaced, the removal of the old one. A map directory pointed at a folder with other
contents now fails to save, with a message, instead of mixing the map into it.

**Tests.** `MapIo.ASavedMapReplacesTheOneInItsDirectoryWhole` (a 1-floor map over a 2-floor one with a `fused/`
folder and a user's file: reads back as the new map, without the second floor or `fused/`, with the user's file;
before, the old floor and folder stayed); `MapIo.AMapWhoseWritingFailsLeavesTheOneBefore` (a write that fails before
the swap leaves the old map, and no hidden directory); `MapIo.ADirectoryThatHoldsNoMapIsNotOverwritten`.

## ADR-0121 · A map whose files disagree is refused

The readers checked the manifest, the format version, the floors listed and the format of every row and binary,
not whether the files agree: the C++ reader took every cloud and payload in a floor's folders, with or without its
keyframe, and parsed `nan` as a number; `validate_map` only checked that five files exist. A truncated
`keyframes.csv`, a duplicated row moved 50 m, a NaN pose, the clouds of another map were read as valid: `fuse` and
`eval` ran (ATE NaN, or 49.9 m), `export` made a grid twice as large or left a floor out, all with code 0 (audit
2026-12-08, ROB-07 and ARQ-06; 18 of 23 damaged maps were valid to `validate_map`).

**Decision.** A floor's files are checked against each other and against the manifest: the keyframe count the
manifest lists, every keyframe once, every number finite, every quaternion unit (within 1e-6), and no cloud, depth
cloud, payload or edge of a keyframe the floor does not have. A transition's numbers must be finite. The C++ reader
refuses such a map with the file named; `validate_map` (Python) lists the same problems, and `export` and `eval`
stop on them. An empty manifest is a format error, not an exception.

**Consequences.** A damaged map fails to load instead of giving wrong results. A keyframe without a cloud is still
valid (a camera's keyframes have none). A map edited by hand must keep the manifest's counts.

**Tests.** `MapIo.AMapWhoseFilesDisagreeIsRefused` (seven damages of a valid map, each refused with the file
named; before, all read); `test_cli_tools.py::test_a_map_whose_files_disagree_is_invalid` (the same in Python, and
an empty manifest).

## ADR-0122 · A live run can save its map as it goes

A live run kept its whole map in memory until it stopped: a crash, an out-of-memory kill or a power cut lost all of
it, and only Ctrl+C or `~/save_map` wrote it (audit 2026-12-08, ROB-08 and PERF-09). The map could not be saved as
it went: saving closed the run, until the snapshot of ADR-0101 (audit C-05); and a map written over another could
mix with it, until ADR-0120.

**Decision.** `output.autosave_period_s`: on a live run, every so many seconds the map as it stands (the snapshot of
`~/save_map`, the run untouched) is written into the run's folder, named by `output.map_dir` when the first one is
written. The processing waits for the copy of the map, not for its writing, which a thread of its own does; an
autosave is skipped when nothing was mapped since the last one or the last one is still being written. The map
saved when the node stops goes to the same folder (ADR-0120 replaces it whole), so a run leaves one map. After
`~/discard_map` nothing more is autosaved, and the node says where the last autosave stays. With `bag:=` there is no
autosave: the bag is saved at its end and can be run again. It was 0 (never) by default (300 since ADR-0217): each autosave pauses the
processing as `~/save_map` does (a batch optimization of every floor and the global cloud), which on a large map
can last long enough to drop scans from the subscription queues until the ingest no longer blocks (audit C-14).
Values outside [10 s, 1 day] are refused.

**Consequences.** With it set, a run that dies loses at most one period and what was still undecided then (a floor
change under way). A run that autosaved and stops saves into the folder of its first autosave, not one named when it
stops. Each autosave costs a pause of the processing and, while it is written, a copy of the map in memory.

**Tests.** `test_autosave.py::test_a_killed_live_run_leaves_its_last_autosave` (a live run of a 25 s bag with a
10 s period, killed with SIGKILL after the bag: a valid map whose last keyframe is less than one period before the
bag's end; before, no map); `Rules.NumericRanges` (the range) and `ProfileWriter.ReadsBackAsTheSameConfiguration`.

## ADR-0123 · Live input is taken in a thread of its own and counted

The node ran every callback in the container's one thread, with subscription queues of 5 (`SensorDataQoS`). While
a scan, a keyframe, a loop closure or a save was processed, DDS kept the last 5 messages of each topic and dropped
the rest, and the node neither knew nor said: a save lost about 190 IMU samples and 5 scans, the IMU lost 1.7 % at
1x and 29 % at 4x (audit 2026-12-08, ROB-02 = PERF-04, FUS-09). There was no `/diagnostics` and no counter (ROB-14),
and losses before the node (the transport) were silent too (PERF-05). An offline run reads the bag in order and
lost nothing, so it did not predict a live one.

**Decision.** Live, the sensor subscriptions (LiDAR, camera, IMU, barometer and its reference, external odometry and
its TF) belong to a callback group spun by a thread of its own, which only counts each message and queues its
processing. The executor of the node processes the queue in the order the messages came, every 2 ms for at most
50 ms at a time, with the services and the timers; the SLAM's state stays in that one thread. The queue holds at
most 100 scans and 60 camera frames (megabytes each); beyond, the oldest is dropped and counted, as the processing
is then a whole queue behind. A gap in a sensor's stamps of more than 2.5 periods (its period followed from the
stamps) counts the periods missing as missed before the node. `/diagnostics` has every sensor's received, dropped,
missed, waiting and rate, once a second, WARN when something was lost in it; the log says each loss, and the
summary of a save has the counts. The camera's synchronizer runs in the ingest thread; offline (`bag:=`) nothing
changes. Every sensor topic is subscribed best effort, which matches any publisher, and, once a second, reliable
when every publisher of the topic is (best effort again if one is not), as `ros2 bag record` does: on one machine a
best-effort subscription lost 69 % of the scans a reliable publisher sent, which a reliable one received (PERF-05).

**Consequences.** A busy node loses no input; it catches up after the pause. The DDS queues are deeper (50 for
scans and frames, 1000 for the rest) for a moment when the ingest thread itself is late. Memory grows with the
backlog, at most the queue's size. A reliable subscription makes a reliable publisher resend what was lost, as it
does for any reliable subscriber it has. The switch to reliable is a new subscription, made once a publisher is seen
(within a second): what that publisher sends in the moment between is lost, once, and `/diagnostics` counts it.

**Tests.** `test_live_input.py::test_a_busy_node_loses_no_imu_and_counts_what_it_gets` (a 25 s bag played live with
two `~/save_map` in the middle: every IMU sample of the bag reached the node, none dropped, all republished on
`/strataslam/imu`, `/diagnostics` counts them, and the node's subscription to the bag's reliable `/imu` is
reliable; before, each save lost the samples of its pause beyond 5, and the subscription stayed best effort).

## ADR-0124 · A robot's odometry that comes late takes odom -> base

Who publishes `odom -> base` was decided once, at the first pose: the robot if TF already had its odometry then, the
node otherwise. A robot whose odometry started a moment after the node (a driver slower to come up, a launch in
another order) was left with two publishers of `odom -> base`, the node's from the SLAM and the robot's from its
wheels; the base jumped between them in every TF consumer (audit 2026-12-08, ROB-11).

**Decision.** Live, while the node publishes `odom -> base`, it watches `/tf` in its ingest thread (ADR-0123) for a
transform from `robot.odom_frame` it did not send: another child of `odom`, or `odom -> base` at a stamp the node
never published (it keeps the last 2000 it did). At the next pose it hands `odom -> base` over to that node, as if
its odometry had been there from the start: it publishes `floor_<k> -> odom` as the correction on top of it and its
own odometry in `strataslam_odom`, and says so. It does not go back.

**Consequences.** The tree has one parent for the base whatever started first. The correction changes frame once,
at the hand-over: a consumer of `strataslam_odom` sees it appear then. A node that publishes a transform from `odom`
to an unrelated frame would also make the node hand over; nothing does that in REP-105.

**Tests.** `test_tf_tree.py::test_a_robot_odometry_that_starts_late_takes_odom_to_base` (wheels from the 15th of 30
scans: the node starts publishing `odom -> base_link`, says that another node publishes it, stops within 0.6 s of the
first wheel transform and publishes `floor_0 -> strataslam_odom`; before, it published `odom -> base_link` to the
end).

## ADR-0125 · A LiDAR's per-point times are read in its driver's convention

The node took a float time field as seconds and an integer one as nanoseconds, and counted every point from the
earliest, the sweep starting at the message's stamp. Drivers differ: Ouster writes nanoseconds as an integer from
the stamp, Velodyne seconds as a float up to a stamp at the sweep's end, Hesai and RoboSense seconds on the clock,
Livox nanoseconds on the clock as a float. A float in nanoseconds made the deskew move each point by its twist times
up to 10^8 "seconds"; a sweep stamped at its end was placed a sweep (0.1 s) late against the other sensors (audit
2026-12-08, FUS-10).

**Decision.** `sweep_times` (core, `input_checks`) reads the convention from the times. The unit is the field
type's (seconds for a float, nanoseconds for an integer) when the sweep lasts 1 us to 0.5 s in it, else the first of
nanoseconds, microseconds and seconds in which it lasts 1 ms to 0.5 s. The times are on the stamp's clock when that
puts the sweep's start nearer the stamp than counting them from it does (a simulation's clock at 1000 s included):
the sweep starts at the earliest, used only within 1 s of the stamp. Otherwise they count from the stamp: the sweep
starts at the stamp plus the earliest, before the stamp for one stamped at its end, and times more than 0.5 s off it
are not used. The scan is stamped with its start. The node says at the first scan what it found (field, unit, clock or
stamp, the sweep's length and start); times that fit nothing, or that are not finite, are not used (the scan is not
deskewed) and the node says why.

**Consequences.** A sweep stamped at its end now carries the time of its first point, and the odometry the time of
the sweep's start, as for the other conventions. Integer nanoseconds and float seconds from the stamp, the most
common, give the scans they gave.

**Tests.** `InputChecks.PerPointTimesInEveryDriversConvention` (the four drivers' conventions, nanoseconds on a
simulation's clock and microseconds, and four kinds of times refused);
`test_malformed_clouds.py::test_per_point_times_in_a_drivers_convention` (the node on clouds with float nanoseconds
on the clock and with float seconds up to the stamp: what it says, and the odometry stamped at each sweep's start;
before, neither).

## ADR-0126 · Every sensor takes a time offset

No sensor's stamps could be corrected: a LiDAR 50 ms late against its IMU doubled the trajectory's error in
simulation (S02, ATE 0.013 -> 0.029 m), without a word, and a camera without hardware synchronization is often that
far off (audit 2026-12-08, FUS-15).

**Decision.** `time_offset` (s) in every sensor's section, default 0, at most 1 either way: the SLAM adds it to the
sensor's stamps as they come in (a copy of the measurement only when it is not 0), live, offline and in the
simulator alike. The simulator can stamp the LiDAR late (`lidar_clock_offset_s`), to test it.

**Consequences.** A known offset is corrected by the profile. It is not estimated: a wrong value is as harmful as
the offset it was meant to take out. The barometer's base station keeps its own stamps.

**Tests.** `Scenario.ALidarClockOffsetIsTakenOutByItsTimeOffset` (S02 with its IMU: a LiDAR 50 ms late makes the
ATE at least 1.3 times larger; with `time_offset: -0.05` it is within 10 % of the run without the offset);
`Rules.NumericRanges` (the range); `ProfileWriter.ReadsBackAsTheSameConfiguration`.

## ADR-0127 · A camera whose images do not fit together is said

The node took every image as rectified (it reads K, not the distortion), read a 16UC1 depth in millimetres, and
looked up each keypoint's depth at the keypoint's pixel. A camera_info with distortion was used without a word (23
px at the edge of a VGA image for k1 = -0.1); a colour image larger than the depth (1280x720 against 640x480) read
the depth at pixels not the keypoint's, and its detection mask was ignored; a depth of another size than its
camera_info was dropped without a word (audit 2026-12-08, FUS-11).

**Decision.** The node warns once when the camera_info has a non-zero distortion coefficient, naming the model and
the coefficients and pointing at the rectified topics. A frame whose depth is not of the camera_info's size, or
whose colour image is not of the depth's, is dropped with a warning (every 5 s) that says the sizes and what to
use. A 16UC1 depth stays in millimetres, as REP 118 has it.

**Consequences.** A camera used through its raw topics is said at the start instead of mapping worse. A camera
whose colour and depth differ in size no longer maps wrongly; it maps not at all until its depth is aligned to the
colour image.

**Tests.** `test_color_encodings.py::test_a_camera_whose_images_do_not_fit_together_is_said` (distortion, a colour
image twice the depth's size, a depth half its camera_info's: each said in the log; before, none was).

## ADR-0128 · The IMU kept for the floor manager is bounded

The IMU samples since the last floor update were kept for the floor manager's vertical acceleration. In `mode:
single` or `planar` the floor manager is never fed, so they were never taken and grew by 39 MB an hour. With floors,
a LiDAR or camera down for an hour kept the whole hour (audit 2026-12-08, ROB-09).

**Decision.** The samples are kept only when the floor manager takes them (`multifloor` in `floors` mode and
`imu.floor_changes`), and 10 minutes at most. Without frames for that long, a ride's acceleration is long over.

**Consequences.** Memory does not grow with the IMU. Maps do not change: nothing read the samples in `single` and
`planar`, and no frame comes 10 minutes after the last in a run that maps.

**Tests.** `SlamSystemRobustness.AnHourOfImuDoesNotPileUp`: an hour of IMU after 20 scans grows the heap by less than
2 MB in `single` and less than 12 MB with floors. Before, it grew by about 40 MB in both.

## ADR-0129 · The loop gate's covariance comes from iSAM2's Bayes tree

The consistency check of a loop needs the joint covariance of its two poses. It built `gtsam::Marginals` over the
floor's whole graph for every candidate, which means eliminating the whole graph again each time. That took 41 ms
per candidate at 8000 keyframes and grew faster than the graph (audit 2026-12-08, PERF-01, also ROB-10 and
PIPE-08). A keyframe tries up to 10 candidates.

**Decision.** The joint covariance is taken from the Bayes tree that iSAM2 already holds (`ISAM2::joint`): the
marginal of the two poses' lowest common clique and their shortcuts to it. When the tree does not hold both poses,
or its answer is not a positive-definite information, the whole graph's marginals are the fallback.
`gtsam::JointMarginal::fullMatrix` is in the keys' sorted order whatever the order asked. The old code paired it with
`[H_from H_to]`, which was right only when `from` < `to`; it always was in practice, since the candidate is the
older keyframe. The fallback now builds the matrix block by block.

**Consequences.** Per candidate, measured with another job running: 9.6 → 2.7 ms at 1000 keyframes, 29.5 → 3.9 ms at
4000, and 83.2 → 6.4 ms at 8000. The covariance is the tree's, linearized where iSAM2 last relinearized rather than
at the current estimate. Where the two differ, the gate's distance changes slightly.

**Tests.** `FloorGraphCovariance.TheJointOfTwoPosesIsTheWholeGraphsMarginal` compares a square of 125 poses with a
loop against `gtsam::Marginals` on the same factors: six pairs in both orders, adjacent and far apart, agree within
1e-6 relative.

## ADR-0130 · A loop candidate's clouds are prepared once

Each loop candidate is registered from two starts (the graph's guess and the scan context's yaw), and an accepted one
is then searched for a rival solution (ADR-0104). Every registration prepared both clouds again: downsampling,
normals, and the submap's kd-tree. Most of a candidate's time went there (audit 2026-12-08, PERF-06: 65 % of a
lap's time in loop closures, stalls of 100-200 ms).

**Decision.** `LidarFrontend::prepare_clouds` prepares a pair once. `register_clouds` and `rival_solution` take the
prepared pair, and the candidate's starts and rival search share it. The versions that take two clouds remain and
prepare them as before.

**Consequences.** One preparation per candidate instead of two or three. The results are the same to the last
digit: the preparation is deterministic and the registration does not change it.

**Tests.** `LoopAmbiguity.APreparedPairRegistersAsItsClouds`: in a corridor with pilasters, two starts give the same
pose, inliers and residual, and the same rival, from the prepared pair as from the clouds. A side with fewer than 50
points is still refused.

## ADR-0131 · A ground robot's base does not move along its own vertical axis

In an elevator cabin the Summit stood still before its first ride. Its scans saw the cabin's walls and little that
faced the vertical: the Hessian's smallest eigenvalue sat at the degeneracy threshold, with 20 to 30 points facing.
In one scan each, a registration called Good put the base 0.48 m and then 0.60 m higher. The keyframes kept the jump,
the ride started from it, and the two floors above inherited it: E4's second and third floors stood 0.75 m too
high. ADR-0061's bound acts only on Degraded scans, and these were not (audit 2026-12-08, ORQ-02; trace in the
maintainer notes). Moving the scan's stamp by 10 ms moved E4's error between 0.29 and 0.61 m: the jump landed
differently, and it was always there.

**Decision.** For `robot.platform: ground`, when fewer than 200 points of a scan face the base's own z axis
(`vertical_facing`; its floor and ceiling barely seen), the frontend takes the part of the scan's motion along
that axis out. The wheels cannot move the base that way. The axis is halfway between the previous pose's and the
new pose's. On a ramp the base is tilted, so the climb is its forward motion and stays. The rule applies to Good
scans too: a bound of a few centimetres per scan was not enough, because the registration falls into the same
false minimum from each start and would climb by the bound every scan. With the floor in view the registration's
height stands. A first version applied the rule to every scan, and on E4's ground floor after the last ride, with
the base tilted about 2° wrong after a re-levelling, the height climbed 1.7 m in 43 s of driving. The floor manager
took it for a ramp and opened a level that was not there. The registration on the floor is what corrects such a tilt.

**Consequences.** In a cabin the LiDAR odometry stays at the height it entered with, as it should: it measures
against the cabin, and the ride is the floor manager's (ADR-0070). A ground robot on a lift whose walls the LiDAR
does not see moving with it (an open platform) sees its floor, and the rule does not act. In E4 the rule acted in
the three cabin stays and in two short stretches at the start and the end; on open floor a scan had 489 points
facing up (median), in the cabin 20 to 100. E4's height error at the marks fell from 0.61 m to 0.11 m (0.37 to
0.05 m fused), with its three levels. Against the same build without the rule: E1 0.13 to 0.06 m (0.12 to 0.04 fused); R1, R2 and NUFR-M3F's
ISEC building (six rides, none false) unchanged. E2 went from 0.19 to 0.29 m (0.09 to 0.13 fused) and E3 from 0.31
to 0.46 m (0.13 to 0.20). In both the barometer reads the ride up 0.4 to 0.6 m longer than the storey (4.30 and
4.52 m for 3.92; the ride down within 0.1 m), with the rule as without it, and the cabin drift the rule removes had
taken part of that back. Neither reading is stable: moving the LiDAR's stamps by 5 ms either way moves E2 between
0.10 and 0.29 m without the rule and between 0.28 and 0.33 m with it, and E3 between 0.31 and 2.01 m without it (its
second floor merged into the first once in three) and between 0.46 and 0.56 m with it. In the simulator nothing
changes (297 of 320 runs pass either way): its ground robots see their floor.

**Tests.** `LidarFrontend.AGroundRobotsBaseDoesNotRiseAlongItsOwnAxis`: a second scan of a shaft, its floor out of
view, that the registration places 0.2 m higher. Without the rule the base rises 0.2 m; with it, it stays within
1 mm, and x and y are the registration's. `LidarFrontend.AGroundRobotOnARampClimbsWithItsForwardMotion`: 0.3 m
forward on a 5° slope rises 0.026 m with the rule.
`LidarFrontend.AGroundRobotSeeingItsFloorKeepsTheRegistrationsHeight`: in a room, its floor in view, a 0.05 m rise
the registration sees stands.

## ADR-0132 · A scan that does not observe the vertical takes its height from the IMU

On a stair landing the scans see the walls of the stairwell and little that faces the vertical. In S11 the height
then slid down about 1 m over 20 Degraded scans, each step under ADR-0061's bound (30 m/s², 0.3 m a scan at
10 Hz), and the next flight climbed it back when the steps came into view (audit 2026-12-08, ORQ-02;
`strataslam_probe_lidar` on the frontend alone). Scans called Good wander too: on a landing with 40 to 100 points
facing up, the height moved by ±0.1 m. `pin_degenerate` keeps the constant-velocity prediction along the weak
direction, and it diverged where a flight starts or ends (ADR-0012).

**Decision.** When the IMU is trusted, the pipeline gives the LiDAR frontend the base's acceleration along up,
gravity taken out, averaged over the samples since its last pose. Ground robots are left out: ADR-0131 holds their
height. The frontend carries the accelerometer's double integral P(t) from scan to scan, its offset taken out (its
mean along up out of confined spaces, over 30 s). Over the last second of scans that observe the vertical (at least
`vertical_facing` points facing the base's z axis), the registered heights are fitted to z = c + v (t - t0) + P(t).
A scan that does not observe it takes that fit's height, for up to `imu_vertical_carry_s` (3 s) after the last scan
that did. The fit's velocity follows a flight's start and end, which the accelerometer measures. A first version
pulled a velocity a fifth of the way to each Good scan's; on a stair step the accelerometer's 0.7 m/s jumps landed
in the scan before, and it entered a landing at 0.85 m/s instead of 0.735. In a confined space nothing is carried:
the LiDAR measures against the cabin, and the floor manager counts the ride (ADR-0070). There, when the scan does
not observe the vertical either (its floor and ceiling within the LiDAR's minimum range), the base's height is held
(`confined_holds_height`): the cabin moves with the base. In S11 the registration's height drifted in the cabin by
0.10 m without the IMU and by 0.33 m with it, and the floor reached by the elevator was placed that much off (its
fused 4-DoF error 0.110 m, over the scenario's 0.10 m). Held, it is 0.079 m with the IMU as without it, and the
live map's height error of that floor 0.12 m instead of 0.37 m. Ground robots are held by ADR-0131 already.

**Consequences.** S11 and S15, seeds 1001-1005: the ATE of S11 fell from 0.068 to 0.033 m (mean); S15's stayed at
0.05 m. The storeys' heights did not change: every storey still reads about 0.2 m short, climbing and descending.
That shortfall is not the landings'. Two causes were found and neither is fixed here. Arriving on a floor by the
stairs, the scan's floor is registered onto the underside of the same slab, seen from below while climbing (the
simulator's slab is 0.2 m thick). A map that tells a surface's two faces apart (normals oriented to the sensor,
opposite-facing pairs rejected) recovered 0.06 m of it in S11 but made S15 worse (two of five seeds failed), and was
not kept. On the steps themselves each flight reads about 7 % short, the nearest-neighbour bias of a registration on
a repeated sawtooth. A filter that blends the IMU into every scan's height reached 2.91 m of 3.0 in S11, but it put
the elevator rides the IMU feels into the odometry, which the floor manager counts already; it would need to know
when a ride is under way. Over 3 s an accelerometer offset of 0.02 m/s² that the 30 s mean has not taken out yet
moves the height by 0.09 m. Without an IMU, ADR-0061's bound acts as before. Over 320 runs (S01-S17 but S04, seeds
1001-1020) 298 pass against 297 without it: the same failures but S11/1001, whose floor reached by the elevator
stood 1.37 m too high. S11's ATE fell from 0.064 to 0.030 m (mean), S15's went from 0.047 to 0.050 m, and no other
scenario changed. The recordings at hand (Summit, NUFR-M3F ISEC) are of ground robots, which this ADR leaves out.

**Tests.** `LidarFrontend.InACabinThatDoesNotObserveTheVerticalTheHeightIsHeld`: the scans of a cabin's walls, a
handrail and a light say the sensor rose 0.1 m; held, the height stays and the horizontal motion is the
registration's. `LidarFrontend.AWeakVerticalTakesItsHeightFromTheImu`: a sensor climbs a shaft at 0.5 m/s. After ten
scans that see its floor and ceiling, five show only the walls and a small box, where they stood at the tenth.
Without the IMU the height stops at 0.42 m. With an IMU that says the climb went on, it reaches 0.70 m.

## ADR-0133 · Floors less than half a storey apart get no height prior; a storey off the prior is said

> Outside a tenth of the prior the measured height wins since ADR-0158. The level a ride by the IMU is known to depends on
> its noise since ADR-0270.

`fuse`'s height prior between floors adjacent in altitude has a standard deviation of 0.10 m (ADR-0015), below an
elevator's measured height (0.20 m) and a stairwell's (0.15 m and its drift). With one measurement per pair of floors
the prior wins: storeys 3.6 m high, measured by the IMU, came out 3.12 m apart with `floor_height_prior: 3.0`, and
nothing said so. Two floors 0.3 m apart (one level mapped twice, a mezzanine's step) were held a whole storey apart,
because the number of storeys between them could not be 0 (audit 2026-12-08, MULTI-08).

**Decision.** Two floors less than half a storey apart get no prior, and `fuse` says so. When the measured heights
put two floors farther from the prior than a tenth of the height it expects (or its sigma, if more), `fuse` warns
that the floors are not that high or a height was measured wrong. The sigma stays at 0.10 m. The audit asked for
0.3 to 0.5 m and the prior out of GNC, so that it never outvotes a measurement; that waits for the stairwell's
LiDAR bias, which the prior corrects, to be fixed at its source (ADR-0132: about 0.2 m short per storey). In S11,
seeds 1001-1020, the fused map's floors are within 0.062 m of the building on average (worst 0.085 m) with 0.10, and
0.144 m (worst 0.188) with 0.3 and 0.159 m (worst 0.209) with 0.4: 1 and 0 of 20 runs within the scenario's 0.10 m.
S07 did not change. A profile whose storeys are not all `floor_height_prior` high should leave it `null`; the
warning names the floors.

**Consequences.** The fused map no longer stacks a duplicated level or a mezzanine a storey up, and a wrong prior or a
wrong measured height shows in the warnings (the Summit's barometer reads its rides up 0.4 to 0.6 m long: ADR-0131).
A right measurement the prior outvotes is still outvoted.

**Tests.** `Fusion.AStoreyHeightOtherThanThePriorIsWarnedAbout`: two floors 3.6 m apart by an elevator, prior 3.0:
warned; 3.2 m apart: not. `Fusion.FloorsLessThanHalfAStoreyApartGetNoHeightPrior`: two floors 0.3 m apart stay
0.3 m apart (they were 3.0 m apart), with no prior between them and a warning.

## ADR-0134 · The images kept for colouring stay within a memory budget

To colour the points a keyframe's own image missed, each keyframe keeps its RGB-D image until the map is saved
(ADR-0069): 7 bytes a pixel, 2.2 MB at 640x480 and scale 1, 0.55 MB at 0.5. Nothing bounded it. The memory grew with
the keyframes, by 13 to 32 GB an hour at 5,900 to 14,400 keyframes an hour, until the node ran out of memory and the
map was lost (audit 2026-12-08, PERF-03: 2.73 GB after 1,204 keyframes of a simulated run).

**Decision.** `fusion.colorize_memory_mb` (1024 MB) bounds the images kept. Over it, the image a newer image
repeats goes first: the same session and floor, the two cameras within 0.5 m and 20 degrees. Then the oldest goes.
Colouring at save time uses the images still kept, and points that only dropped images saw stay grey. A keyframe's
own colours are taken from its full image when it is made, so they never depend on the budget. The first drop is
logged once. 1024 MB holds about 465 images at 640x480 and scale 1, and 1,860 at 0.5. A repeated view loses little
colour, because the image that repeats it sees the same surfaces. Dropping by age after that is predictable, and the
keyframes it affects keep their own images' colours.

**Consequences.** The memory a camera adds to a run is bounded. A run under the budget is unchanged to the bit. Past
it, the map's colours come from fewer images. The trajectory and the map's geometry never depend on it.
The audit's simulated run (S10 four times, a 16x360 LiDAR and a 640x480 camera, 1,204 keyframes, one
thread) held 2.73 GB before saving and peaked at 2.91 GB. It now holds 1.23 GB (peak 1.41 GB) with the default and
0.43 GB (peak 0.63 GB) with 256 MB, with the same keyframes and the same 117 loops.

**Tests.** `ColorImageStore.StaysWithinItsBudgetDroppingTheOldest`,
`ColorImageStore.AnImageANewerOneRepeatsGoesBeforeTheOldest`,
`ColorImageStore.ATurnedCameraOrAnotherFloorIsNotTheSameView` and `ColorImageStore.AnImageOverTheWholeBudgetIsNotKept`
(the store), `PlanarScanWithCamera.TheImagesKeptForColouringStayWithinTheirMemory` (640x480 images: within 1024 MB
the images around colour what each keyframe's own image missed; within 1 MB none is kept and the map has its own
images' colours only, where before every image was kept), `Rules.ColourImagesMemory` and
`ProfileWriter.ReadsBackAsTheSameConfiguration`.

## ADR-0135 · A route driven again adds no keyframes

The LiDAR's keyframes were made by distance and angle (0.25 m, 10 degrees) and never removed: a route driven again
added as many keyframes as the first time. The memory, the graph and the loop search grew with the time driven, not
with the area mapped (audit 2026-12-08, PERF-02: 290 keyframes a lap of an 83 m ring, lap after lap; about 50 to
95 kB a keyframe).

**Decision.** A LiDAR keyframe is not added where the map already has one. The test uses a keyframe of the same
session and floor, at least 10 s older, within 0.5 m and 20 degrees of where the graph puts the scan. The scan must
register on the map around that keyframe (its neighbours, as a loop does) and pass the loop test (ADR-0057,
ADR-0104: fitness, residual, no rival pose), within 0.2 m and 3 degrees of the graph. The chain is then re-anchored on that keyframe: the next keyframe added is linked
from it by the registration, and the live pose and `floor -> odom` follow it. Coming off a keyframe just added, the
registration also enters the graph as a loop to it, checked like any loop, so the route's end is tied to the place
it came back to. When any test fails, the keyframe is added as before, and a larger drift is closed by the usual loop
search. Never while a floor change, a loss or a frontend restart is open, in a confined scan (a cabin), nor after
scans that did not observe a direction (ADR-0103). A floor change or a loss takes the floor's last keyframe as where
it started, its odometry pose and its time; the anchor's are the first pass's. So when one starts while the chain is
anchored, the latest keyframe the revisit did not add is added first. The thresholds are tuning (`SystemTuning::revisit_*`); `revisit_distance: 0` adds every
keyframe.

**Consequences.** A robot patrolling a mapped route keeps the map it has: the keyframes, the memory and the loop
search stop growing with the time driven. What changed in a place since it was mapped is not added (a moved object
stays where the first pass saw it). The route driven again stays in the saved trajectory: each scan anchored
instead of added is written to the floor's `revisits.csv` (its stamp, its anchor and its pose in the floor frame, from
the anchor's), about 100 bytes where a keyframe took 50 to 95 kB. `strataslam_tools.mapio.read_trajectory` merges it
with `keyframes.csv`. Camera keyframes are unchanged.

S02's ring driven four times: 319 keyframes instead of 1,204, ATE 0.021 m, no false loop. A single lap of S02 has 287
instead of 328 (the start driven again at the end), ATE 0.015 m. Seeds 1001-1020 of the 16 scenarios: 297 of 320
pass against 298, every scenario's mean the same but S15's ATE (0.050 to 0.052 m). S15 seed 1008 fails: a floor
placed 5.08 degrees off the truth, the limit 5, where it was 1.05. S15's placements moved both ways (seed 1012: 4.62
to 1.25 degrees; 1016: 1.06 to 2.77); in 1008 the revisit ended 10 s before the elevator.

**Tests.** `Scenario.ARouteDrivenAgainAddsNoKeyframes`: S02's ring driven four times adds at most 1.2 times the
keyframes of one lap (four times as many before) and meets S02's criteria; the saved map has the route driven again
in `revisits.csv`. `FloorRevisit.TheFloorToOdometryTransformCarriesTheCorrectionOfTheGraph`: the TF follows the
anchor (the robot drawn within 2 cm of the truth). `MapIo.TheRouteDrivenAgainIsSavedBesideTheKeyframes`,
`test_the_trajectory_has_the_route_driven_again` and the map validation cases (an unknown anchor, a quaternion that
is not unit). `FloorRevisit.ALossWhileAnchoredStartsFromWhereTheRobotWas`: a loss on a route walked again first adds
the keyframe not added, where the robot was (before, the loss started from the anchor, the first pass's).

## ADR-0136 · Without a prior, a climb walked is a level once it is walked on or left the other way

Without a floor height prior, a change of `min_vertical_change` (1.5 m) or more that settles is a level. The landing
half-way up the stairs of a storey of 3.0-4.0 m is 1.5-2.0 m up: a wait of 10 s on it opened a level there, and the
storey was mapped as two (audit 2026-12-08, MULTI-13, a probe of the manager: waits of 3 and 6 s were right, 10 s
gave three levels for two). Five of the seven profiles have no prior. Raising `min_vertical_change` does not help:
storeys of 4 m have landings at 2 m. A first rule (a climb walked is a level only once `plateau_travel_m` is walked
on it) broke seven tests: up the stairs, along a corridor shorter than that and down other stairs, the upper level
never closed and the whole excursion was no floor change.

**Decision.** Without a prior, a climb walked (not a ride, where the robot stands in the cabin and the odometry
follows under half of the height, nor an aerial platform's vertical flight) whose height is a level's is decided by
what follows it, as a landing lies between two flights the same way:
- walked on for `plateau_travel_m` (10 m) at its height: a level;
- left the other way (back down after a short corridor, up from a basement's): a level, closed at the plateau's
  height and barometer, once the plateau has been kept `settle_s` (2 s; it starts some 2 s after the last step).
  The way back opens a transition of its own at the next sample, before a keyframe can be taken on the floor
  reached: the last keyframe taken on the plateau becomes that floor's first (`FloorEvent::arrival_until`), the
  climb before it is placed as a transition's keyframes are, and those after it go with the way back;
- left the same way: a landing, and the transition goes on;
- forced (`max_transition_s`, the end of the run): decided as before.
A ride is a level when it settles, as before; with a prior nothing changes (half a storey is no whole number of
floors).

**Consequences.** A climb without a prior ends some 10 m after the top of the stairs, or where the robot turns back,
instead of 5 s after it settles: the keyframes taken meanwhile are transit keyframes until then, and go to the floor
reached. A robot that stops at the top keeps the transition open until it moves on or the run ends. Up to a landing,
a wait there and back down the same stairs is a level, as it was before this rule. A ride the barometer measured
inside a transition the odometry's drift had opened was first taken for a climb walked
(`ElevatorRide.AFloorReachedAgainTakesItsLevelNotTheOdometrysDrift`): the odometry's share of the height tells them
apart, as `close_transition` tells an elevator.

**Results.** The simulated scenarios have a prior: seeds 1001-1020 of every scenario are as before (297/320). On the
Summit recordings, whose profile has no prior, E1-E4 and R2 (and their fused maps) are as before, and so are the
six rides of NUFR-M3F ISEC with the VN-100. R1, up the ramp, goes through the building's outdoor mezzanine, more
than 10 m of it, before the last climb to P2: before, the level closed 5 s after the ramp's top, and the last
0.52 m fell within the level tolerance, so the mezzanine and P2's floor were one floor. Now the mezzanine is a
level, closed once walked on, and P2 another, 0.60 m above it by the odometry (fused: +3.16 and +4.20 m, P2 being
3.92 m). The campaign's score counts P1 and P2 only (the mezzanine's height was never measured), and reads three
levels for two. Closing a level walked on at its plateau's start instead gave the same fused map.

**Tests.** `FloorManager.WithoutAPriorAWaitOnTheLandingIsNoFloor` (storeys of 3.0, 3.4 and 4.0 m, waits of 10, 20
and 60 s on the landing: one floor change of a whole storey; failed before),
`FloorManager.WithoutAPriorAPlateauLeftTheOtherWayIsALevel` (up 3 m, a 6 m corridor, down again, and the same from a
basement: two transitions, the first at the plateau's height),
`FloorManager.WithoutAPriorTheMinimumVerticalChangeDecides` (no level while standing at the top).
`FloorRevisit.ANewLevelNearAFloorStaysWhenItsPlaceIsAnother` covers the arrival on the plateau's keyframe (one
transition recorded instead of two without it). Tests whose robot stood still at the top now walk on before the
floor is checked.

## ADR-0137 · The jumps of the robot published in `map` are measured

The robot the node publishes in `map` (`map -> floor_<k> -> odom -> base_frame`) moves at once when the correction
changes: a loop closure, a route driven again (ADR-0135), a floor reached again, which keeps the placement it was
given when it appeared (ADR-0075), so the drift its loop closures corrected shows there in one step. `odom` does not
jump with them, and a controller that works in it does not see it, but a planner or a costmap in `map` does. The
scores measured where the map puts the keyframes (ATE, floor heights, placements), never how the published robot
moved between two outputs: a change that made it jump more passed every check. A remark on the project's
PlotJuggler video asked about it (Z snaps around stairwells that look fine in the ATE).

**Decision.** At each output, the robot's odometry pose is carried into `map` by this output's `map -> odom` and by
the previous one's; the distance between the two is how far the robot jumped without moving (horizontal, vertical
and heading). Jumps on one floor and jumps where the floor changed are kept apart (`OutputContinuity`). The node's
placement of the floors (ADR-0075) moves to the core as `LiveFloorPlacement`, unchanged, so that the node and the
simulator publish the same:
- the node logs at the end of a run the largest jump on a floor, its 99th percentile and heading, and the largest
  where the floor changed (its vertical part too), and writes each jump of 0.05 m or 1 degree and more to
  `output_jumps.csv` beside the map;
- every simulated scenario reports `output_jump_max_m`, `output_jump_p99_m`, `output_jump_max_yaw_deg`,
  `output_floor_change_jump_m` and `output_floor_change_jump_vertical_m`, after each LiDAR or camera frame as the
  node publishes; `scripts/run_seeds.py` lists them for every scenario (the floor change ones for the multi-floor);
- the Summit XL campaign's score (outside this repository) reads the file.
No bound is set yet: the numbers below are the reference a change is compared with.

**Consequences.** Nothing published changes: the TF and the maps are the same (the seeds' other values are
identical). A map saved by the node has one file more, optional for a reader.

**Results.** Seeds 1001-1020 of the 16 scenarios: every value reported before is the same, seed by seed (297 of 320
pass, as before). On a floor, the largest jump is 0.0-0.3 m on average per scenario (worst 0.98 m, S15), S12's 1.1 m
(the session joined again after the camera's blackout); the 99th percentile is under 0.04 m everywhere. Where the
floor changed it is 0 in every scenario but S15, where the walk comes back down to floors it left: 0.34 m on average,
0.61 m at worst. The Summit XL recordings and NUFR-M3F ISEC map as before, and show what the seeds do not: on the
four elevator recordings the robot jumps by 1.3-4.3 m on a floor and 1.1-2.4 m (0.1-0.4 m of it vertical) where the
floor changes, with 46-105 jumps of 0.1 m and more per recording; on the two ramp recordings by 0.14 and 0.22 m, none
where the floor changes; on ISEC by 3.1 m on a floor and 3.5 m, all vertical, where the floor changes. The 99th
percentile stays at 0.02-0.06 m: these are a few large corrections, not noise.

**Tests.** `LiveFloorPlacement.*` (the first floor is `map`; a new floor goes where the floor left has the robot; a
floor reached again keeps its placement; a floor without its anchor waits for it), `OutputContinuity.*` (a fixed
correction does not jump; a correction changed on a floor is a jump of the robot, a 2 degree turn 5 m away 0.17 m;
a jump where the floor changed is kept apart; an output of a floor not placed is not measured; the 99th percentile;
the CSV). `Scenario.TheRobotPublishedInTheMapIsMeasuredAtEveryFloorChange` (S03: the outputs are measured, the floor
changes seen, the values reported). `test_node_with_profiles.py`: the saved map has `output_jumps.csv`.

## ADR-0138 · Live, a colour image and a depth image far apart are no frame

A bag pairs each colour image (or feature frame) with the depth image of the closest stamp within 25 ms, below half
the period of a 15-30 Hz camera. Live, `message_filters`' ApproximateTime pairs the closest messages it has,
however far apart: a stream that drops frames, or a colour and a depth stamped by two clocks, gave pairs of two
instants, and each keypoint was lifted with the depth of the other (audit 2026-12-08: the live RGB-D pairing has no
bound).

**Decision.** Live, a pair whose colour (or feature) and depth stamps are more than 25 ms apart (`kPairTolerance`,
the bag's) is dropped, counted, and said every 5 s with how far apart. The camera_info is still taken as the
synchronizer pairs it: drivers stamp it as they will, and the bag takes the latest. Not the synchronizer's
`setMaxIntervalDuration`: it bounds the camera_info too, and a camera whose camera_info is stamped apart would give
no frame at all.

**Consequences.** A camera whose two streams come apart maps with the frames that fit, and says so, instead of
mapping with depths of another instant. A bag is unchanged.

**Tests.** `test_color_encodings.py::test_a_camera_whose_images_do_not_fit_together_is_said[apart]` (the colour image
60 ms after the depth: said in the log; before, nothing).

## ADR-0139 · Live, the floors are placed by their transitions

Live, each floor was placed in `map` once, where the robot first reached it, by the odometry of the ride or the stairs
that took it there, and kept there. The fusion that places the floors of a saved map by all their transitions (ADR-0089)
ran only at the end: a floor reached by a ride whose odometry drifted stayed off by that drift for the whole run (audit
2026-12-08 C-13: the live placement differs from the saved one by up to 3 m in the simulated two-building run).

**Decision.** `SlamSystem::online_placement()` runs the same fusion live, on the floors' keyframes and transitions
without their clouds, whenever a transition, a loop closure or a floor is added; the node and the simulator publish
its placements, re-rooted so that the first floor the robot stood on stays `map`. Stacking by level and the merging of
floors at one height are left to the saved map. The fusion now takes a floor's height from its keyframes outside every
transition the floor is in, from or to: the keyframes of an elevator cabin or of the steps of a ramp are the ride, not
the floor, and live they made a floor's level move with the last ride (a 3 m jump on one floor in the simulated
elevator run). A saved map whose floors have such keyframes is placed by its levels too. A floor the fusion places by
the height prior alone, its transitions rejected as outliers and nothing else measuring it, keeps its fixed placement:
the prior is a guess, the transition was measured (in the simulated flight, a transition closed at the take-off left
the whole climb in the floor reached, whose level the fusion then took halfway up and put a storey off).

**Consequences.** The published placement follows the fusion: 0.02-0.10 m off in the two-building run (2.9-3.1 m
before), 0.11-0.16 m in the ramp run (0.30-0.81 m), and the same or better in the others. A floor moves in `map` when a
later transition corrects it: the jump where the floor changes is that correction (2.9 m in the two-building run; on
the recorded runs 0.45-1.8 m, against 0-3.5 m before). The jumps on a floor, the trajectory and the saved maps are
unchanged on the simulated and recorded runs.

**Tests.** `FloorRevisit.TheFloorsArePlacedOnlineByTheirTransitions` (one floor: no placement; two: the second at the
height of the ride), `LiveFloorPlacement.TheFusedPlacementsReplaceTheFixedOnes`,
`LiveFloorPlacement.TheFusedPlacementsKeepTheFirstFloorAsTheMap`,
`LiveFloorPlacement.FusedPlacementsWithoutTheFirstFloorOrBeforeAnyOutputChangeNothing`,
`Fusion.TheKeyframesOfTheTransitionsAFloorIsInAreNotItsLevel` (a floor reached by an elevator and left by a ramp: at
its level, not at the cabin's or the ramp's, and every constraint accepted; before, its height was rejected),
`Fusion.AFloorPlacedByTheHeightPriorAloneIsSaid` (that flight: the transition rejected, the floor said),
`Fusion.AFloorAnotherMeasurementPlacesIsNotPlacedByThePriorAlone`.

## ADR-0140 · A restart in a transition keeps the body's turn out of the frame's change

When the odometry restarts during a transition (ADR-0086), the poses of the transition from before the restart follow
the change of the odometry's frame, `restart * last_pose^-1`. The restart pose carries the turn the gyroscope measured
in the blind time: that turn is the body's motion, and it was counted as the frame's. The transition's relative pose
then lacked it, and the floor reached was placed off by it (the simulated flight through the atrium, seed 1003: the
camera lost halfway up while the drone turned 8.6 deg, the floor 9.9 deg off once the live map placed it by its
transition, ADR-0139; the saved map's fusion the same).

**Decision.** The frame's change is taken against the last pose turned by the gyroscope's turn, as the restart pose is:
the correction of the graph and the re-levelling are the frame's, the turn is the body's.

**Consequences.** A transition whose odometry restarts while the robot turns keeps the turn in its relative pose. A
restart without a gyroscope, or without a turn, is unchanged. The gyroscope's error over the blind time now reaches
the transition as it already reached the odometry: in the simulated elevator ride with a camera and an IMU, where the
body does not turn, the floor is placed where the odometry placed it, 0.61 deg off on average over 20 seeds (0.40 with
the turn dropped, which removed that error by chance).

**Tests.** `Scenario.AFlightThatLosesTheCameraWhileTurningKeepsTheTurnInItsTransition` (S09 seed 1003: the floor 1.3
deg off; before, 9.9 deg).

## ADR-0141 · A session pending on the floor it kept is that floor's when the robot leaves it

After a tracking loss the session's floor is pending until a place decides it (ADR-0013, ADR-0105). When a height sensor
was sending all along, or the robot was blind too briefly for a floor change, the floor is known to be the one it was
on; the session still waits for a place to join it to that floor's graph. If the robot starts a floor change first, the
climb's keyframes joined the pending session, and when the change ended the whole session went to the floor reached, its
first keyframe, still on the floor left, taken as that floor's first and as the transition's arrival. The floor reached
then had the climb in its own frame: its level was measured halfway up, and the fusion put it a storey off (the
simulated flight through the atrium, seed 1005: the camera lost at the take-off, the floor 2.7 m low in the fusion, the
live map kept from it only by ADR-0139's guard).

**Decision.** When a floor change starts while a session is pending on a floor it is known to have kept (`floor_kept`,
the same test the relocalization uses) and leaves that floor, the pending keyframes are committed to it, joined to its
last keyframe. The climb's keyframes are then the transition's, as without the loss, and the floor reached starts with
its first keyframe on its level.

**Consequences.** A loss shortly before a floor change, with a height sensor or a short blindness, no longer puts the
change into the floor reached. A session pending without that knowledge is unchanged: which floor it was on is still
unknown when the change starts.

**Results.** Seeds 1001-1020 of every scenario: 297/320 as before, no run passes or fails differently. Two scenarios
change. S09 seed 1005 is the case above. S05 (two identical floors, an elevator, camera and barometer: a session is
pending when the ride starts, on a floor the barometer kept) changes on every seed: the ATE goes from 0.045 to 0.030 m
and the published placement from 0.20 to 0.08 m and from 1.3 to 0.7° (means). The robot's published pose now moves 0.06
m (at most 0.11 m) when the floor changes, where it moved none: before, the floor reached took the ride in its own
frame. The Summit recordings E1-E4, R1 and R2 (and their fused maps) and the six rides of NUFR-M3F ISEC with the VN-100
score as before.

**Tests.** `Scenario.AFlightThatLosesTheCameraAtTheTakeOffClimbsInItsTransition` (S09 seed 1005: every keyframe on its
floor, the published floor 0.11 m off in height; before, 96 % and 0.37 m).

## ADR-0142 · The barometer's veto of a walked climb is set by the two sensors' uncertainties

With a barometer, a walked transition whose odometry height exceeds the barometer's by more than 1.5 m plus a quarter of
the odometry's height is the odometry's drift (ADR-0090): the transition takes the barometer's height. The fixed margin
was set for a 3D LiDAR without an IMU drifting 15-27 m on one floor. A Summit XL with camera and wheel odometry (E4b,
2026-12-03) drifted 1.83 m down over 70 m of its first corridor while the barometer read +0.08 m: 1.91 m of difference,
under the 1.96 m margin. The slow drift crossed the climb detector's long slope (2.5 %), the transition closed as a ramp
to a floor that is not there, and the run mapped six levels for three. 0.6.0 had the same drift and stayed under the
slope by chance.

**Decision.** The odometry and the barometer disagree when their difference exceeds three standard deviations of it: the
barometer's reading (`kBaroRideM`, 0.3 m, ADR-0109) and its weather drift over the transition (1 m an hour), and the
odometry's climb (`kOdomClimbRelError`, 7 % of its height, ADR-0108). The constants move to file scope, shared by the
level assignment and the veto. A 1.83 m drift is now vetoed (margin 0.98 m); stairs of 3 m with the barometer 0.4 m
short are still 3 m (margin 1.10 m); the drifts of ADR-0090 are vetoed as before.

**Consequences.** A walked climb the barometer measured more than about 1 m short (3 m stairs) to 2.3 m short (10 m)
takes the barometer's height and the altitude drops the difference. Without a barometer nothing changes.

**Results.** E4b: three levels for three (six before), the height error at the marks 0.23 m (2.35 m before; fused, 0.033
m against 1.76 m). The other 25 real recordings of the campaign (Summit XL E1-E4, R1, R2, E3b, RR, ramps and elevators;
the hand-held rig; Tiago; NUFR-M3F ISEC; Odyssey; VBR) and the 16 Elevator-VIGS sequences end as before, transition for
transition. Seeds 1001-1020 of every scenario: 297/320, every run identical.

**Tests.** `FloorManager.ASlowDriftTheBarometerDoesNotSeeOpensNoRamp` (1.9 m of drift over 65 m with the barometer flat:
one floor; before, a ramp to a second).

## ADR-0143 · Two levels differ by the transitions between them

ADR-0108 gave each level an uncertainty against level 0: that of the level it was reached from and of the transition. An
arrival matched a level within twice the hypotenuse of its own uncertainty and that level's. Both carry the transitions
they share: an arrival from a level, compared with that same level, counted the level's uncertainty twice, though their
difference is the transition alone. The Odyssey car parks climb 12 m of ramps to a deck (7 % of it, 0.86 m) and then
1.03 m to a split level, a plateau lived on: 0.6.0 opened a level for it, 0.7.0 matched it to the deck (within 2.4 m)
and kept the split level's keyframes on the deck's floor, its heights 1 m off (ParkingGarage1 ATE 0.92 to 1.50 m).

**Decision.** The levels are a tree from level 0: each level keeps the level it was first reached from and the variance
of that transition. An arrival from level a against level b is uncertain by its transition and the transitions on the
path between a and b (`level_var_between`); what both share, the path to their common ancestor, is not in their
difference. Against an ancestor of the level left, as for a ride back to the floor a ride left (ADR-0109) or a ride down
stairs climbed one by one (MULTI-06), nothing changes; against the level left, only the transition counts; against
levels on another branch, their shared transitions no longer count. A level opened without a measure (an unobservable
change, a mark) is its parent's level, with no variance of its own.

**Consequences.** Fewer arrivals are taken as their own level or as ambiguous: those that were by a double count. A
level reached again keeps its place in the tree.

**Results.** Odyssey: ParkingGarage1, 2 and 3 have their split level again, three levels each (two in 0.7.0); the ATE
against the public reference is 0.98, 0.47 and 0.62 m (1.50, 0.50 and 0.63 m in 0.7.0; 0.92, 0.47 and 0.55 m in 0.6.0).
The hand-held rig's 1117 recording (four floors) maps six levels for seven: its ride down from the false ramp's level
(ADR-0142's case without a barometer) no longer opens one of its own and lands on that level. The other real recordings
of the campaign and the 16 Elevator-VIGS sequences end as before; seeds 1001-1020 of every scenario: 297/320, every run
identical.

**Tests.** `FloorManager.ASplitLevelAboveATallClimbIsNotTheLevelItLeft` (12 m up, a deck, 1.2 m up to a split level:
three levels; before, the split level was the deck).

## ADR-0144 · The coverage is built at -O1

The coverage job built the core at -O0. Its tests took 2 h 10 min on a runner with the 0.7.0 tests and were cut at 150
min (the job now has 300); one scenario test took 59 min. At -O0 the core's own code is slow, and so is small_gicp's,
compiled with it.

**Decision.** `STRATASLAM_ENABLE_COVERAGE` builds at -O1. GCC 13 then reports a maybe-uninitialized warning on an
inlined `std::optional`, a false positive: it stays a warning, not an error, as under the sanitizers.

**Results.** The same tests on the same machine (the 0.8.0 core, 408 tests, three at a time): 3045 s at -O1 against
15415 s at -O0, a common test 8.2 times faster on average. Line coverage 93.1 % at -O1, 92.8 % at -O0: inlining merges a
few lines, and both are above the 92.5 % of 0.7.0. Every test passes with both. Built from scratch as the job builds it,
then tested three at a time: 410 tests in 32 min, 93.1 %.

## ADR-0145 · A route driven back the other way is still not anchored (considered, rejected)

ADR-0135 anchors a LiDAR scan on a keyframe within `revisit_angle_deg` (20 degrees) of its heading: a robot that drives
back along the corridors it came by, as the Summit XL does on its recordings, adds a keyframe every 0.25 m on the way
back as on the way out. Considered: a 3D LiDAR's scan anchored on a keyframe facing the other way too, when the scan and
the keyframe registered on each other both ways each see at least 95 % of the other. On a simulated ring driven there
and back the second lap was anchored (300 keyframes for 578), and with a LiDAR that sees 270 degrees none of it was.

**Rejected.** On the real recordings the gate does not hold the anchors it was meant to. The Summit's front laser sees
270 degrees, and scans 155 to 180 degrees from their keyframe passed the 95 % in corridors and on the spot where the
robot turns (E2: 8 anchors on its first keyframe, turned 42 to 155 degrees). The fused heights got worse on four of five
recordings (E1 0.038 to 0.049 m, E2 0.082 to 0.136, E4 0.051 to 0.061, E3b 0.033 to 0.038; E3 the same), the NUFR-M3F
ISEC run closed 35 loops for 51, and the keyframes saved were few (2 of 2500 on the Summit, 4 % at ISEC). A first
version took the nearest keyframe whatever its heading, and one facing the other way whose overlap fell short lost the
anchor a keyframe facing the scan's way gave (Elevator-VIGS' Residential3, 0.27 to 0.86 m); preferring the latter fixed
that, not the heights. A route driven back the other way adds its keyframes, as in 0.8.0: the memory grows with the
time driven both ways, not only with the area.

## ADR-0146 · A run continues a saved map

A saved map was read only by `strataslam fuse` and the Python tools: no run could start from it (audit 2026-12-08,
ARQ-04; the adverse scenario 13, a map updated by a later run). Each run made a map of its own, and two runs of one
building were two maps.

**Decision.** `output.load_map` names a saved map; `SlamSystem::load_map` loads it before the run's first sample. Each
floor's graph is made from its saved keyframes and edges, the floor placed in the run's odometry frame where the map
placed it (`metadata.placement`, the lowest floor at the origin), and each keyframe held at its saved pose by a prior of
1 mm and 1 mrad: the map loaded is the reference the run adds to (the gravity, plane and barometer factors were not
saved, ARQ-07, and the edges alone would not give back the same poses). The keyframes' clouds come back in the LiDAR's
frame by the profile's mounting, and their places are computed again from them, as the run's own are; their colours
and depth clouds are kept. The floor manager takes the saved levels: their heights, and for each the level and the
variance of the first transition that reached it (ADR-0143). The transitions and the route driven again (ADR-0135) are
the run's from the start; keyframe and session ids follow the map's. The run's first session is then a session whose
floor is not known, as after a tracking loss: placed by relocalization on any floor, its height becoming that level's;
not relocalized after as many keyframes as a loss waits, it gets a floor of its own. `output.start_floor` says the floor
the run starts on: placed on that floor only, or kept on it until a loop links it. Supported for maps of the LiDAR's
odometry, continued with it; the camera's saved places are not loaded, a map of the camera's odometry or with its clouds
in the sensor's frame (before `cloud_frame`) is refused, and so is a level with no height. The relocalization on the
loaded map is the LiDAR's whatever `loop_closure_from` says: the map keeps the camera's keypoints but not its
intrinsics, and with a camera and a LiDAR the loops are the camera's by default (the first version found no place, and
a later run on S11 was linked to floor 1's last keyframe, 6.7 m off).

**Consequences.** The map saved at the end of a run that loaded one has both runs, in a new folder. The loaded part
does not move: a loop from the run corrects the run, not the map. A route driven again over the loaded map adds its
keyframes (ADR-0135 anchors on the run's own keyframes only). The whole map is in memory from the start. A run whose
loops are the camera's alone is tied to the loaded keyframes by its relocalization only: its later loops with them,
which the map's images cannot verify, are not searched. A session kept on the floor the operator gave, not relocalized,
is linked to that floor's last keyframe, as a session after a short loss is, until a loop places it.

**Results.** S02, a first run of one lap continued 20 s later: 284 keyframes, then 557, ATE 0.014 m, 34 loops between
the two runs. S11, a later run on floor 1 with `start_floor: 1`: relocalized on floor 1, its keyframes there, three
floors, ATE 0.025 m. The node continues a map saved by a run of a simulated bag (S02, 20 s) and saves both runs in a new
map; a map it cannot load stops it at its start.

**Tests.** `Scenario.ASavedMapIsContinuedByALaterRun` (S02's ring, a first run of one lap, a second run 20 s later
elsewhere on the ring: one floor, both runs within 0.1 m of the truth, loops between them, the loaded keyframes where
the first run left them). `Scenario.ASavedMapIsContinuedFromTheFloorTheOperatorGives` (S11's three floors built alike,
a later run on floor 1 with `start_floor: 1`, which closes its loops by the camera: relocalized on floor 1, its keyframes
there, three floors, ATE under 0.15 m). `test_continue_map.py`: the node, a saved map continued and a missing one. `MapLoad.*`: the levels, a
floor's graph and the backend from saved keyframes and edges, what is refused, the profile.

## ADR-0147 · The floor cloud is built voxel by voxel at the save

The save (`finalize`, `snapshot`) took twice the memory of the run at its peak (audit 2026-12-08, PERF-08: 1.7 to 2.2
times the resident memory before it). Besides the map it returns, it gathered every point of a floor, moved into the
floor's frame, with a colour each, and downsampled them at the end through a hash map node a voxel, the map reserved for
as many voxels as points. On S02's ring driven twice with every keyframe kept (1.2 M points, a floor cloud of 0.5 M),
the save held 79 MB at its peak on top of a 48 MB run, of which 23 MB the map returned.

**Decision.** The floor cloud is built as the keyframes come (`VoxelAccumulator`): each voxel keeps the sum of its
points and colours, not the points, in a table that does not move them as it grows (about 52 bytes a voxel, 110
before). The sums are added in the same order as before: the floor cloud is the same, point for point. The live view's
floor clouds (`floor_cloud`, `floor_cloud_colored`) are built the same way.

**Consequences.** The save takes the map it returns and one floor's voxel sums: 52 MB at its peak in the case above
(79 before), 29 MB beyond the map (56). The map itself still holds a copy of the keyframes' clouds, in the base frame
the files keep; a save that does not copy them would write the files from the pipeline's own clouds.

**Tests.** `SaveMemory.TheSaveHoldsLittleMoreThanTheMapItReturns`, a binary of its own that counts every allocation:
under 80 bytes a voxel of the floor cloud beyond the map (57; 110 before). `Voxel.PointsAddedAsTheyComeGiveTheCloudOfAllThePoints`:
points added keyframe by keyframe, moved and coloured or grey, give the cloud an independent reference computes from
all of them, point for point.

## ADR-0148 · An offline bag compressed file by file is read through rosbag2's decompressing reader

The node read offline bags with rosbag2's plain sequential reader, which opens each storage file as it is: a bag
recorded with `ros2 bag record --compression-mode file` keeps its files as `*.mcap.zstd`, and the storage plugin
refused them ("invalid magic bytes in Header"). Such bags play with `ros2 bag play`, so a user had no reason to expect
the node not to read them. Bags compressed message by message were read already: the storage decompresses each message.

**Decision.** Before opening the bag the node reads its `metadata.yaml`: compressed file by file (`compression_mode`
`FILE` with a format) it opens it through `rosbag2_compression::SequentialCompressionReader`, the reader `ros2 bag
play` uses for it; otherwise through the plain reader as before. The zstd plugin is a run dependency of the package.

**Consequences.** As with `ros2 bag play`, rosbag2 decompresses each file next to it and leaves it there: reading such a
bag needs that disk space in its folder.

**Tests.** `test_compressed_bags.py`: a simulated bag rewritten compressed file by file (its messages counted) is
mapped offline; with the plain reader the node could not open it.

## ADR-0149 · Offline, a mounting the bag lacks is taken from a static publisher

Offline the node took the TF from the bag alone (`/tf`, `/tf_static` read from it) and listened to no topic: a bag whose
TF lacks a sensor's mounting could not be completed by publishing that transform alongside, as one does when playing it
with `ros2 bag play`. The Summit XL's 2024 recordings have no IMU frame in their TF; with the IMU enabled the node waited
for that transform forever.

**Decision.** Offline the node also listens to `/tf_static` (not `/tf`: the robot's motion comes from the bag), into the
same buffer as the bag's transforms. The first time a sensor's mounting is looked up it waits up to 3 s of wall time
for it, while the bag waits: the publisher's transform otherwise arrived at a moment that depends on the machine, and
so did whether the pipeline started with it. The wait is measured on the wall clock, not the buffer's: with
`use_sim_time` the node's clock may read 0 with no `/clock` playing.

**Consequences.** A mounting in neither the bag nor a publisher costs 3 s once per sensor before the usual "waiting for
TF" warning. A publisher's transform and the bag's for the same frames: the last set wins, as in a live TF tree.

**Tests.** `test_offline_tf.py`: a simulated bag stripped of its `/tf_static`, whose transforms are published by
`static_transform_publisher` processes alongside, is mapped offline; without the listener the node never got the
LiDAR's mounting and saved no map.

## ADR-0150 · A hand-held rig moved over a plateau is not the plateau left

ADR-0136 closes a climb walked without a prior at a plateau the robot leaves the other way, at the last sample on it.
A hand-held rig's sensor leaves its height without the robot leaving anything: put down after a climb, it went 0.3 m
down, the plateau was left the other way at once, and the level closed at the last keyframe before the put-down. On
Elevator-VIGS Station2 (a walked climb of 4.6 m back to the start floor, then the sensor put down 1.15 m) the floor
was reached 0.62 m off the odometry's height instead of 0.35, two loop closures fewer were accepted, and the round
trip's error went from 0.21 to 1.21 m (bisected from 0.6.0 to 0.9.1: 59222d8, ADR-0136).

**Decision.** For a hand-held platform the plateau records the floor its LiDAR sees under the rig when it starts
(`FloorSample::ground_z`). Off the plateau's height with the floor under the rig within 0.2 m of that (a stair's riser
is 0.15-0.20 m), the sensor moved and not the floor: the plateau is neither left nor kept, its last sample stays the
one before, and nothing is decided at the sensor's height, for up to 5 s, the lift detection's give-up. The lift
detection (ADR-0076) measures it then and takes it out of the altitude, and the plateau goes on. Going back down the stairs takes the floor under the rig along and
leaves the plateau the other way as before. Without a floor under the rig, nothing changes.

**Consequences.** A put-down or pick-up on a plateau no longer closes a level there; the level closes once walked on
(`plateau_travel_m`), or when the rig goes back down. A rig moved over a floor it does not see is decided as before.

**Results.** Elevator-VIGS real, 16 sequences: Station2's round trip 0.25 m instead of 1.21 (0.6.0: 0.12), the mean
error 0.31 m instead of 0.37, the same levels on every sequence. The other real bags, hand-held ones included, decide
the same floors. Turning the LiDAR front end's IMU height carry off as well (it carries the height over a put-down too)
gave Station2 0.06 m but the mean error 0.69 m (Office3, Residential3 and Station1 over 1.3 m, a third level on
Station1): rejected.

**Tests.** `FloorManager.AHandHeldRigPutDownOnAPlateauIsNotThePlateauLeft` (up 3 m, 4 m walked on the plateau, the
sensor put down 1.12 m over the same floor: one floor change, closed once walked on, not as left the other way; failed
before. Down the same stairs with the floor under the rig following: the level closes at the plateau as in ADR-0136).


## ADR-0152 · A ride the run ends in before its brake is no floor change

A ride the IMU measures, the odometry seeing none (ADR-0118), closes when the cabin brakes: the zero-velocity update at
the brake takes the accelerometer's bias out of the integrated height. A run that ends during such a ride is decided by
`finish()` as any open transition, with the height integrated so far: no brake, no zero-velocity update, and the bias
integrated twice over the whole ride. A hand-held recording (portable_20261113_125206) ends with an IMU "ride" of
0.03 m/s pushed, still open when the bag ends: it was closed as a 7.9 m elevator ride down, and a level that was never
there.

**Decision.** At the end of the run, a ride the IMU measures without a barometer and not yet braked (the cabin has not
lost the speed it gained, the same test as the ride's own end) ends on the floor it started from. Every other open
transition is decided as before.

**Consequences.** A real ride cut by the end of a recording before its cabin stops is not counted; its floor is not
reached in the map either, the same as a ride the recording never had. A ride braked before the end is decided as
before.

**Results.** portable_20261113_125206 no longer ends with the 7.9 m ride; a VBR sequence ends with a 0.64 m ramp on the
same floor no more. Every other real bag and Elevator-VIGS sequence decides the same floors. With the IMU height carry
off (ADR-0150's rejected variant), portable_20261117 ended with a 19.8 m ride the same way.

**Tests.** `FloorManager.ARideTheRunEndsBeforeItsBrakeIsNoFloorChange` (an IMU-only ride pushed and never braked: the
run's end gives no floor change; failed before. The same ride braked: one level, as before).

## ADR-0153 · The acceptance gates judge each floor and each severe run

The re-audit of v0.9.2 (2026-12-15) found two ways the multi-seed acceptance passed runs it should not.

**One unseen ride exempted every floor (CIERRE-16).** A floor reached by a ride no sensor measured (a transition of type
`Unknown`) has no live placement to judge: the fusion places it (S07). The criterion skipped the placement bounds of the
whole run as soon as one such ride appeared, so a floor reached by a measured ride, placed 3 m off, passed with it. Now
the bounds (1 m, 5 deg, 0.5 m in height; 0.75 m in S15) apply to the floors placed by measure: the lowest floor and those
that measured transitions join to it, directly or through other such floors. A floor reached only through an `Unknown`
ride, and every floor placed through it, is left to the fusion as before. Rejected: dropping the exemption altogether
(S07's floor is placed by the fusion by design) and exempting only the `Unknown` ride's destination (a floor reached
from it by a measured ride still hangs on a placement nobody measured).

**The rate gate accepted any failure within the baseline (CIERRE-17).** The nightly failed only when a scenario passed on
fewer seeds than `docs/seeds_baseline.json`. A run that failed for a severe reason inside that rate went through: on
v0.9.2, 16 of the 320 runs placed a floor 12-46 m and about 90 deg off (S08, S13, S16, S17; MULTI-18), each within its
scenario's baseline. `scripts/seed_gate.py` keeps the rate check and adds one per run: a run is severe when it crashed,
found a number of floors other than the true one, accepted a false loop, or placed a floor (live or published) more
than 5 m or 10 deg off, NaN included. A severe run fails the gate unless `docs/known_failures.json` lists it with its
cause; a listed run that is no longer severe, or was not run, is printed as a note so the list is pruned by hand. The
severity bounds are five times the acceptance ones: they separate a wrong floor from an imprecise one, and the list
names every wrong one. Rejected: raising the baselines to 100 % (the scenarios that stress the system fail on some seeds
for reasons the acceptance already counts) and failing on every failed run (the same).

**Seed 42 alone on every push (G0-2).** The scenarios ran on every push with one seed; the 16 severe runs above are on
other seeds and only the nightly saw them, after the merge. A `seeds` job in `core.yml` now runs seeds 1001-1005 of the
multi-floor scenarios that stress the floor logic (S05, S06, S11, S15, S17) on the build job's binaries, and applies
`seed_gate.py` without a baseline: five seeds are too few for a pass rate, so only a severe run not listed blocks. 25
runs on four jobs, a few minutes. The nightly keeps the twenty seeds and the rate.

**Consequences.** A known severe failure stays visible by name instead of inside a rate. A new one fails the nightly
the night it appears. No release ships while the list holds a run: the release checklist asks for it empty. Rejected:
failing the nightly on the known runs every night until they are fixed (a red nightly every night hides the new
failure among the known ones) and the acceptance bounds as the severity bounds (0.5 m or 2 deg failed 33 more of the
320 runs of v0.9.2, the 20 of S07, whose floor the fusion places, among them). The baselines are measured again with the per-floor criterion, which can only fail more runs.

**Tests.** `Scenario.AnUnknownRideExemptsOnlyTheFloorsPlacedThroughIt` (S05 with the upper floor shifted 3 m and an
`Unknown` copy of its ride added: placement failure; failed before. With the `Unknown` ride alone: no placement
failure). `test_seed_gate.py`: a severe run fails within the rate, a listed one passes, a rate below the baseline and a
missing scenario fail, a crash, a wrong floor count, a false loop and a NaN are severe, a recovered or unrun listed run
is a note, without a baseline only severity counts, and the repository's list parses.

## ADR-0154 · The simulator injects the sensor faults and the floor heights that break floors in the field

The re-audit of v0.9.2 (2026-12-15, G0-4, TEST-04) found that the simulator modelled clean sensors only: white noise,
a bias walk, blackouts and a LiDAR clock offset. The failures it found on real data and in review come from what it
did not model: a pressure step when a door opens or the ventilation changes, a spike, an IMU driver that freezes and
keeps publishing, an accelerometer clipped by a consumer-grade range or shaken by a motor. No scenario could show
them, so no test could fail on them.

**Decision.** `SimConfig` gains, all off by default:

- `baro_faults`: a list of `{t0, t1, pa}`, the offset added to every barometer sample in [t0, t1) s. An infinite t1
  is a step that stays; a short window, a spike.
- `imu_freezes`: windows in which the IMU repeats the last sample before the window, with the current stamp. A
  window that starts at the first sample has nothing to repeat and gives the true samples.
- `accel_saturation`, `gyro_saturation`: each output axis clipped to this magnitude.
- `vibration_accel`, `vibration_hz`: a sinusoid on each accelerometer axis, the axes a third of a period apart.

The faults are deterministic and use no random draw, so each sensor's noise stream is the one it had (ADR-0035's pure
function of seed, sensor and index), and a run with every fault off is bit-identical to one before this change.
`strataslam_scenario_runner` takes them on the command line (`--baro-fault t0:t1:pa`, repeatable, `inf` for a step;
`--imu-freeze t0:t1`, repeatable; `--imu-saturate accel:gyro`; `--imu-vibration amp:hz`), so `run_seeds.py
--runner-args` sweeps them over seeds without a new scenario. A malformed value prints the usage and exits 2.

The building's floor height, which every scenario left at 3 m, is varied through `make_scenario`'s new
`ScenarioVariation` (`floor_height`, applied before the trajectory is scripted, so stairs, elevator and ramp follow) and
the runner's `--floor-height m`. The profile's `floor_height_prior` stays at 3 m, as a user who did not measure the
building would leave it.

Not in this step: a moving start, dynamic objects and per-axis vibration spectra. A moving start needs a trajectory
primitive that does not begin at rest; they come with the scenarios that need them.
Rejected: random fault times drawn from the seed (a test must name the time it breaks at) and a fault model in the
core (the core must not know it is simulated).

**Consequences.** The fixes of the barometer's spikes and steps (CIERRE-02, FUS-06) and of a frozen IMU get a
scenario that fails before them. Nothing changes for a run that injects nothing.

**Tests.** `Simulator.ABarometerFaultAddsItsOffsetOnlyInItsWindow` (a 40 Pa spike in [2, 2.5) s and a -12 Pa step
from 5 s: the exact offset inside, the same sample outside), `.AFrozenImuRepeatsTheSampleBeforeTheWindowNewlyStamped`,
`.ImuSaturationClipsAndVibrationAddsItsSinusoid` (the gyro unchanged by the vibration);
`Scenario.AVariationBuildsTheFloorsAtTheHeightAsked` (S05 at 4.2 m: the levels 4.2 m apart, the prior at 3 m).

## ADR-0155 · A barometric height that changes faster than any motion is a spike or a pressure step

The re-audit of v0.9.2 (2026-12-15) found that the barometer's filter checked a sample's range only (30-120 kPa,
ADR-0100) and passed everything else to its low-pass. A single impossible pressure inside that range (95 kPa in S05)
took a share of its 530 m into the height and bent a floor by 35-43 deg, with 17-29 m of ATE (CIERRE-02); a step of
30 Pa with the robot on a floor (a door, the ventilation) read 2.5 m of climb in 50 ms and drew a phantom floor; 12 Pa
put a quarter of the keyframes on the wrong floor (FUS-06).

**Decision.** `BaroFilter` gates each sample on the change of the raw height since the previous one: more than
`max_vertical_speed` x dt + `jump_margin_m` is a jump no motion makes. The jumps since the first are summed; when the
sum comes back within the margin the jump was a spike, its samples are held (the height stays) and the filter goes on.
When the height stays at the new level `step_confirm_s`, the jump is a step of the air pressure: it is taken into the
reference (an offset in metres of height), so the height goes on from where it was and the step draws nothing. Held
samples are counted in `InputRejections::baro_jump` and logged as the other rejections are (at 1, 10, 100...); a step
taken is logged with its size.

Defaults: 5 m/s (above the elevators a robot rides, 1-2.5 m/s), 0.6 m (a good MEMS barometer's noise between two samples
is about 0.12 m; 0.6 m is five times that and below the 12 Pa step, 1 m) and 0.5 s. At 20 Hz a jump above 0.85 m is
caught. A barometer read once a second catches only jumps above 5.6 m: the rate cannot tell a slow sensor's step from a
ride, and the floor manager's cross-check with the odometry and the IMU (A-2 of the re-audit) is the answer there.
`max_vertical_speed: 0` turns the gate off. The class's own default is off, so a filter built without the option keeps
its plain low-pass; the profile turns it on.

Rejected: a median filter (it delays every ride by half its window and still passes a step), a robust kernel on the
barometric factor alone (the spike reaches the floor manager's height before any factor) and a fixed limit in Pa
(the height a pascal makes depends on the pressure and the temperature).

**Consequences.** A spike or a pressure step no longer reaches the floors. A run whose barometer never jumps is
bit-identical to one before this change: the gate only reads. A real step taken into the reference is gone from the
height for the rest of the session, as a drift cancelled by a base station is.

**Tests.** `BarometerGate.ASingleImpossiblePressureIsHeld` (95 kPa: held, the height unchanged; without the gate it
takes over 50 m: failed before), `.AStepOfTheAirPressureIsTakenIntoTheReferenceAndDrawsNoClimb` (30 Pa: the height
within 5 cm throughout, a 3 m climb after it measured as 3 m), `.AnElevatorRideAtThreeMetresASecondPassesUntouched`
(bit-identical to the plain filter), `.TheNoiseOfAGoodSensorNeverTripsIt`; `Scenario.APressureStepOrSpikeOnAFloorDrawsNoFloor`
(S05 with a 30 Pa step and a 95 kPa spike at 60 s, injected as ADR-0154 allows: two floors and every criterion met).

## ADR-0156 · A gyroscope bias the integration leaves in is said, and the mounting is not confirmed over it

The re-audit of v0.9.2 (2026-12-15) found that with the TF right and a gyroscope bias of 0.02 rad/s, S06 drew a false
floor at +1.96 m while the log said "mounting confirmed by the motion (0.3 deg from the TF)" (CIERRE-12; 0.01 rad/s
passed). `ImuMount` estimates the bias with the rotation, but the estimate reached only a debug trace; the integration
takes off the bias of `GravityTracker`, which is measured only at a start at rest. A run that starts moving keeps the
whole bias, and the turns, which agree with the TF, confirmed a mounting that says nothing of it.

**Decision.** Each time the turns give an estimate, the bias they show (turned into the base frame) is compared with
the one the integration takes off. More than 0.005 rad/s left (the turns resolve it to about 0.002 rad/s) is said once,
as a warning that it tilts the map and can draw false floors, with what to do: start at rest for a second, or calibrate
the gyroscope. While it is left in, a mounting within a degree of the TF is said to agree with it, not confirmed.

Bounded, as the re-audit's option b asks: only what is said changes. Taking the turns' bias into the integration is
not done here; it would change every run that starts moving, and the bias the turns give mixes with a mounting tilt
over turns mostly one way (ADR-0102), so it needs its own validation on the seeds and the real data.

**Consequences.** A run is bit-identical to one before this change: the check only reads. The warning is the user's cue
that the start at rest matters on that rig.

**Tests.** `ImuMount.AGyroscopeBiasLeftInIsSaidAndTheMountingNotConfirmed` (a figure-of-eight walk that starts moving,
0.02 rad/s of bias: said and not confirmed, failed before; the same walk without it: confirmed and nothing said).

## ADR-0157 · Rides are measured along a provisional vertical while the IMU's gravity settles

The re-audit of v0.9.2 (2026-12-15) found that a run that does not start at rest gets no vertical from the IMU for its
first 31 s: `GravityTracker::up()` waits `settle_s + 3 tau_s` for its integral term to converge before the attitude
may lean on it (ADR-0083), and the floor manager's vertical acceleration was taken from the same `up()`. An elevator in
that half minute went unmeasured and its two floors became one, with nothing in the log (VERIFY-01: S11 fed from 185 s
and 195 s, 23 and 13 s before the ride: one floor; from 170 s: two). The same gap follows every `reset()` of the
tracker.

**Decision.** `GravityTracker::up_provisional()` gives up once the settling second is over, before the integral term
has converged; the vertical acceleration the floor manager reads (`take_vertical_accel`) uses it until `up()` is ready.
Its tilt is at most the gyroscope's bias over the time since (0.005 rad/s for 10 s, 3 deg); along it a ride's 0.5-1
m/s^2 is off by the horizontal acceleration times that tilt, a few hundredths, and by `g (1 - cos)`, about 0.01 m/s^2.
The attitude bounds (the frontends' `up_base`, the tilt checks, planar mode) keep waiting for `up()`, and so does the
estimate of the vertical noise, which a provisional vertical would inflate with the horizontal motion. The first time a
provisional vertical is used the log says so.

The scenario runner gets `--start-at s`, the start that moves of G0-4: the sensors are fed from that second of the
trajectory on, and the floors a run is judged on (`true_levels`) are those stood on while it was fed.

**Consequences.** A run that starts at rest is bit-identical: `up()` is ready from its first second, and
`up_provisional()` returns the same. A run that starts moving measures its rides from its second second. Whether the
provisional tilt draws a phantom ride while the robot accelerates horizontally in that half minute is not argued here:
the seeds run with `--start-at` and the real recordings that start moving check it before the release.

**Tests.** `GravityTracker.AStartThatMovesHasAProvisionalUpOnceSettled` (a start turning at 0.5 rad/s: `up()` empty at
3 s, the provisional one within a degree; at rest both the same at once);
`Scenario.AnElevatorInTheFirstHalfMinuteOfARunThatStartsMovingIsMeasured` (S11 from 185 s and 195 s: two floors and
one elevator of about 3 m, two levels judged; one floor before, failed).

## ADR-0158 · The floor height prior informs a ride and does not veto it; a transition closes within three limits

The re-audit of v0.9.2 (2026-12-15) found two ways in which the floor height prior acted as a veto on a measurement.
An elevator ride the IMU measured at 4.4 m, with the profile's 3.0 m prior, was dropped as no floor change, because
4.4 m is not within 0.4 x prior of a whole number of floors: the two floors became one and 38 false loops joined them,
with only a debug trace (MULTI-01; not a regression, 0.6.0 did the same). With a barometer the same ride never closed:
`decide_transition` returned nothing at each settle, each settle renewed `settled_at` (ADR-0111, the fix of MULTI-02)
and the forced close never came; 70 % of the run had no keyframes (MULTI-12, a regression of that fix: 0.6.0 closed it
at 120 s). The dead bands with a 3.0 m prior: under 1.8 m, 4.2-4.8 m, 7.2-7.8 m.

**Decision.** A ride, told as `close_transition` tells an elevator (the barometer or the IMU measured a height the
odometry did not follow), is a level from the first level's band up, `(1 - level_tolerance_factor) x prior`, whatever
the prior says of its height: a cabin stops at no landing half-way, which is what the multiple-of-the-prior test is
for. `close_transition` already places an elevator's level as measured. When the height is not a whole number of floors
the log says so and asks to check the prior. Climbs walked keep the test.

Each settle restarts the wait for the forced close, as ADR-0111 has it, up to three times `max_transition_s` from the
opening; past that the settles no longer restart it, and the forced close comes `max_transition_s` after the last one
counted (at the defaults, within eight minutes of the opening). The wait of two and a half minutes on a landing that
ADR-0111 was for is untouched. A forced close keeps its rule: a height that is not a whole number of floors is
terrain, the floor stays.

Without a prior, `measured_level_change` is `valid_level_change`: nothing changes there.

The fusion did the same at the end of the run: between floors adjacent in altitude it added a floor height prior
constraint, 0.10 m sigma, whatever their gap, so a level placed at 4.4 m was pulled to 3.0 m and published 1.4 m off
(the floor message, the map, the online placement, which uses the same code). It warned, and kept the prior. Now the
prior is left out between two floors whose gap is more than `max(floor_height_sigma, 0.1 x n x prior)` off n storeys,
with the warning: the measured height stands. This also closes MULTI-08 (the audit of 2026-12-08: a 3.6 m storey placed
at 3.0 m), which ADR-0133 had only made say so.

**Consequences.** A ride off the prior is a level at its measured height, said in the log. A run whose rides are
multiples of the prior and whose transitions close within six minutes is bit-identical. A climb walked to a height off
every level, never walked on, is closed by force and stays on its floor, which is wrong but bounded: the mapping goes
on.

**Tests.** `Scenario.ARideOffTheFloorHeightPriorIsALevelAsMeasured` (S06 and S05, floors 4.4 m apart with the 3.0 m
prior, through ADR-0154's variation: two floors, one elevator of about 4.4 m, every criterion met; S06 had one floor
and S05 never closed: failed before; then placed 1.5 and 1.4 m low by the fusion's prior);
`Fusion.AStoreyHeightOtherThanThePriorIsWarnedAboutAndKept` (gaps of 3.6 and 4.4 m keep their height and get no prior
constraint, 3.2 m keeps it); `FloorManager.AHeightOffEveryLevelClosesWithinThreeTimesTheLimit` (a 4.4 m climb,
then standing: open at 300 s, closed by 500 s; never closed before).

## ADR-0159 · Every CRITICAL defect not yet fixed is a test that fails today

> The file left with ADR-0274, the last of those fixed, and is back with the audit of 1.5.0 (2026-12-31): K3, K6, K7,
> K8 and K10. K1, K2, K4, K5 and K15 are fixed by ADR-0281, K11 and K12 by ADR-0283. Without a test: K9, a smooth corridor without
> wheels, is a known limitation (ADR-0175); K13 shows in one seed of four of a long run, its cause not found; K14
> needs a node short of CPU.

The re-audit of v0.9.2 (2026-12-15) asked, as G0-3, for each of its CRITICAL defects to be reproduced as a test that
fails today, with its seed and its geometry: the auditors' reproductions lived in their own tools, and a fix had no
test in the project to turn green.

**Decision.** `strataslam_sim/test/known_critical_test.cpp` holds one test per such defect, asking what a user needs of
the run (the floors that are there, no false loop, every criterion of the scenario), not what the defect looks like.
CTest registers it with `WILL_FAIL`: the suite is green while they fail, and a test that starts passing fails it, so
that it moves to `scenario_test.cpp` with the fix that turned it. The label `known_critical` keeps them out of the
coverage and sanitizer jobs (an hour of scenarios at -O0 that measure no fix); build-test runs them.

The simulator gets the faults these need, all off by default (a run without them is bit-identical): an IMU gone quiet
(`imu_gaps`, `--imu-gap`), a held gyroscope bias (`gyro_bias_extra`, `--gyro-bias`), an IMU mounted off its TF
(`imu_mount_error_deg`, `--imu-mount-error`) and a walking speed (`ScenarioVariation::walk_speed`, `--walk-speed`).

In the suite: C4 (MULTI-05 = FUS-04 = FUS-20: the IMU silent or the camera blind during S06's ride), C7 (MULTI-02: S16's
ramp walked at 0.4 m/s), C8 (MULTI-18: S17 and S13, seed 9105), C10 (FUS-01: the IMU pitched 5 deg from its TF) and
C11 (CIERRE-12: 0.02 rad/s of gyroscope bias; ADR-0156 only says it). Fixed with tests in `scenario_test.cpp`: C4's
start that moves (ADR-0157), C5 and C6 (ADR-0158), C12 (ADR-0155).

Not yet: C1 (PIPE-02, a featureless corridor), C2 (PIPE-01, a corridor of periodic pilasters), C3 (PIPE-05, twin rooms
after 6 s blind) and C9 (CIERRE-09, an unidentified session's floor). They need geometry the simulator's building does
not make (a corridor of 100 m and more, rooms that repeat); the building generator gets them with A-1, A-3 and A-5 of
the re-audit's plan, where they are fixed.

**Consequences.** The open CRITICAL defects are visible in every build, and a fix shows as a test that turned. CI
takes the suite's few minutes more in build-test.

**Tests.** `Simulator.AnImuGapABiasAndAMountingErrorAreInjected` (no IMU samples in the window and the other sensors
untouched; the bias added; gravity read 5 deg off in the turned IMU).

## ADR-0160 · A ROS test compares what the node publishes with the truth

The re-audit of v0.9.2 (2026-12-15) found that no test judged what a ROS user receives (TEST-07, G0-5): the scenario
tests judge the SLAM's own output in the core, and the node's tests check that its topics exist and are well formed.
The node adds its own layer, the TF tree of the floors (ADR-0075), the live placement it publishes (ADR-0137) and the
level line, and a defect there would pass every test.

**Decision.** `strataslam_ros/test/test_published_vs_truth.py` runs the node on the whole of S05 (two identical floors,
an elevator, camera and barometer) from the simulator's bag and compares, against the trajectory the simulator walked
(`trajectory.tum`): the robot's pose in the TF tree, `map -> base_link`, once a second, brought into the truth's frame by
the first pose, within the scenarios' placement criterion (1 m) wherever the truth stands on a floor (5 s after a ride
allowed), between the floor left and the floor reached during the ride (the pose holds the floor it left until the
transition closes, ADR-0137: 3.0 m off for the 7 s of S05's ride and settle), and a floor up at the end; and the floor
`/strataslam/level` says, the truth's floor wherever the truth stands on one (5 s after a ride allowed), for most of
the messages: the level line is sampled every 50 ms of wall time, so how many fall on the bag depends on the machine.

**Consequences.** A defect in the node's placement, TF tree or floor messages fails a test. About a minute more in the ROS
jobs, as `test_standard_topics.py`.

**Tests.** The file itself: `test_the_published_pose_stays_within_the_placement_criterion`,
`test_the_floor_said_is_the_floor_it_is_on`.

## ADR-0161 · Height gained walking at a floor's slope is drift, not a climb

GEODE's Stairs_Beta (a hand-held OS1-64, held out for 0.9.2) starts with its bearer going 0.46 m up a few steps, which
opens a transition, and then along a flat corridor. There the LiDAR odometry crept 0.73 m up over 45 m (1.5-2 %), the
floor it sees under the rig with it, and the transition stayed open: each wobble of the creep restarted the plateau. It
closed as a level 1.19 m up, over `plateau_min_change`. The descent that followed was measured from that false level,
and the climb back reached none: 4 levels for 2, ATE 3.95 m. On a floor the same creep is followed by the floor's
reference (`update_on_floor`); in a transition it was added up as if climbed.

**Decision.** While a transition is open, the height gained where the long slope window is known calm (3 m walked or
more at under `calm_slope_long`, the slope the manager already takes for no climb) is counted apart (`creep`). A
plateau is a level when what was climbed, its height less that creep, reaches `plateau_min_change`; the level's height,
when it is one, is still the transition's. The log says when the creep alone made the plateau that high.

**Consequences.** Stairs_Beta: one floor change down and one back to the start level (2 levels), ATE 1.56 m, height
error 1.31 m RMSE (was 3.95 and 2.51 m); Stairs_Alpha and Stairs_Gamma unchanged. A real ramp under 2.5 % does not
count towards a level, as it never opened one on a floor. The first metres of a climb seen by a window still calm count
as creep (a few centimetres): a level just over `plateau_min_change` reached by a slow ramp may stay a plateau.
Only creep in the climb's direction is taken out, and no more than the plateau's height: creep against it is no climb
either, and counted as such it made S17 seed 1012's plateau, 0.90 m up after a sinking odometry, 1.07 m climbed and a
third floor.

**Tests.** `FloorManager.AHandHeldRigsDriftAfterAFewStepsIsNoLevel` (0.45 m of steps, then 0.75 m of creep over 45 m:
one floor; two before), `FloorManager.AHandHeldRigUpAGentleRampOfALevelsHeightReachesIt` (1.2 m at 3.5 %: still a
level), `FloorManager.DriftAgainstTheClimbMakesNoLevel` (1.1 m up, then 0.25 m of sinking over 12 m: no level).

## ADR-0162 · A ramp walked slowly is a floor change

The re-audit's C7 (MULTI-02 = MULTI-17): S17's ramp walked at 0.4 m/s drew one floor for two and 44 false loops, S16's
at 0.25 m/s 38 false loops (seed 9101). The slope windows of 2 s and 8 s are measured over at least 1 m and 3 m of
walk; at 0.25 m/s they never held them, so the slope was never measured and no transition opened. Three things made it
whole once it did.

**Decision.** (1) A slope window of a body that is moving (over 0.1 m/s across it) reaches back past its time until it
holds its run; the history is kept 40 s for it. A body standing still is judged on its time alone, as before. (2) With
a prior, a walked climb whose height is nearer half a storey than a whole number of them (more than a quarter of a
storey off) may be a landing, and is a level once walked on, as without a prior (ADR-0136): S17's landing, crossed at
0.4 m/s in 8.5 s, settled 1.94 m up for 1.5 m (the odometry reading the flight 30 % over), 0.65 storey of 3.0 m,
inside the level's tolerance, and closed there; the second flight opened a third floor. (3) A same-session keyframe
within 5 m of path (`bow_exclude_recent_m`), not only within 10 s, is no visual loop candidate: at 0.25 m/s, 10 s are
2.5 m, and a keyframe on the ramp's foot, still on the floor it was leaving, closed a loop with the corridor just
walked.

**Consequences.** Both cases of C7 pass; at 1 m/s and over nothing changes (the windows hold their run in their time,
and 10 s are 10 m). A climb that measures a quarter to three quarters of a storey off a whole number of them closes once
walked on (10 m), not when it settles. A camera slower than 0.5 m/s gets fewer visual loops with what it has just
passed.

**Tests.** `FloorManager.ARampWalkedSlowlyIsAFloorChange`, `FloorManager.ASlowWalkOnAFloorIsNoClimb`,
`FloorManager.ASlowlyCrossedLandingThatTheOdometryOverReadsIsNoLevel`,
`Bow.DatabaseExcludesTheLastMetresOfAPathWalkedSlowly`; `KnownCritical.C7ARampWalkedSlowlyIsAFloorChange` moved to
`scenario_test.cpp`.

## ADR-0164 · A start that moves bounds its attitude by the provisional vertical

> What this says of recording E1 stopped being so with 1.3.0 (ADR-0243). ADR-0273 holds that start now.

The re-audit's A18 (V2-02): the map depended on when the node started to receive. A Summit XL recording (E1) replayed
from 0, 1, 2.25, 3 and 5 s after its start drew one floor from 0 and 1 s, and a false ramp or stairs to a second one
2.6-8.7 m below from 2.25, 3 and 5 s, when the robot was already driving off. Three things did it. (1) Without a start
at rest the IMU's gravity is trusted after 31 s (ADR-0157), and until then nothing bounded the frontends' roll and
pitch: the LiDAR odometry pitched down 30 deg in a corridor. (2) With no rest to measure the gyroscope's bias, the
gravity loop's integral had learned half of it when the 31 s were over, and its vertical stayed 0.5-0.8 deg off for
minutes; on a ground robot whose IMU heading is not learned yet the bound is on the tilt's size only, and the odometry
descended at 0.028 m per metre, over the 0.025 that keeps a climb open. (3) Before that, the provisional vertical is
itself off by up to 2.6 deg, and the odometry descended at that slope.

**Decision.** (1) On a ground robot, until the gravity is trusted, the frontends' roll and pitch are bounded by the
IMU's provisional vertical, within the same bound, unless the body turned faster than 0.2 rad/s on average while the IMU
settled (`GravityTracker::settled_turning`): that vertical then leans by a centripetal acceleration the IMU cannot tell
from gravity (5 deg in a 0.9 rad/s turn at 1 m/s), and the attitude is left unbounded as before. A hand-held rig's first
second is a gait's: its provisional vertical, bounding the odometry, drew a 1.15 m false climb in S11, so a hand-held or
aerial start that moves keeps its attitude unbounded until the gravity is trusted, as before. (2) A ground robot's
gravity loop runs at a 3 s time constant from the IMU's settling until its gravity is trusted, so that its integral has
learned the bias by then; a hand-held rig keeps 10 s, at which its gait and sway are not taken for a bias. (3) While a
ground robot's attitude is bounded by the provisional vertical, the floor manager adds the slope of its error (1.5 deg)
to the slopes that make a climb (`FloorSample::attitude_slope_error`): a 1:12 ramp still opens a transition, a descent
at the vertical's error does not.

**Consequences.** E1 from 0, 1, 2.25, 3 and 5 s: one floor and no transition in every case, the keyframes 95 s in within
0.15 m of each other. In the first half minute after a ground robot's start that moves, a ramp under about 3 deg (0.066
m a metre over 2 s, 0.051 over 8 s) is not taken for a climb; steeper ramps, stairs and rides are. A start at rest, and
a hand-held or aerial one, are unchanged. Tried and dropped: a bound 1.5 or 3 deg wider around the provisional vertical
(E1 opened false ramps again), and judging the turn by its fastest sample (E1's vibration took every start for a turn).

**Tests.** `GravityTracker.AStartThatMovesHasLearnedTheGyroscopesBiasWhenUpIsReady`,
`GravityTracker.AStartInATurnIsSaidAndAStraightOneIsNot`,
`FloorManager.ADescentWithinAProvisionalVerticalsErrorOpensNoTransition`.

## ADR-0165 · A loss that could hide a floor change is not put back on the floor it left by its place alone

The re-audit's C4 (MULTI-05 = FUS-04): in S06, whose only height sensor is the IMU, the IMU silent from 1 s before the
elevator ride to 1 s after it drew one floor for two, with 38 loops between the real floors. The camera, lost in the
cabin, was blind for 3.5 s, found again in the moving cabin and lost again, 7 s in all. Two things kept the session on
the floor it left. (1) Whether a height sensor sent was asked when the session was lost and when it tried to
relocalize, not in between: an IMU silent in the middle of the loss and back by then counted as one that saw no floor
change. (2) Once the 7 s made the change possible, every floor was a relocalization candidate, and the floor left, the
only one in the map and built as the one reached, was the only one its place verified on. That it verifies says
nothing on floors built alike, and the floor left is the one a place in front of the session most likely matches.

**Decision.** (1) A height sensor silent at any time of a loss leaves the floor change unobservable
(`Pending::height_cues` is updated with every frame). (2) When a floor change was possible during the loss (no height
sensor sending all along and the session blind for `min_floor_change_s` or more), a place that verifies only on the
floor it left does not put it back there: its floor is unknown, a floor of its own (`give_up_pending`, an `Unknown`
transition), with a warning and the count `SlamSystem::unknown_floor_relocalizations`. A place that verifies on
another floor alone still places it there, and on two floors or more it gets a floor of its own (ADR-0105). A run's
first session on a loaded map relocalizes on any floor (ADR-0146). Blind for less, or with a height sensor sending, the
session is kept on its floor and placed there as before.

**Consequences.** S06 with the IMU silent in its ride: two floors, no loop between them, the ride `Unknown` (nothing
measured it). The cost: without a height sensor, a loss of 6 s or more found again on the floor it left opens a floor
of its own, which a floor built alike made indistinguishable anyway; the fusion places it by its anchors. The test
of the camera blind in S06's ride (C4, FUS-20) already had its floors right and no false loop; it stays in
`known_critical_test.cpp` for the arriving floor's placement after 12 s blind (1.06 m), which belongs to C8 (MULTI-18).
The scenario runner gains `--camera-blackout t0:t1` to reproduce it.

**Tests.** `FloorRevisit.AHeightSensorSilentInTheMiddleOfALossDoesNotKeepTheSessionOnItsFloor`,
`FloorRevisit.ALossThatCouldHideAFloorChangeIsNotPlacedOnTheFloorLeftByItsPlaceAlone`,
`Scenario.AnElevatorRideWithTheImuSilentIsNoSameFloor` (moved from `known_critical_test.cpp`).

## ADR-0166 · A car's own accelerations neither lean its gravity nor scale its accelerometer

A car driven in CARLA with its IMU (50 Hz, perfect accelerometer, a gyroscope 5 % off in scale on one axis) drew
maps that climbed: Town05 400 m up, Town10HD drifting a few metres, against 0.3 and 0.15 m ATE with the LiDAR alone.
Three causes, each of them a car's speeding up and braking, 2-3 m/s^2 for seconds, longer than the gravity tracker's
windows. (1) The tracker took only a sustained turn's w x v out of the specific force (ADR-0089): a change of speed
leaned up by as much as it lasted, up to 6 deg, and the LiDAR, bounded by up, climbed. (2) The accelerometer's scale
was the force's mean size over still-looking windows, which a car cruising after speeding up passes for: a perfect
IMU read 4 % high, and its gravity was "scaled by 0.961". (3) The gravity priors of a still base (`quasi_static_up`)
and of the moving mean (`mean_up`) took the IMU alone as the judge of rest, which a horizontal acceleration barely
changes in size (1.7 m/s^2 is 0.15 of g): a car speeding up in a straight line passed for at rest, its prior 10 deg
off.

**Decision.** For a ground robot, whose odometry gives the base's acceleration:

1. The tracker is given the base's whole acceleration by the odometry, its change of speed over the last second
   (`velocity_change`) and w x v over five frames. A large one (over `kTurnAccel`) that has not lasted `kSustained`
   holds the accelerometer back, and up is carried by the gyroscope; one that has is taken out of the force, as a
   sustained turn was. As a hold ends the low-pass starts again from the force of the last 0.1 s, not from what it
   took before the odometry saw the motion.
2. While the odometry is not quiet, a force that leaves its low-pass by more than a gate holds the accelerometer back
   too: a gentle acceleration under `kTurnAccel` leaned up as much as it lasted. The gate is three times the force's
   own spread about its 0.1 s low-pass (an EWMA over 5 s), at least 0.1 m/s^2, and the hold lasts 1 s, the odometry's
   lag, unless the odometry shows that much acceleration: with a fixed gate a Summit XL's vibration held the
   accelerometer back for good, its low-pass frozen while the gyroscope's bias moved up away from it, and a false ramp
   appeared on one floor.
3. With the odometry quiet for 1 s (under 0.1 m/s^2), up follows the force within 2 s instead of the loop's minutes,
   taking the low-pass of 0.5 s ago, turned into the body by the gyroscope since: what a held turn left (CARLA's
   gyroscope leaned up 1 deg in a 3 s turn) is gone at the next stop or straight. The integral keeps the loop's gain.
4. The accelerometer's scale is the ratio of the force's mean size to the base's, gravity plus its own acceleration
   by the odometry, summed over the intervals of motion the mounting already pairs, once there are ten; before, the
   still windows' gravity size as until now.
5. The gravity priors are not added while the odometry's acceleration of the base leans the force by more than the
   prior's sigma (`gravity_prior_allowed`). Ground robots only: on a hand-held rig the odometry carries the gait, and
   the gate dropped the priors that kept two Elevator-VIGS runs level (Office3 0.84 -> 1.36 m, Station2 0.25 ->
   0.47 m).

**Consequences.** CARLA with the IMU, ATE RMSE of the previous commit -> this one (LiDAR alone): Town01 0.86 -> 0.64
(0.37), Town02 0.67 -> 0.46 (0.10), Town03 1.27 -> 0.34 (0.44), Town05 112.6 -> 1.46 (0.29), Town10HD 3.48 -> 0.75
(0.15) m. The scale is no
longer learned there. CARLA's gyroscope error is still said as a bias the integration leaves in (ADR-0156); the
IMU-aided runs stay worse than the LiDAR alone in four towns of five. Town04's highway, whose two passes never join,
is not addressed here. Real data against the previous commit: Summit E1-E4 and GEODE unchanged; the four Odyssey car
parks closer, ATE PG1 0.88 -> 0.51, PG2 0.50 -> 0.40, PG3 0.66 -> 0.40, UCP1 0.35 -> 0.17 m, with PG1 one level more
(3 for 2: its truth has split levels at 0, 8 and 12-14 m); the 16 Elevator-VIGS runs identical. The Summit ramp
recording RR has 4 levels, not 3: it measures its first ramp 1.02 m down instead of 1.30, and the return up, landing
0.18 m from that level, is then too uncertain (+-0.31 m) to tell it from level 0 (MULTI-06, `assign_level`), a level
of its own. v0.9.2 measured the same 1.00 m and drew 5; it is a known sensitivity of a mezzanine nearer than two
ramp uncertainties, not of this change.

**Tests.** `GravityTracker.ACarThatStopsDoesNotLeanByWhatItTookBeforeTheOdometrySawIt`,
`GravityTracker.AGentleAccelerationTheOdometrySeesDoesNotLeanIt`, `GravityTracker.WhatAHeldTurnLeftIsGoneAtTheNextStop`,
`GravityTracker.AVibratingImuIsNotHeldBackByItsOwnNoise`, `GravityTracker.AShortTurnHoldsTheAccelerometerBack`
(renamed from `AShortTurnIsNotTakenOut`), `ImuMount.ACarSpeedingUpAndBrakingKeepsItsScale`,
`TurningCar.StopAndGoNeitherTiltsNorRaisesTheMapNorScalesTheAccelerometer`,
`GravityPrior.OnlyAGroundRobotsOwnAccelerationHoldsItBack`.

## ADR-0167 · A floor opened by a change nothing measured is known to a storey

The re-audit's C9 (CIERRE-09): a session that loses track for 6 s or more without a height sensor, and whose place
then verifies on two floors or on none, is a floor of its own (ADR-0105, ADR-0165), opened by `open_new_floor` a
storey above the floor it left. That height is a guess, wrong by a storey as often as not, and it entered the tree of
levels with variance 0: an arrival from it was taken as known to the transition alone. In the re-audit's `UPDOWN`
(three floors built alike, LiDAR and IMU without floor changes, the LiDAR blind 8 s on floor 2, then down the stairs
to floor 1), the stairs down from the guessed level 8.6 m landed 0.2 m from floor 2's 5.6 m, and floor 1 was drawn on
floor 2: 296 of its keyframes there and 16-17 loops across floors, in three seeds of three.

**Decision.** The level `open_new_floor` opens has the variance of a storey (the prior's, or `min_vertical_change`
without one). `assign_level` then knows an arrival from it, against the levels it does not lead to, within two
storeys: one that could as well be the level next to the one it lands on is a level of its own, as an arrival that
uncertain already was (MULTI-06). Against the levels reached from it, it stays known to their transitions: the way
back up to it finds it again. A level the operator names (`mark_floor_change`) is unchanged.

**Consequences.** `UPDOWN` with 8 s blind, seeds 7001, 7002 and 3131: 0 loops across floors (16-17 before), each
floor of the map with keyframes of one floor of the building; 5 floors for 3 (4 before), floor 2 drawn twice, under
its own height and the guessed one, and floor 1 twice, as the fusion's anchors may join them. Without the loss: 3
floors, 0 loops across, unchanged. The level stays the prior's guess for the fusion, as before; the map does not mark
it as one of unknown height (left open). The re-audit's other C9 run (`STAIRS 3135`, a 32-beam LiDAR alone, its
second staircase measured 1.47 m of 3.0) is a measurement short of a floor change, not a guessed level (PIPE-04).

**Tests.** `FloorManager.StairsDownFromAFloorOfUnknownHeightAreNeverPutOnAnotherFloor`,
`FloorManager.AFloorOfUnknownHeightIsReachedAgainFromTheFloorsBelowIt`,
`Scenario.StairsDownAfterALossOnFloorsBuiltAlikeAreNotPutOnAnotherFloor` (16 loops across floors without the change).

## ADR-0168 · A floor reached across a turn nothing measured is not placed by it

The re-audit's C8 (MULTI-18, known as ORQ-03): a camera without an IMU, blind 2.2 s in the U-turn of a ramp's landing
(S17 and S13, seed 9105), restarts its odometry at the last pose as if the body had not turned. The transition's
relative pose carried the missing turn, about 90 deg, and its covariance declared the heading known to 8.6 deg (the
continuous one's widened five times). The floor reached was placed 43 m and 90 deg off in `map`, and published so;
the log said only that the tracking was lost. Sixteen runs of the 2026-12-15 nightly over S08, S13, S16 and S17
were this (`docs/known_failures.json`).

**Decision.** A restart reports whether the gyroscope measured the turn since the last pose. A transition that lost
track with a restart that did not (no IMU, or not trusted yet) has its heading and place unknown: yaw sigma pi and
50 m in x and y, as an Unknown transition's; its measured height stays. `TransitionRecord::heading_known()` says
whether a transition measured the turn (not Unknown, heading sigma under 90 deg). A floor first reached across such
a transition, or from a floor so reached, is not placed in `map` by the odometry: `floor_anchor_from_odom()` gives
none and the online fusion leaves it out, so the node publishes no `map -> floor_<k>` for it (`floor_<k> -> odom`
still), and a warning says why and that anchors place it (`strataslam fuse --anchors`). Reached again later from a
placed floor across a measured turn, it is placed from there. The scenarios judge the live placement of the floors
measured transitions join to the lowest, as they already left out those an Unknown ride reached (ADR-0099,
ADR-0153). The offline fusion already took no relative pose from a transition with a tracking gap; without anchors
it still places such a floor where the odometry left it, warned as weak (left open: that constraint's heading is no
better known than the transition's).

**Consequences.** S17 and S13 seed 9105: the floor is not placed in `map`, and the run passes S17's criteria; S13's
still fails its 0.25 m height bound by 0.26 m, the height of the climb while blind, as before. A robot on such a
floor has no pose in `map` until the fusion or anchors place it, instead of a pose 43 m away. With an IMU the
gyroscope's turn is taken through the restart and nothing changes; a run whose transitions kept tracking is
unchanged.

**Tests.** `Scenario.AFloorReachedAcrossAnUnmeasuredTurnIsNotPlacedByIt` (moved from `known_critical_test.cpp`),
`TransitionRecord.ItsHeadingIsKnownOnlyWhenASensorMeasuredTheTurn`.

## ADR-0169 · Frames far apart are bridged at the IMU's pace; an IMU with gaps is said

The re-audit's C13 (V2-01): the node short of CPU (a 3-4 % share of a core) dropped LiDAR scans, and frames reached
the SLAM 5-20 s apart. The floor manager stepped once a frame, with the IMU's mean since the previous one, so a ride's
push and brake averaged out: an elevator ride went unseen, its two floors merged, or was measured +5.4 m for +3.7 m.
In the simulator (a building's elevator ride, LiDAR and IMU with scans lost in bursts) 20 of 42 hand-held runs and 23
of 45 ground-robot runs with wheel odometry ended wrong. The IMU's own samples were lost too, before the SLAM: the
node read them in the same thread as the clouds.

**Decision.** When the last frame the manager took is more than 0.3 s old, it is first stepped every 0.1 s through
the IMU in between, the odometry held where the last frame left it (`FloorSample::bridged`): what the odometry did
meanwhile is not known, and the next frame brings it as before. The IMU's departure test takes no base motion from a
bridged step (interpolated, the robot's motion across the gap hid its rest in the cabin). A step that ends a transition (or loses track) stops the bridge: the frontend restarted and the
altitude was rebased there, the held pose is from before, and the frame is not fed (a ride end followed by the stale
frame was a second ride). The IMU after it goes to the next frame. The node reads the IMU, the barometer and the
wheel odometry in a thread of their own. When over 10 % of the IMU's last 10 s is missing in gaps over 0.1 s, a
warning says that a floor change it measures may go unseen or be mismeasured, and that the driver, the transport or
this process short of CPU lost them; "complete again" under 3 %.

**Consequences.** The sweeps: hand-held 3 of 42 wrong (two false ramps of a rig without a barometer, as before, and
one ride missed with 30 % of the IMU lost in 0.3 s bursts), ground robot 1 of 45 (the IMU lost 1.6 s of the ride's
push: a push measured at half the brake is no ride). On the recorded data only Elevator-VIGS Office3 changes: a
2.05 s gap of its LiDAR in the ride down is bridged, the ride measured as before (2e-5 m apart), and the map after it
differs by a loop closure and a keyframe; its round trip ends 0.98 m off in height for 0.84 m. Shorter IMU gaps are
not counted: that IMU (400 Hz) misses 10 % in gaps of 10-40 ms, which hide no push, and was warned of on all 16 runs. A run whose frames are never 0.3 s
apart is unchanged. Not done: a ride measured through an IMU with gaps is not made an unobserved transition; only the
warning says it may be wrong.

**Tests.** `ElevatorRide.ARideBetweenScansFarApartIsMeasured`,
`Scenario.AnElevatorRideBetweenFramesFarApartIsMeasured` (a camera and a ground robot's LiDAR, 11-13 s
without frames across the ride), `FloorRevisit.AnImuWithGapsIsSaidToMissFloorChanges`,
`Simulator.DroppedFramesNeverCome`.

## ADR-0170 · A floor reached across a blind turn is turned about where the body was blind

After ADR-0168 the node no longer publishes a floor reached across a turn nothing measured, but the saved map still
placed it where the odometry left it (`metadata.placement`, 12-46 m and about 90 deg off), its root
`global_cloud.pcd` drew it so, and `strataslam fuse` placed it there too, warned as weak. The sixteen runs of
`docs/known_failures.json` (S08, S13, S16, S17 of v0.9.2's nightly) were severe on that placement. The odometry is
right on either side of the blind stretch: the floor reached is the true one turned by an unknown angle about where
the body was, give or take how far it moved while blind. In S17 seed 1005 the structure alone fits the true pose
(score 0.99) and another at 0.945: without that point the match is ambiguous.

**Decision.** A transition that lost track across an unmeasured turn records `blind_point`, where the body was when
the odometry first restarted, in the yaw-only frame of the base at `kf_after`, and `blind_reach_m`: `blind_speed_factor` (2)
times the speed over the keyframes of the 3 s before the loss (2 m/s without them) times the time blind, plus
`blind_reach_margin` (2 m). With
more than one blind restart in a transition none is recorded. A floor the run does not place is saved with
`placed: false` and left out of the root `global_cloud.pcd`. The fusion turns such a pair about the point: the
structural stacking searches every heading, and only poses that keep the point within its reach compete
(`StackingOptions::pivot`); the winner is used when it scores `min_score` and is unambiguous among those, as any
stacking. Initial values are propagated again after the stacking, the odometry's placement last. A floor with
`placed: false` that no accepted transition with a known heading, structure match or anchor joins to the root is
listed in `FusionResult::unplaced`: `floor_transforms.yaml` says `placed: false`, `global_cloud.pcd` leaves it out and
a warning asks for anchors. Its odometry placement is held with sigmas of pi in heading and 50 m in x and y, so that it starts the search
and decides nothing. The scenarios no
longer judge the live placement of a floor the run did not place; they fuse the map and fail when the fusion places
such a floor over 1 m or 5 deg off (`unplaced_fused_err_m`, `unplaced_fused_rot_deg`), which `scripts/seed_gate.py`
counts as severe above 5 m or 10 deg. `strataslam_tools` reads neither a `placed: false` placement nor a fused
transform so marked. A loaded map keeps such a floor unplaced, and the fusion does not compare its fused pose with
that placement ("fused ... from where the live map placed it").

**Consequences.** The sixteen runs: S16 (2) and S17 (5) are placed by the fusion 0.23-0.86 m and at most 2.4 deg off;
S08 (5) and S13 (4) stay unplaced, their structure about the point a corridor that fits as well slid along itself.
None is severe, and `docs/known_failures.json` is empty. S13 1006, S17 1005 and S17 1006 still fail their 0.25 m
height bound (0.25-0.52 m: the climb measured while blind), as before. A map without the new fields reads as placed,
without a blind point. Left open: a floor reached blind in a corridor needs anchors; a transition blind twice keeps
no point.

**Tests.** `FloorStacking.TheBlindPointTellsApartTheHeadingsASymmetricBuildingFits`,
`Fusion.AFloorReachedAcrossABlindTurnIsPlacedByItsStructureAboutTheBlindPoint`,
`MapIo.AFloorNotPlacedAndTheBlindPointAreSavedAndOlderMapsHaveNeither`, `MapLoad.AFloorTheRunDidNotPlaceStaysUnplaced`,
`FloorRevisit.AFloorReachedBlindWithNothingMeasuringTheTurnIsNotPlacedByIt` and
`Scenario.AFloorReachedAcrossAnUnmeasuredTurnIsNotPlacedByIt` (extended),
`test_a_floor_the_run_did_not_place_is_severe_only_when_the_fusion_places_it_wrong`,
`test_a_floor_not_placed_is_no_placement_and_no_fused_transform`.

## ADR-0171 · A walk the odometry did not see at a ride's doors makes no continuous transition

The re-audit's C4, its last part (FUS-20; ADR-0165 took the IMU silent in the ride): S06 with the camera dark from
2.2 s before the ride to 3 s after it. The floors were right and no loop joined them, but the floor reached was 1.06 m
off (published 1.22 m), and its transition said it was tracked throughout, its place known to 5 cm. The loss before
the ride opened a pending session; the ride's start restarted the frontend and dropped that session, keyframe-less,
and with it the loss. The walk into the cabin and out of it was never measured, and nothing said so.

**Decision.** A ride the odometry did not see that starts with a session lost and nothing tracked since records that
loss, from the last keyframe before it to the ride's start; a loss that restarts the frontend between a transition's
end and the first keyframe on the floor reached adds its time from the transition's end. Such a transition is no
continuous one, and its place is known to as far as the body may have walked blind (`blind_speed_factor` times the
speed over the keyframes of the 3 s before the transition's last keyframe, times that time, plus
`blind_reach_margin`), taken as three sigma in x and y; its heading and height stay as measured. A warning says how
long it walked blind and to how much the floor's place is known. The fusion, which takes no relative pose from a
transition not tracked through, holds the odometry's placement of a floor so reached to that transition's sigma
instead of a metre: its structure places it. The scenarios judge each floor's live and published place against
what the map declares of it, one metre or three sigma of a transition not tracked through on its way from the lowest
floor, and fuse the map to hold the fusion's place of a floor whose bound is over a metre to 1 m and 5 deg
(`gap_fused_err_m`, `gap_fused_rot_deg`, counted by `scripts/seed_gate.py` as severe above 5 m or 10 deg).

**Consequences.** S06 seed 42 with the camera blind at the doors: the transition is no continuous one, its place
known to 10.6 m; the live floor stays 1.06 m off, within that; the fusion places it 0.11 m off (1.1 m before, the
transition's 5 cm overruling the structure). A transition lost mid-stairs (sigma 0.5 m) is now judged to 1.5 m live,
as it declares. A run tracked throughout is unchanged. Left open: what the robot publishes for such a floor is the
odometry's place until the map is fused.

**Tests.** `ElevatorRide.ARideWithTheOdometryBlindAroundItIsNoContinuousTransition`,
`Fusion.AFloorReachedAcrossAWalkNotSeenIsPlacedNoBetterThanItsTransitionSays`,
`Scenario.AnElevatorRideWithTheCameraBlindAtItsDoorsSaysWhatItDidNotSee` (moved from `known_critical_test.cpp`),
`test_a_floor_the_run_did_not_place_is_severe_only_when_the_fusion_places_it_wrong` (extended).

## ADR-0172 · An IMU tilted off its TF is left as a known limitation

> Not a limitation any more: the IMU is turned at the first corner (ADR-0233), and what was mapped before it is levelled with it
> (ADR-0274). Under 3 degrees it is still taken for an accelerometer's offset, with the same result.

The re-audit's C10 (FUS-01): S06, a hand-held camera with an IMU really pitched 5 deg from its TF, drew three floors
for two, with false ramps of -4.2 m and -6.0 m. The visual odometry's tilt is held within 2 deg (the LiDAR's 1 deg)
of the IMU's up, which the TF puts 5 deg off, so every metre walked forwards dropped about 5 cm. The mounting learnt
from the turns (ADR-0102) read 3.2 deg and kept the TF. The turns it pairs with the gyroscope are the odometry's after
the bound, which turns the pose towards the IMU's up at each frame: at every heading the bound's rotation carries part
of the IMU's tilt into them, and the TF's error reads short.

Tried: the turns as the tracking measured them, before the bound. On S06 they read the IMU 5.7 deg off, the clean run
0.0 deg; but the TF is replaced only if it is more than 10 deg off and explains the turns clearly worse (ADR-0102: on
recorded data the turns put a right factory TF 10 deg off), and here it left 8.4 % of them unexplained against
7.4 %: still three floors. Nor are those turns clean: the tracking runs against a map made of bounded poses, and on
the simulator they read a gyroscope bias of 0.02 rad/s where there is none, 0.04-0.08 rad/s for a real 0.02 (C11), and
an accelerometer offset of 1.6 deg as 1.0 deg of TF. Only said in the log, beside "the TF is kept", they put the IMU
3-8.8 deg off on five recorded hand-held runs whose bounded turns read 1.6-1.9 deg (GEODE alpha, beta, gamma;
Elevator-VIGS Campus2 and Residential3, whose floors come out right, which an IMU 5 deg off its TF would not give): a
false alarm. Replacing the TF's tilt on them, or on them and the IMU's gravity against the floors seen, is the step
ADR-0102 guards against, on evidence no recorded run supports.

**Decision** (superseded by ADR-0233 for tilts over 3 deg). A known limitation (user's decision, 2026-12-19), documented in `docs/user/troubleshooting.md`. Nothing
in the code changes: the mounting is learnt and said as before.

**Consequences.** S06 seed 42 with the IMU pitched 5 deg still draws three floors
(`KnownCritical.C10AnImuFiveDegreesOffItsTfDrawsNoFalseFloor` stayed `WILL_FAIL` until ADR-0274). What would close it: a measure of the
IMU's tilt on the base that does not go through the bounded odometry and holds on recorded hand-held runs.

## ADR-0173 · After a start that moved, the IMU's gravity waits for the bias the turns show

The re-audit's C11 (CIERRE-12 = FUS-02): S06, a hand-held camera, the IMU's TF right, a gyroscope bias of 0.02 rad/s
and a walk that starts moving. A third floor, from a false ramp of 1.94 m; ADR-0156 said the bias in the log and
changed nothing. A start that moves measures no bias at rest: the gravity tracker's integral learns it, and a
hand-held rig's loop keeps its 10 s time constant (ADR-0164: at 3 s it learned the gait as a bias), so after the
31 s it waits it had learned about half. From then its up, 6 deg off, bounded the camera's tilt, and the odometry
climbed 0.3 m/s from 32.5 s. The turns had the bias right (0.019-0.020 rad/s; ImuMount, ADR-0156).

Tried: taking the turns' bias into the integral as soon as they give it. S06 kept its false floor (2.72 m: up was
already off when it came), and holding up() until the bias was taken in and up had settled again (20 s) fixed S06
but worsened the two recorded hand-held runs whose turns show a bias (Elevator-VIGS Campus6 0.56 -> 0.83 m,
Residential2 1.02 -> 1.46 m): taken in, the turns' bias of a real walk is not the gyroscope's.

**Decision.** After a start that moved, on a platform other than a ground robot (whose loop converges at 3 s,
ADR-0164), `GravityTracker::up()` waits also until its own integral has learned the bias the turns show, within
0.005 rad/s (what they resolve; up is then still a few degrees off, half as far as at 31 s, and the loop takes the
rest away). Until the turns give one it waits too, for three more time constants (61 s from the start): a body that
has not turned 180 deg by then may never, and its gravity is ready as before. The turns' bias is only compared,
never taken in. A start at rest, whose bias is the first second's mean, does not wait. The log says when the gravity
starts to bound the attitude. While it waits, the attitude is what the frontends track (as in the first 31 s), and
the rides are measured along the provisional vertical (ADR-0157).

**Consequences.** S06 seed 42 with 0.02 rad/s: two floors, every criterion met; up() ready at 127 s instead of
31 s. The 320 seeds: the same seven non-severe failures; S11, S15 and S06 runs differ by millimetres. Real data:
Elevator-VIGS, GEODE, Odyssey and the Summit runs as before. A rig that never rests nor turns (a vibrating one held
still) has its gravity, and what is measured through it (the IMU's vertical noise), 30 s later than before.

**Tests.** `GravityTracker.AStartThatMovesWaitsForTheBiasTheTurnsShow`, `GravityTracker.AStartAtRestDoesNotWaitForTheTurns`,
`Scenario.AGyroscopeBiasLeftInDrawsNoFalseFloor` (moved from `known_critical_test.cpp`);
`ImuMount.AVibratingImuIsSaidAndACleanOneIsNot` runs 110 s instead of 80.

## ADR-0174 · A floor whose height nothing measured is marked so

The re-audit's C9 (CIERRE-09) asks for a floor that is either identified or declared doubtful. ADR-0167 kept the
level `open_new_floor` guesses (a storey above the floor left, after a loss nothing measured) from drawing another
floor on it, but left that guess unmarked: the map saved it as a measured height, `strataslam fuse` placed it by the
height prior as if it were one, and nothing told the operator. A floor reached from it by stairs or a ride has its
height measured from a guess, and is no better known.

**Decision.** The run keeps the floors whose height above floor 0 nothing measured: the one `open_new_floor` opens
(relocalization gave up, the place verified on two floors or on none, or a ride's height was lost) and any new floor
reached from one of them. Each says so when it opens (a warning: its height is a guess). The map writes
`height_known: false` in its `metadata.yaml` (only then; a map written before has every floor's height measured), a
loaded map keeps it, and `floor_status()` and `/strataslam/floor_state` (`height_known`) say it of the active
floor. The fusion lists in `FusionResult::height_unknown` the floors so marked that no accepted measurement links to
the root's height: a transition the odometry tracked, a barometric height, an anchor set with `use_z`, a declared
same level. The height prior, where the odometry left a floor and a structure match (which compares no heights) do
not count. `floor_transforms.yaml` says `height_known: false` for them and the report warns. Their placement is the
guess, as before: nothing moves.

**Consequences.** `UPDOWN` with 8 s blind (the scenario test): the floor opened after the loss and the one its
stairs down reach are marked; the three mapped before are not. A run whose floor changes were all measured is
unchanged, its map byte for byte. Place recognition searches a keyframe's own floor only, so no loop joins a floor
of unknown height to another. Placing such a floor in `map` live is unchanged (the guessed level), and the
operator is told; what a localizer should do with a doubtful floor is left to it.

**Tests.** `FloorRevisit.AFloorOpenedByAChangeNothingMeasuredIsOfUnknownHeight`,
`MapIo.AFloorOfUnknownHeightIsSavedAndOlderMapsHaveNone`, `MapLoad.AFloorOfUnknownHeightStaysSo`,
`Fusion.AFloorOfUnknownHeightStaysSoUntilSomethingMeasuresIt`,
`Scenario.StairsDownAfterALossOnFloorsBuiltAlikeAreNotPutOnAnotherFloor` (the floors after the loss marked),
`test_standard_topics.py::test_the_floor_state_says_the_floors_height_was_measured`.

## ADR-0175 · With the robot's odometry, what a scan observes of its translation is judged against the map

The re-audit's C1 (PIPE-02, MAT-01, CIERRE-06) drove ADR-0103's featureless corridor with the default sensor, 16
rings and 50 m, along 160 m: 42.8 m off after 60 m, 595 scans `Degraded` and none `Lost`, and 41.2 m off with
perfect wheels as the prior; the full system, without wheels, 108 m off after 140 m, its map 32 m of the corridor.
The axis was never flagged: 54-99 scan points faced it, against a threshold of 20. Where a sparse ring meets the
floor and the walls its points lie along a curve, and a normal fitted to a few of them, from that ring and the next,
both in a plane across the corridor, faces the corridor's axis. Filtering the normals by their planarity (the
eigenvalue ratio) or by the spread of their points in elevation does not remove them: such a corner trace is locally
as flat as a wall.

**Decision.** When the robot's odometry predicts the scan (`external_odometry` with `prior: true`, ADR-0071), what
the scan observes of its translation is judged against the map: each point's nearest map point within
`max_correspondence`, the map's normal there (estimated over the local map, built from scans taken along the way:
the floor's and the walls'), rotated into the scan's frame, the same Schur complement and the same count of facing
points (ADR-0103). A direction faced by fewer than `min_facing_points` takes the odometry's motion, as before, and
`TrackingQuality::translation_facing` reports the map's count. With fewer than 10 correspondences (the first scans
of a local map) the scan's own normals decide. The rotation is still judged by the scan's normals (no case fails),
and so is everything without the robot's odometry.

**Without the robot's odometry, not solved.** Three criteria were measured and rejected:
- the map's facing count: on the hand-held Elevator-VIGS recordings it stays below 20 for up to 32 s (Campus2) while
  the registration is well constrained: it would declare losses there;
- the ratio of the map's translation information (smallest over largest eigenvalue): 0.0025-0.0047 along a clean
  corridor, above 0.01 on the real recordings (Summit, GEODE, Elevator-VIGS, Odyssey) but for isolated scans (down
  to 0.0012 on GEODE stairs_gamma, never below 0.01 for more than 0.1 s), but without the wheels
  the frozen scans enter the map before the axis is flagged, and its ratio rises to 0.010-0.064; with 0.007 as the
  threshold only the 64-ring sensor declared the loss, and the full system got worse (two sessions, 54 m rms);
- the registration Hessian's ratio: 0.0026 in the corridor, 0.004 on Elevator-VIGS Station2.
Without the robot's odometry a LiDAR in a featureless corridor longer than its range stays `Degraded`, its pose
frozen (16 rings 42.8 m off after 60 m, 32 rings at 15 m 60.0 m, 64 rings 30.8 m): a known limitation, listed in the
troubleshooting guide, which says to give it the wheels with `prior: true`.

**Consequences.** The re-audit's corridor (16 rings, 50 m, 60 s at 1 m/s from 20 m before the end wall's range): with
perfect wheels 0.43 m off (41.2 m); 32 rings at 15 m 0.21 m (12.9 m), 64 rings at 50 m 0.55 m (29.2 m). The full
system with wheels as the prior, 140 s: 0.19 m off at the end, the map the whole corridor (467 keyframes, 0.16 m
rms). Without wheels, or with the gyroscope only, unchanged. In a corridor with pillars in view and wheels reading
10 % long, the map's normals face the axis and the registration corrects the wheels.

**Tests.** `LidarDegeneracy.ASparseLidarsCorridorIsCarriedByTheWheels` (16 rings, 50 m: 41.2 m off before),
`LidarDegeneracy.PillarsInViewCorrectWheelsThatReadLong`.

## ADR-0176 · A loop closure that turns the graph by more than 90 deg is refused

The re-audit's C2 (PIPE-01) drove a 140 m corridor with pilasters every 7 m, LiDAR only: a loop closure from 108 m
down the corridor back to its start, turned by 180 deg (the corridor is the same both ways round), passed the
Mahalanobis gate and left the map 7.3 m rms off (15 m at worst) while the odometry was 0.5 m off; another seed, the
same at 101.6 m. Its scans face every direction (the pilasters), but most of its keyframes are `Degraded` (GICP's
regularized covariances keep the translation Hessian's spectrum low along a corridor's axis, ADR-0103), and a
`Degraded` step's odometry sigma is x10 in all six directions (ADR-0012): after 110 m the heading was known to about
40 deg, and the gate, linear in the error, took a half turn for a 4.5-sigma one (chi2 about 17.5 against 22.46).

**Decision.** A loop closure whose measured relative pose turns the graph's estimate of one keyframe from the other
by more than `BackendConfig::loop_max_turn_deg` (90 deg) is refused, before the gate: in `Backend::loop_consistent`
and in `FloorGraph::add_loop` when it checks the consistency. A half turn is not an error the linearization can
judge (the rotation's logarithm is singular there), and a graph whose heading drifted by a quarter turn between two
of its keyframes is not one a loop closure mends. The limit compares the loop with the graph's own estimate, not
with the relative heading: a place come back to the other way round is not turned.

**Rejected.** Keeping a `Degraded` step's rotation sigma nominal when its scans faced every direction (the LiDAR's
`Degraded` is the translation Hessian's): the corridor's false loops were refused too, but on the real recordings
the rotation of such steps is less reliable than the nominal sigma says. Elevator-VIGS: 15 of 16 differed, Office3
0.98 -> 1.82 m, Office4 0.00 -> 1.28 m, Residential3 0.41 -> 2.89 m off at the level; Summit E4: its marks on
stacked floors 1.5 -> 9.2 m apart. The re-audit's other proposals, a temporal confirmation in periodic places and a
bound on the displacement, were not needed here; a periodic place the odometry cannot tell apart (two identical
rooms) is C3.

**Consequences.** The re-audit's corridor (16 rings, LiDAR only, 140 s): the auditor's seed 7.30 m rms -> 0.30 m
(the true loop at the end kept), seed 202 6.99 -> 0.16 m, seed 203 (no false loop before) 0.238 m unchanged. No
loop on real data turns its graph by as much: Summit, GEODE, Elevator-VIGS and Odyssey give the same maps, and so do
KITTI odometry 00 and 05 (LiDAR only, 88 and 42 loops evaluated, ATE 0.75 and 0.27 m).

**Tests.** `LidarDegeneracy.AFalseLoopTurnedByHalfATurnInADegradedCorridorIsRefused` (checked and added: both
accepted before).

## ADR-0177 · A lost session whose place verifies at two places of one floor is not placed

The re-audit's C3 drove two rooms built alike on one floor, 22 m apart, LiDAR and IMU: from room B back to room A,
then a blackout of 20 s in room A. Kept on its floor (the IMU saw no change of level), the session could have gone
22 m and more (`pending_reach`, ADR-0105), and its first keyframe verified both at room A's keyframes and at room
B's. Each floor took the first candidate that verified, here room B's: the session was placed 22 m off (rms 22.0 m
over its 53 keyframes) and 7 of the run's 21 loops after it joined it to room B. A place that fits twice on one
floor does not say where the session is any more than one that fits on two floors (ADR-0105).

**Decision.** `resolve_pending` verifies every admissible candidate, not each floor's first. Two that put the
session farther apart than a rival solution of a loop (`tuning.loop_rival`: 1 m or 15 deg) tear their floor; a
session whose place tore a floor is not placed: a warning says how far apart and where ("relocalization ambiguous:
the place verifies at two places 21.7 m / 0 deg apart on floor 0 ..."), `SlamSystem::ambiguous_relocalizations`
counts it, and it is given up as when nothing
verifies (kept on its floor with the height sensors, linked to its last keyframe, or a floor of its own). As at two
floors, a later keyframe that verifies at one of the places only says the other's candidate was not found that
time, so the session is not left pending for it.

**Consequences.** The re-audit's rooms (16 rings, IMU, 20 s blind): no false loop (7 of 21 before), the session's
keyframes 9.9 m rms off instead of 22.0 m, the map before the blackout unchanged (0.06 m). The session is kept where
it was lost: its keyframes are off by what the body moved blind, and its loops back to room A are refused by the
gate against the bridge; that is what a relocalization that fails does, and it is said. The other blackouts (8 s
with and without the IMU, 10 s without) do not reach room B and are unchanged. Every candidate verified costs a
registration more per keyframe of a pending session, while it is pending.

**Tests.** `LoopAmbiguity.ASessionLostInOneOfTwoRoomsBuiltAlikeIsPlacedInNeither` (checked and added: placed in room
B before).

## ADR-0178 · A floor of a run on a loaded map that was not relocalized is not placed

The re-audit's B-1 (ARQ-01, the same as ROB-11): a run that continues a saved map waits for its first session to be
relocalized on it (ADR-0146). When its place verifies on none of the map's floors (a part not mapped) or on several
(floors built alike, without `output.start_floor`), the session is given up and gets a floor of its own. Nothing ties
that floor to the map's: the run's odometry starts where the map's frame is, not where the run is. It was placed
there all the same: S11 continued on floor 1 without `start_floor`, 156 keyframes on a new floor 3 placed with the
run's odometry as the map's frame, 20 m off in the plane and published so; the map saved it as placed. ADR-0174
already marked its height as a guess; its place was not.

**Decision.** A floor that `give_up_pending` opens for the first session of a run on a loaded map that has no
keyframe of its own before the loss, or for a session lost on a floor that is not placed, is not placed: the same
state as a floor reached across a turn nothing measured (ADR-0168). `floor_anchor_from_odom()` gives none and the
online fusion leaves it out, so the node publishes no `map -> floor_<k>` for it; the map writes `placed: false` and
leaves it out of `global_cloud.pcd` until the fusion or anchors place it (ADR-0170); a warning says why.
`SlamSystem::FloorStatus::placed` and `/strataslam/floor_state` (`placed`) say whether the active floor is placed,
for this and for ADR-0168's floors.

**Consequences.** A run on a loaded map that is relocalized, and every run that starts a map, are unchanged. A robot
on such a floor has no pose in `map` until the floor is placed, instead of one 20 m off.

**Tests.** `MapLoad.AFloorOfARunNotRelocalizedOnTheMapIsNotPlaced` (and a floor reached from it after a loss),
`Scenario.AContinuedRunThatIsNotRelocalizedIsNotPlaced` (checked and added: placed before),
`test_standard_topics.py::test_the_floor_state_says_the_floor_is_placed`.

## ADR-0179 · Keyframes that are no place stay none in a map continued

The re-audit's CIERRE-14: some keyframes are no place of their floor, never offered to its loops and relocalizations:
those taken in the cabin of a ride the odometry did not see (ADR-0107: a cabin looks the same on every floor) and
those taken mid-climb. The map did not say which, and `load_map` made every keyframe a place again: a run continuing
the map could be relocalized onto a cabin a storey off, what ADR-0107 had stopped.

**Decision.** The run keeps which keyframes it made places (`register_place`). The map writes the others of each
floor as `not_places: [ids]` in its `metadata.yaml` (only when there are some; a map written before has none), and
`load_map` does not make them places.

**Consequences.** A map whose keyframes are all places is written as before, byte for byte. Older maps load as
before.

**Tests.** `MapIo.KeyframesThatAreNoPlaceAreSavedSo`, `MapLoad.AKeyframeThatIsNoPlaceStaysNone`.

## ADR-0180 · After a restart of the odometry its correction is the floor's own

The re-audit's ROB-08: a restart of the odometry (a tracking loss, a ride the odometry did not see) puts it at the pose
the graph corrected (`restart_frontend`, from `corrected_last_pose`), so that the drift already corrected does not go
on into the new session. `floor_from_odom()`, the correction published as `floor_<k> -> odom`, is the floor's latest
keyframe's optimized pose against its odometry pose; until a keyframe of the new session joins the floor it was still
the old session's, and was applied a second time to an odometry that already carried it. In a run the correction is
small and nobody saw it (S11: 0.08 m); on a loaded map it is the whole relocalization: S11 continued from floor 1
with `start_floor`, the robot was published 22 m off through the elevator ride (the re-audit measured 33 m), until a
keyframe of floor 2. ADR-0137's measure of the published robot's jumps did not see it either: it carries the current
odometry pose by the previous output's correction and by this one's, and assumed `odom` does not jump.

**Decision.** While the floor's latest keyframe is older than the last restart, `floor_from_odom()` is the floor's
own `T_floor_odom` (the odometry is in the floor's frame already), as for a floor with no keyframe yet.
`SlamSystem::odometry_restarts()` counts the restarts, and `OutputContinuity::add` takes it: across a restart it
compares the robot published with the previous output's, which moved one frame's worth since.

**Consequences.** The ride above: largest jump of the published robot 0.03 m (22.0 m before, now measured). A
restart in a run without a loaded map changes the published pose by the drift its loops had corrected, no more.
Across a restart the measure is now what a reader of the output sees, the body's motion while it was not published
included: a ride the odometry did not see shows at its floor change as the ride's height, the published robot having
held its height through the cabin and stepped by the ride as it ended (Summit E2: 3.50 m vertical and 0.02 m sideways
at each ride, read before as 1.13 m sideways and 0.19 m vertical, the frames compared instead of the robot; S05, S06,
S07 and S11 about 3 m), and a restart on a floor shows the motion made blind (S08 0.14 m). The maps are unchanged.

**Tests.** `Scenario.AContinuedRunIsNotPublishedOffThroughARide` (checked and added: 22.0 m before),
`OutputContinuity.AcrossARestartThePublishedRobotIsCompared`.

## ADR-0181 · A start floor the place cannot check is said so

The re-audit's ROB-12: `output.start_floor` is taken as true (ADR-0146): the run on a loaded map is relocalized on
that floor only, or kept on it. On floors built alike the place verifies on the floor given whatever floor the robot
is on, so a wrong one was accepted in silence: S11 started on floor 2 with `start_floor: 1` was mapped onto floor 1,
up to 30 m off in the plane and a storey in height. Nothing in the run can tell floors built alike apart; a
barometer's absolute pressure drifts with the weather between the two runs by more than a storey.

**Decision.** While the first session on a loaded map waits for its place on the floor given, the LiDAR's
candidates on the other floors are verified too, only to see what the place says of the floor given: placed on it
while the place also verified on another, a warning says that nothing checks the floor given ("start floor 1: the
place verifies on floor(s) 0, 2 as well (floors built alike?) ..."); kept on it without its place verifying there
but having verified on another, a warning asks whether `output.start_floor` is right. The run still follows the
operator.

**Consequences.** One registration more per candidate of another floor, while the first session is pending. A run
without `start_floor` and every run that starts a map are unchanged. The scenario tests keep what the system warned
of (`ScenarioResult::warnings`).

**Tests.** `Scenario.AStartFloorThePlaceDoesNotCheckIsSaidSo` (checked and added: nothing said before).

## ADR-0182 · The LiDAR's constant velocity is per second, and a degraded step is bounded in every direction

Running NTU VIRAL (a DJI M600 with two Ouster OS1-16 and a VN100) showed two faults in the LiDAR frontend's
prediction. (1) The constant velocity was a delta per scan: a merge of the two LiDARs that dropped 0.8 s of scans a
tenth of the time predicted an eighth of each turn made in a gap, the registration fell in a wrong minimum, and eee_01
ended 80 deg off in heading after three turns (8.1 m ATE against 0.10 with one LiDAR). The deskew divided that delta
by the time since the last scan, which after a gap is many scans'. (2) A degraded registration was bounded by
`max_acceleration` along its weakest direction only: 20 m up (spms_01, LiDAR alone, degraded the whole flight), a
scan took +2.7 m upwards, across that direction, and the velocity model carried it on, +8 m/s, 30 m up and upside down
in 12 s (24.2 m ATE).

**Decision.** The constant velocity is a delta over the mean time between the scans it was measured over, applied
over the time since the last pose (at most 1 s), and the deskew takes that velocity's own time. A degraded
registration leaves the prediction by no more than `max_acceleration` over the time since the last pose squared, in
any direction, once the velocity has been measured since the (re)start (right after one the prediction is a
standstill). After a restart the velocity starts from the first scan tracked, not from the pose restarted at.

**Rejected.** The gyroscope's turn in the prediction out of confined spaces (as the confined space has it): it took
eee_01's merged run to 0.10 m instead of 0.72, but on hand-held recordings it made the registration's start worse
(16 Elevator-VIGS rides: their height errors summed 6.51 -> 7.63 m and one false level more; Odyssey's car parks
0.51 -> 0.53 and 0.40 -> 0.44 m).

**Consequences.** NTU VIRAL, ATE RMSE before -> after: eee_01 with the merged LiDARs 8.12 -> 0.72 m; spms_01 LiDAR
alone 24.2 -> 4.7 m (no runaway; its attitude still drifts by tens of degrees 20 m up with nothing to level it: the
aerial platform's warning without an IMU stands); eee_01 with the IMU 0.316 -> 0.228 m, rtp_01 0.364 -> 0.379 m;
eee_01 LiDAR alone 0.095 m unchanged. Elevator-VIGS: height errors summed 6.51 -> 5.44 m, false levels 2 -> 1;
Odyssey 0.509 -> 0.476 and 0.402 -> 0.390 m; Summit E1-E4 and RR the same floors and transitions; KITTI 00 and 05
0.751 -> 0.758 and 0.270 -> 0.278 m.

**Tests.** `LidarFrontend.AfterScansLostInATurnTheConstantVelocityPredictsTheWholeGap` (yaw 8.4 deg for 78 before),
`LidarFrontend.ADegenerateRegistrationJumpsInNoDirectionFurtherThanAnAccelerationAllows` (0.80 m for 0.30 before).

## ADR-0183 · A multirotor's own accelerations neither lean its gravity nor pass for rest

On NTU VIRAL's flights (a DJI M600, a VN100 IMU) the IMU made the height worse than the LiDAR alone: z RMSE eee_01
0.06 -> 0.21 m, rtp_01 0.11 -> 0.33 m. A multirotor speeds up and brakes by tilting its whole body; its accelerometer
feels only the rotors' thrust, along its own z, whatever the tilt. To the gravity tracker an acceleration looked like
level flight, and the gravity priors took it as rest. ADR-0166 gave the tracker and the priors the base's
acceleration by the odometry, but for ground robots only; the flying sensor was left out with the hand-held one,
whose odometry carries its gait, though nothing had been measured on one.

**Decision.** A flying robot is treated as a ground one in ADR-0166's items 1-3 and 5: the odometry's acceleration
of the base goes to the gravity tracker, which holds the accelerometer back while it lasts, and a gravity prior is
not added while it leans the force by more than the prior's sigma. Its IMU heading is the TF's, as it already was
for everything else, so the acceleration is taken in the IMU's frame without waiting for a heading to be learned.
Only a hand-held sensor is left out.

**Consequences.** NTU VIRAL with the IMU, ATE RMSE (z) before -> after: eee_01 0.228 (0.207) -> 0.223 (0.205) m,
rtp_01 0.379 (0.334) -> 0.288 (0.244) m, spms_01 2.50 (2.42) -> 0.94 (0.83) m; with the LiDAR alone 0.095, 0.183 and
4.72 m. spms_01, 20 m up where the LiDAR alone drifts, is now four times better with the IMU than without. eee_01
and rtp_01 stay worse with it: the IMU's up and the LiDAR's disagree by a fixed 1.3-1.8 deg in the body, and both
the levelling of the LiDAR (`max_tilt_error_deg`) and the priors pull the map to it (with neither, eee_01 is the
LiDAR alone's 0.095 m). That is left open. No recorded run of the other data sets flies; the aerial scenario S09
(camera and IMU) passes on its 20 seeds as before, its metrics within 1e-7 m.

**Tests.** `Multirotor.SpeedingUpAndBrakingNeitherTiltsNorRaisesTheMap` (0.74 m of height for under 0.3 before),
`GravityPrior.OnlyAHandHeldRigsOwnAccelerationDoesNotHoldItBack` (renamed from
`OnlyAGroundRobotsOwnAccelerationHoldsItBack`).

## ADR-0184 · A disabled IMU still says a base whose z points down

Without the IMU the map's up is the TF's: the start searches the ground plane below the base's z by the TF
(`init_gravity`). NTU VIRAL run with its VN100's frame as `base_link`, which is FRD (z down), drew the map upside
down, with nothing said but "gravity alignment applied". REP 103 wants the base z up; nothing checked it, and the IMU
that could tell was in the bag, disabled.

**Decision.** With `sensors.imu.enabled: false` and a `sensors.imu.topic` set, the node still reads that topic (live
or from the bag) only to check the TF once: the mean specific force of its first 100 samples near gravity in size,
turned into the base by the TF's mounting (none: not checked), is up. Over 90 deg from the base's z it warns that the
map will be drawn upside down, the base must have z up, or the IMU gives gravity with the opposite sign. Nothing else
reads those messages. Only a warning: an IMU disabled because it is broken could be wrong about it.

**Consequences.** NTU VIRAL eee_01 without the IMU, with its z-up `base_link`: nothing said, 0.095 m ATE as before.

**Tests.** `InputChecks.AnImuAtRestSaysWhetherTheBasesZPointsUp`,
`test_imu_start.py::test_a_disabled_imu_says_a_base_whose_z_points_down` (nothing said before),
`test_imu_start.py::test_a_disabled_imu_says_nothing_of_a_z_up_base`.

## ADR-0185 · An external odometry's jump is held: a spike dropped, a reset re-anchored

The re-audit of v0.9.2 (CIERRE-03) found that `add_odom` refused only poses that were not finite or not after the last
one. A single wheel-odometry pose 10 or 100 m off, finite, went into the LiDAR's prior, interpolated into the frames
on both sides of it, and moved the map by 0.055 times the jump in silence (S14: ATE 0.555 and 5.54 m). A reset that
stays (a driver restarted, an odometry that relocalizes in its own frame) is worse: in a room the LiDAR followed its
prior all the way, 9.7 m off for a 10 m reset.

**Decision.** `OdomJumpGate` checks each pose against the constant-velocity prediction of the poses kept over the
last 0.2 s. A pose further from it than 0.5 m + 20 m/s^2 x dt^2 / 2, or 20 deg + 20 rad/s^2 x dt^2 / 2, is a jump and
is held. If the odometry comes back to its track, the held poses were a spike and are dropped. If it goes on from
where it jumped for 0.5 s, it was a reset: the first pose after the jump goes where the track predicted it, and every
pose from then on is re-anchored the same way, so the prior sees the motion and not the jump. Held poses are counted
in `InputRejections::odom_jump` and logged as the other rejections are; a reset taken is a warning with its size.
Bounds as for the barometer (ADR-0155): two g and 20 deg are above any robot's own motion and its odometry's noise
between two poses, and an odometry read slowly catches only jumps larger than what it could have moved (at 1 Hz,
over 10.5 m).

**Rejected.** A limit on speed (a car at 30 m/s would need it above any jump a slow robot makes); a limit on the
acceleration between two poses (differentiating poses twice at 50-200 Hz turns centimetres of noise into hundreds of
m/s^2).

**Consequences.** A run whose odometry never jumps is unchanged: the gate only reads. Summit E1-E4 and RR, the
recordings with wheel odometry: the gate never held a pose, the same floors and transitions. S12 and S14 (wheels) on
20 seeds: bit-identical.

**Tests.** `OdomJumpGate.NoRealMotionIsAJump` (15 m/s, braking at 7.5 m/s^2, 2 rad/s on the spot, 1 cm of noise),
`OdomJumpGate.ASpikeIsDropped`, `OdomJumpGate.AResetIsReanchoredWhereTheTrackWent` (100 m and 90 deg),
`SlamSystemRobustness.AnOdometryThatJumpsMovesNothing` (10 and 100 m, spike and reset: the pose 9.7 and 99.7 m off
after a reset before, and nothing counted).

## ADR-0186 · A frozen IMU driver is a missing IMU

The re-audit of v0.9.2 (FUS-21) found that an IMU driver that froze, repeating its last sample with new stamps, went
unseen: `add_imu` refused only stamps that did not advance and values out of range. The frozen gyroscope rate was
integrated as a turn and the frozen force taken for gravity. In S06, 10 s frozen on the ramp fused the upper floor
6.2 m off its height; 10 s frozen during the elevator ride lost the upper floor.

**Decision.** A real IMU's noise makes even two samples equal in all six values in a row rare. A noise-free one (a
simulator's, a test's, CARLA's by default) repeats whenever the motion does not change. So the source is judged over
its first 400 samples: three equal in a row there make it noise-free, and nothing is judged frozen. Otherwise ten
repeats in a row are a frozen driver: the samples from then on are dropped as missing until one changes, the next one
coming after a gap as from a silent IMU (ADR-0169). They are counted in `InputRejections::imu_frozen`, with a warning
when a frozen run is found.

**Consequences.** A frozen IMU now does what a silent one does: frozen on the ramp, S06 meets every criterion;
frozen during the ride, the ride is a transition of unknown type with two floors, as with the IMU silent over the
same 10 s. The first nine repeats are still taken (45 ms at 200 Hz). A real IMU that freezes within its first 400
samples, or one quantized so coarsely that it repeats three samples at the start, is not watched. Real data
(Elevator-VIGS, Summit E1-E4 and RR, GEODE, Odyssey): no IMU judged frozen, the floors, transitions and errors those
of the commit before.

**Tests.** `SlamSystemRobustness.OnlyANoisyImuThatRepeatsItselfIsFrozen` (the harness's noise-free IMU never;
a noisy one frozen for 1 s: 191 samples dropped), `Scenario.AFrozenImuIsAMissingOne` (S06 frozen at 60 and 110 s:
6.17 m off and one floor of two before).

## ADR-0187 · An accelerometer at its full scale is not read

The re-audit of v0.9.2 (FUS-22) ran S06 with a 3 m/s^2 vibration on an accelerometer of a +-11 m/s^2 range: on every
peak of the vibration its z axis read 11 m/s^2, the force past it cut. The samples were read as they came: their mean
was not the force, the accelerometer's scale was learned from it (1.047, 1.108 without the samples at the full scale),
and the rides were measured wrong. At 30 Hz S06 drew three floors for two, one 8.7 m off with the vibration along z
alone, 19 m off along every axis; at 25 Hz along z, 54 m.

**Decision.** A noisy force does not read its largest value twice; an axis at its full scale reads nothing else. So,
per axis, the largest value read so far is watched, and when it is read ten times within a second, over 1.1 g (no
accelerometer's range is under 2 g), it is the axis's full scale from then on. A sample with any axis at it is
saturated: it is counted in `InputRejections::imu_saturated`, with a warning when a full scale is found, and its force
is read for nothing:

- not for the mounting (`ImuMount`), and the accelerometer's scale is no longer learned at all
  (`ImuMount::scale_unmeasurable`): the size of the mean force is wrong with the samples at the full scale or without
  them;
- not for the gravity: `GravityTracker::add(..., accel_valid = false)` carries up by the gyroscope through it, as
  through a turn that holds the accelerometer back;
- not for the floors: a frame's vertical acceleration, or a bridge step's (ADR-0169), with a saturated sample in it is
  not given, as when the IMU was silent then.

Its gyroscope is used as before. A source without noise (ADR-0186) repeats any steady force and is not judged.

The vertical acceleration of a frame with samples at the full scale was first taken from the rest: their median, or
their mean with as many left out at the other end. Neither held: over a tenth of a second a vibration's samples are not
spread evenly about its centre (25 Hz at 200 Hz, 2.5 periods), and either estimate was 0.3-0.8 m/s^2 off where the mean
of the same uncut samples was not; S06 rode on it to a floor 14 m off.

**Consequences.** On a vibration that reaches the full scale all the time the IMU measures no ride. S06, with a camera
and no barometer, is then left with the camera's odometry, whose drift reads as a gentle ramp (B-4): two floors for two
(one for two at 25 Hz along every axis), the upper one 1.8 m off with the vibration along z and 2.7 m along every axis,
never a storey or more as before; it does not pass. A rig with a barometer or a LiDAR that sees the floors measures the
rides with them. Clipping in bursts (impacts) leaves the rest of the IMU's samples in use; a ride across a burst is not
measured by the IMU, as across a gap. A real IMU's noise keeps its largest value from repeating; one quantized so
coarsely, with so little noise, that it reads the same largest force over 1.1 g ten times a second is taken as saturated.
Real data (Elevator-VIGS, Summit E1-E4 and RR, GEODE, Odyssey): no IMU judged saturated, the floors, transitions and
errors those of the commit before.

**Tests.** `GravityTracker.ASaturatedForceIsNotReadAndTheGyroscopeCarriesUp` (every other sample 3 m/s^2 off while
pitching: 0.3 deg against over 1 deg read), `SlamSystemRobustness.OnlyAnAccelerometerAtItsFullScaleIsSaturated`
(clipped under a vibration: its z samples at 11 m/s^2 counted; quantized peaks under the range and an IMU at rest:
none), `Scenario.AnAccelerometerAtItsFullScaleDrawsNoFloorThatIsNotThere` (S06, 3 m/s^2 at 30 Hz cut at 11 m/s^2,
along z and along every axis: at most two floors, none a storey off; three floors, 8.7 and 19 m off, before; since
ADR-0244 `Scenario.AnAccelerometerAtItsFullScaleDrawsTheFloorsThatAreThere`).

## ADR-0188 · A drone's sweeps are deskewed by the gyroscope

A LiDAR turns while it sweeps, and its own turn changes over the sweep. Each sweep was deskewed at the velocity of the
scans before it, so a turn that started or stopped within the sweep was taken at the old rate: the keyframes' turns
came out after the truth's, 20 ms on S02's at 10 Hz (10 ms at 20 Hz, 30 ms without deskew), 45-50 ms on
Elevator-VIGS's hand-held walks against their ground truth, 20-40 ms on NTU VIRAL's flights against the gyroscope.
The IMU measures that turn and was not used for it, and on a bag converted from another format (NTU VIRAL,
Elevator-VIGS, KITTI) it could not have been: those record each scan at its stamp, the sweep's start, before the IMU
samples taken during it. The simulator did the same.

**Decision.**
- `sensors.imu.gyro_deskew` (`auto`, `true`, `false`): with a trusted IMU and points that carry their time, the
  gyroscope's turn from the scan's stamp is taken every 10 ms over the sweep, and each point is turned back to the
  sweep's start by it, interpolated between the steps; its translation is still the scans' velocity's. If the
  gyroscope's rates do not cover the sweep, the sweep is deskewed as before. `auto`: on an aerial platform.
- The rates come ahead of the rest: `SlamSystem::preview_imu` keeps a sample's gyroscope rate only (`add_imu` previews
  its own). With the gyroscope's deskew the node previews every IMU sample as it comes and holds a scan until a sample a
  sweep after its stamp has been previewed (the sweep is the time between the scans, at most 0.5 s); what came after
  the scan (the IMU's samples, the barometer's) is held behind it and goes in the order it came. The scan goes without
  the preview if the IMU has been quiet for a second, if two scans are already held, and at the end of a bag.
- The simulator delivers a scan once its sweep is over, stamped at its start, as a driver does, and the bags it writes
  record it then.

Holding the scan alone, the rest of the IMU going on ahead of it by a sweep, moved every recorded run that has an IMU:
the floor manager took a sweep of the IMU's acceleration in the wrong frame, the gravity priors and the tracker's up a
sweep late. Taking only the IMU up to each frame's stamp did not undo it; keeping the order did (the runs with the
gyroscope's deskew off are those of the commit before, to the digit).

The gyroscope's deskew put the keyframes' turns on the truth's (Elevator-VIGS: 0-5 ms off), and with ADR-0189 lowered
the error of eleven of NTU VIRAL's twelve runs (Consequences). On the ground data it did not help: Summit E4 drew a false ramp and a fourth
floor, RR a fifth, GEODE's stairs measured 1.3-7.2 m differently, Odyssey's ATE rose 0.02-0.07 m, and Elevator-VIGS
moved both ways (Residential3 lost a level and came back 3.1 m off, Office4 1.2 m off; Office1 and Residential2 came
closer by 0.3 and 0.7 m). Why it hurts there is not found; so `auto` keeps it to aerial platforms, and the ground and
hand-held runs are those of the commit before.

**Consequences.** NTU VIRAL's six flights with the stock profiles (`auto`), ATE in m, before (gravity priors,
1 deg, velocity deskew) and after (this and ADR-0189):

| Flight | horizontal LiDAR + IMU | | both LiDARs + IMU | |
|---|---|---|---|---|
| eee_01 | 0.164 | 0.041 | 0.056 | 0.043 |
| eee_03 | 0.071 | 0.020 | 0.080 | 0.035 |
| nya_02 | 0.054 | 0.029 | 0.040 | 0.033 |
| rtp_01 | 0.553 | 0.089 | 0.063 | 0.057 |
| sbs_01 | 0.083 | 0.033 | 0.071 | 0.036 |
| spms_01 | 0.505 | 0.648 | 0.149 | 0.104 |

Both LiDARs are one merged cloud, which the bags of eee_01, nya_02 and sbs_01 first had for 46-95 % of the scans
only (their converter paired each horizontal cloud with the vertical one received before it): 0.454 m for eee_01
after this change. The table is on the bags merged again by nearest stamp.

With ADR-0189's options alone (no priors, 6 deg bound, velocity deskew) the horizontal LiDAR's were 0.071, 0.051,
0.052, 0.129, 0.044 and 1.349; at the same bound the gyroscope takes 21-61 % off the first five, and spms_01 swings to
3.2 m, one reason ADR-0189 settles on 4 deg. spms_01, 20 m up, is the one run that does worse than before, and still
better than the LiDAR alone (4.72). The live outputs of a drone come a sweep later (0.1 s at 10 Hz) when its bag or driver
publishes a scan before its sweep's IMU samples.

**Tests.** `Scenario.TheGyroscopeDeskewsASweepToItsStamp` (S02 with the IMU: the keyframes' turns lag the truth's by
20 ms with `auto` on a hand-held rig, at most 5 ms with `gyro_deskew: true`), `Simulator.ALidarScanComesWhenItsSweepIsOver`,
`SweepHold.AScanComesOutOnceTheImuCoversItsSweep`, `SweepHold.AScanAfterItsSweepIsNotHeld`,
`SweepHold.AQuietImuHoldsNoScanForLong`, `SweepHold.WhatCameAfterAHeldScanGoesAfterIt`,
`Rules.TheGravityPriorsAndTheLidarTiltBoundAreAutoOrGiven` (its `auto`).

## ADR-0189 · An aerial platform's IMU does not hold the map's attitude

On NTU VIRAL's flights the IMU still made the LiDAR's map worse after ADR-0183: its gravity and the LiDAR's disagree by
a fixed 1.3-1.8 deg in the body (eee_01, rtp_01), and both the gravity priors on the keyframes (ADR-0073) and the
1 deg bound on the LiDAR's roll and pitch (ADR-0058) pulled the map to the IMU's. On a ground robot or a hand-held rig
such an offset is measured against the floors the LiDAR sees and taken out (ADR-0072, ADR-0074); a flying robot seldom
has the floor within the LiDAR's reach, and on these flights it was never measured. NTU VIRAL with the LiDAR and the
IMU (`hi`), ATE RMSE (m):

| priors, bound, deskew | eee_01 | eee_03 | nya_02 | rtp_01 | sbs_01 | spms_01 |
|---|---|---|---|---|---|---|
| priors, 1 deg, velocity (before) | 0.164 | 0.071 | 0.054 | 0.553 | 0.083 | 0.505 |
| priors, 1 deg, gyroscope | 0.282 | 0.027 | 0.030 | 0.116 | 0.185 | 0.490 |
| none, 2 deg, velocity | 0.066 | 0.051 | 0.053 | 0.144 | 0.043 | 2.239 |
| none, 6 deg, velocity | 0.071 | 0.051 | 0.052 | 0.129 | 0.044 | 1.349 |
| none, 2 deg, gyroscope | 0.041 | 0.020 | 0.029 | 0.069 | 0.033 | 1.050 |
| none, 4 deg, gyroscope | 0.041 | 0.020 | 0.029 | 0.089 | 0.033 | 0.648 |
| none, 6 deg, gyroscope | 0.041 | 0.020 | 0.029 | 0.102 | 0.033 | 3.212 |

The LiDAR alone: 0.071, 0.051, 0.052, 0.115, 0.044, 4.72. Without the priors the IMU no longer harms, and with the
gyroscope's deskew (ADR-0188) it helps. spms_01, 20 m up where the LiDAR alone drifts, moves by metres with the bound
and is the one flight the priors held better.

**Decision.** Two options of the profile, each with `auto`:
- `sensors.imu.gravity_priors` (`auto`, `true`, `false`): whether the IMU's gravity holds the keyframes' roll and
  pitch in the graph, at rest and in motion. `auto`: not on an aerial platform.
- `sensors.lidar.max_tilt_deg` (`auto` or degrees, more than 0 and at most 90): how far the LiDAR's roll and pitch may
  stray from the IMU's gravity. `auto`: 1 deg, 4 deg on an aerial platform.

Ground robots and hand-held rigs keep what they had. A drone whose IMU is calibrated to its LiDAR may set them back.

**Consequences.** spms_01 stays the worst flight (MOLA's mapper: 0.09 m), worse than with the priors: its drift is not
this. The offset is not learned in flight, which would let the IMU hold the attitude again; that is left open.

**Tests.** `Rules.TheGravityPriorsAndTheLidarTiltBoundAreAutoOrGiven`, `ProfileWriter.ReadsBackAsTheSameConfiguration`,
`Scenario.OnAnAerialPlatformTheImusGravityDoesNotTiltTheMap` (S02 flown with the IMU mounted 1.5 deg pitched from its
TF: the keyframes' heights spread under 0.15 m; held by the IMU as before, over 0.3 m).

## ADR-0190 · People walking with the robot are a known limitation, said against the wheels

The re-audit's B-5 (PIPE-12): a group of people walking with the robot, a few metres ahead at its speed, is still to
the LiDAR. On the audit's corridor (60 m, pilasters every 7 m on both walls, 16 rings), with 0, 2, 4 and 8 people
walking 1.5-4.5 m ahead, the pose ends 0.76, 0.75, 7.57 and 35.4 m short, and the registration stays `Good`: along the
corridor the scans' points facing the motion are the group's more than the pilasters'. With the wheels as the LiDAR's
prior, exact in the simulation, 8 people still give 34.4 m: the odometry's veto (`odom_veto_m` 0.10 m plus
`odom_veto_ratio` 0.2) holds only a `Degraded` registration, and a scan's 0.1 m step at 1 m/s is under it.

Tried, the pose's error at the end of the 60 m (m):

| change | 0 people | 8 people | why not |
|---|---|---|---|
| none | 0.76 | 35.4 | |
| robust kernel (Cauchy, c = 1 m) in the GICP | 0.29 | 0.77 | a 3 rad/s turn went from 1 to 52 deg off; the featureless corridor (re-audit C1) 42.8 to 60 m short. c = 0.3: 8 people froze the pose (60 m); c = 3: 9.7 |
| plain, then robust; or c graduated from 3 to 1 | | 9.5; 7.6 | turns kept, the group not |
| keyframes carved by the rays through them | | 35.4 | the group is never seen through |
| a keyframe's points kept only if the one before saw them | | 33-57 | the group walks with the keyframes |
| an acceleration bound of 3 m/s^2 on `Good` | | | the deskew of a normal drive worsened, 0.54 to 0.95-3.27 m |
| with wheels: the veto on `Good` too | | 18.9 | |
| with wheels: the veto over a 1 s window (+ robust kernel) | | 5.7 (3.4) | a steady lag under the threshold goes through |
| ... + a keyframe confirmed by the one before, + 1 deg | 0.48 | 2.06 | the same |
| with wheels: scan points over 0.3 m from the map at the wheels' prediction dropped, and a direction with under 60 facing points carried by the wheels | 0.21 | 0.16 | on the Summit XL's RR a fifth, false floor (a +1.54 m ramp): new structure and ramps are dropped as the group is |
| with wheels: under 60 facing points carried by the wheels, alone | | 0.50 | `PillarsInViewCorrectWheelsThatReadLong` 0.44 m (bound 0.3): pillars in view no longer correct wheels 5 % long. 40 points: 1.9 m; 50: 1.0 m and 0.34 m |
| with wheels: facing points counted at the wheels' prediction, 0.1 m | | 0.70 | on the Summit XL's RR a fifth floor; E2 188 to 165 loops, E4 167 to 149 |
| without wheels, the gyroscope only | | 35.4 | a group walking with the robot cannot be told from a corridor the robot stands in |

Each change that let the wheels hold the group's direction also took from the LiDAR what it must correct the wheels
with, or the new surfaces it must map. Without the wheels nothing in the scans tells the two apart.

**Decision.** A known limitation (user's decision, 2026-12-22), documented in `docs/user/troubleshooting.md`. With the
wheels as the LiDAR's prior (`external_odometry.prior: true`) it is said: when the LiDAR's motion on the floor's
plane, over each second, leaves the wheels' by more than the veto allows (`odom_veto_m` + `odom_veto_ratio` x the
wheels' distance) for 5 s on end, a warning names both and counts it, once until they agree again;
`SlamSystem::odometry_disagreements()` gives the count. The motion is not changed.

The 5 s are what tell it from a moment's disagreement. On the Summit XL's E1-E4 and RR the LiDAR left the wheels so,
second by second, 3-39 times a run (by up to 2.9 m, the most in the lifts: the wheels still, the LiDAR held by the
cabin's doors), never for more than 2.8 s on end; the group of 8 people, for 11 s on end.

**Consequences.** With 8 people and exact wheels it is said at the 54th second, when the group's drag builds; the pose
still ends 13.3 m short. On the Summit XL's E1-E4 and RR nothing is said and the maps are the same as without the
check (189, 187, 176, 167 and 105 loops). Wheels stuck for 2 s, or reading 10 % long, are not said. What would close
it: the registration and the wheels fused by the information each has along the motion, or the group's points told
from the map's by their motion over several scans.

**Tests.** `LidarDegeneracy.AGroupWalkingWithTheRobotIsSaidByTheWheels` (8 people with exact wheels: said),
`LidarDegeneracy.WheelsTheLidarLeavesForAMomentAreNotSaid` (an empty corridor with wheels 10 % long, or exact wheels
stuck for 2 s: not).

## ADR-0191 · A map is placed on the Earth by its GNSS fixes, which do not move it

MOLA places its maps on the Earth from a GNSS receiver; StrataSLAM had no way to, and a map shared with other tools
(a fleet manager, a planner on aerial imagery) needs it. The Summit XL's bags carry `/gps/fix` (sensor_msgs/NavSatFix,
1 Hz) where it drives out of the building and back. Its receiver claimed 22 m for fixes that the map put within 1-2 m,
and those fixes' errors last: one fix's residual is 0.92-0.97 of the one a second before.

**Decision.** `sensors.gnss` (`enabled`, `topic`, `time_offset`; off by default) takes the receiver's fixes. They do
not enter the graph: a floor's shape stays the odometry's and the loops', and indoors, where most of a multi-floor map
is, there are none. When the map is saved:
- Each fix is placed on the trajectory of the floor the robot was on, interpolated between its two keyframes or
  revisits of one session around the fix's stamp (at most 10 s apart, or within 0.5 s of one at the ends), its
  antenna's place on the robot from TF (base <- the fix's `frame_id`, looked up once). A fix in a longer gap, before
  the first keyframe or without a position (status -1, not finite) is not placed.
- The map frame's heading about gravity and its origin's east, north and up are fitted to the fixes of the floors
  placed in it: RANSAC on pairs at least 10 m apart (one seed: a run gives one answer), then weighted least squares
  on those within 2 m horizontally and within 4 m of the median height, in the plane tangent at the origin. The
  receiver's covariance only weighs fixes against each other; the covariance of the result is the residuals', widened
  by m over m (1 - rho) / (1 + rho) (at least 3), rho the residuals' correlation from one fix to the next: AR(1)
  errors counted as independent said a sixth of the heading errors seen over 60 simulated runs.
- `georef.yaml` (origin on WGS84, heading, the 4x4 covariance and its sigmas, the UTM zone, easting, northing and
  heading on its grid, fixes received / on the trajectory / used and by kind, the used ones' span, residuals and their
  correlation) and each floor's `gps.csv` (every fix on its trajectory, the antenna in the floor frame, its residual,
  whether it was used) are written with the map. Under 10 fixes that agree, a span under 10 m, or a heading sigma over
  5 deg, `georeferenced: false` and `reason` say why.
- `strataslam fuse` places it again with the floors as it fused them (`fused/georef.yaml`); a run continuing a map
  places the saved fixes with its own; `strataslam doctor` checks the receiver's rate (1 Hz and more), and
  `strataslam_tools.mapio` reads both files.

The geodesy is WGS84 throughout: ECEF, ENU and UTM by the 3rd-order Krüger series (within 2 mm of pyproj), without
the Norway and Svalbard zone exceptions.

Summit XL, its four bags out of the building (the receiver's fixes, the map with the LiDAR and the IMU):

| bag | fixes received / placed / used | span | heading (sigma) | UTM heading | residual median / RMS / max | vertical RMS | rho |
|---|---|---|---|---|---|---|---|
| gps_inout_1 | 464 / 452 / 210 | 75 m | 91.75 (0.56) deg | 91.22 deg | 0.30 / 0.71 / 1.81 m | 1.40 m | 0.97 |
| gps_inout_2 | 478 / 473 / 207 | 72 m | 1.33 (0.41) deg | 0.80 deg | 0.28 / 0.60 / 1.86 m | 1.24 m | 0.95 |
| bridge_1 | 220 / 189 / 140 | 103 m | 18.75 (0.42) deg | 18.21 deg | 0.79 / 0.97 / 1.97 m | 1.17 m | 0.96 |
| canyon | 252 / 245 / 108 | 70 m | 6.79 (0.87) deg | 6.26 deg | 1.09 / 1.16 / 2.00 m | 1.09 m | 0.92 |

The UTM easting, northing and grid heading are pyproj's to the millimetre and the hundredth of a degree. An independent
fit of the same maps' fixes (Python, its own outlier rule) put the grid heading 0.1-0.4 deg away,
within one sigma; without the widening the sigmas were 0.06-0.18 deg, a fifth to an eighth of these.

**Consequences.** The fixes do not correct the map's drift outdoors (they do since ADR-0230), and a
floor is not georeferenced on its own: one not placed in the map frame keeps its fixes in `gps.csv` but is not used.
The heading is about gravity only, the floors being level. The tangent plane is within a centimetre of the ellipsoid a
kilometre from the origin; a map larger than a few kilometres should be read through `gps.csv` or the UTM grid.

**Tests.** `Geodesy.EarthCentredAndUtmCoordinatesAreProjs`, `Geodesy.EastNorthUpIsTheTangentPlane`,
`Georeference.AMapIsPlacedOnTheEarthByItsFixes` (three floors, one not placed, one fix in six 5-20 m off: none of
those used, the heading within 0.3 deg), `Georeference.TheSigmaSaidAllowsForErrorsThatLast` (the heading's RMS error
over its sigma 0.5-2 with errors that last and that do not),
`Georeference.FixesThatCannotPlaceTheMapSayWhy`, `Georeference.GeorefAndGpsFilesReadBackAsWritten`,
`Georeference.ARunWithAReceiverIsSavedOnTheEarth`, `Georeference.TheFusionPlacesTheMapOnTheEarthWithItsFloors`,
`Rules.AGnssReceiverNeedsATopic`, `test_gnss.py` (a simulated run with a receiver 0.8 m above the base: the heading
within 1.5 deg), `test_a_gnss_receiver_is_listened_to_and_its_rate_checked`, `test_the_gnss_files_are_read_and_checked`.

## ADR-0192 · A run localizes on a saved map it does not change

A run could continue a saved map (ADR-0146) but not only use it: each run saved a map of both, added the route
driven again where ADR-0135 anchors only on the run's own keyframes, and opened a floor of its own when it was not
relocalized. A robot that only needs its place on a map made before (the localization mode of other SLAM systems)
had none, and on a loaded map the node published the first floor the run stood on as `map`.

**Decision.** `output.localization_only: true`, with `output.load_map` (refused without it):
`SlamSystem::load_map(map, start_floor, frozen = true)`.
- The map is frozen: nothing is saved (`~/save_map` refuses; the node saves nothing at the end), no floor is opened
  (`~/mark_floor_change` to a new floor refuses) and its floors stay where it placed them (`online_placement` is the
  map's; the live placement takes the map's floor 0 as `map`, `LiveFloorPlacement::set_loaded`).
- The run is placed by relocalization on any floor, or on `output.start_floor`. It keeps trying, its latest keyframes
  only, instead of giving up. Each keyframe's verified places are votes for where they put the robot (a floor and the
  session's placement, within `loop_rival` of each other); it is placed where `frozen_confirmations` (3) keyframes
  voted, twice as many as anywhere else, by the latest one's place; after the place verified on several floors
  together, unless the floor is given, `frozen_alike_confirmations` (5). Nothing moves a frozen map's placement back:
  out of a Summit's elevator one keyframe (its other places torn 20-110 deg apart) placed the robot 2-3 m off, every
  loop after was refused against it for 150 s and the pose ran 14 m off along a corridor; floors alike in an elevator
  hall verify on one floor at a time, and S11's start, five in a row on one floor alone, was placed a storey off.
- A floor change ends with the robot placed again, by a place of the floor reached: the level the odometry measured
  decides the floor (a level the map does not have: not localized until it is back on one), no transition is recorded.
- A scan within 2 m and 45 deg of one of the map's keyframes is anchored on it as on a route driven again (ADR-0135
  over the map, whatever its keyframe's session and age): off the map's routes the run adds keyframes, held in memory.
- `FloorStatus::localized` and `FloorState.localized`: placed and not between floors. The node publishes nothing in
  `map` before the first placement, and says at the end when it was placed, how much of the run it was localized and
  how many keyframes it added.

Summit bags on maps of other recordings of the same buildings (0.10.0 maps; maps made again by this code gave the
same), each through 2-4 elevator rides, all relocalized on the right floor after each:

| run on map | placed after | localized | added / map keyframes | to the map's route, p95 (max) |
|---|---|---|---|---|
| E3b on E3b (the bag that made the map) | 10.6 s | 94.6 % | 322 / 2756 | at the map's keyframe stamps: RMS 0.045 m, p95 0.020 m (0.59 m) |
| E3 on E3b | 16.9 s | 95.9 % | 1126 / 2756 | 0.32 m (0.93 m) floor 0; 1.14 m (6.5 m, a side of a loop the map lacks) floor 1 |
| E4 on E4b | 5.1 s | 96.3 % | 1125 / 3157 | 0.23-0.40 m (1.08 m) |
| E2 on E1 | 34.8 s | 95.6 % | 828 / 2500 | 0.19-0.41 m (0.54 m) |

One keyframe placing it, E3 on E3b's floor 0 was 11 m off at p95 (14 m). E3b on E3b's 0.59 m is the arrival on floor 1,
placed 0.5 m off by the hall's places and drawn back within 20 s. The same runs continuing the map (ADR-0146) were
never placed on it (E3: floors 0 and 1 verify together, new floors 2 and 3). Simulated: S02 localized 0.9 s after its
start, 0.013 m RMS, 14 keyframes added to 284; S11 from floor 1 through the elevator 0.23 m RMS (the map's own 0.17 m);
S11 from nowhere placed after 100 s, 0.14 m RMS, on the right floor.

**Consequences.** Placing takes at least three keyframes, five where floors are alike, and in a building alike all
through it waits for the floor to be given. The run's keyframes off the map's routes stay in memory for the run. A
map written by 0.10.0 or before does not say which keyframes an elevator cabin took (ADR-0179): they are places to
it. The camera's places are not used (ADR-0146): a camera-only map does not localize.

**Tests.** `MapLoad.AFrozenMapIsNotAddedToAndTakesTheFloorGiven`, `MapLoad.AFrozenMapPlacesTheRobotWhereKeyframesAgree`,
`MapLoad.TheProfileAsksForLocalizationOnly`, `Scenario.ARunLocalizesOnAFrozenMap`,
`Scenario.AFrozenMapIsLocalizedOnAcrossARide`, `Scenario.AFrozenMapOfFloorsAlikeIsPlacedWhereMostKeyframesAgree`,
`test_continue_map.py::test_a_run_only_localizes_on_a_frozen_map`.

## ADR-0193 · A map says what it knows of each point, transition and keyframe, and has its grids

A map kept where its points are, the keyframes and the transitions between floors, but not what a map manager or a
planner needs beside them: which floor and keyframe a point of the building is of, how often and from how far it was
seen, the LiDAR's intensity (dropped at the driver's message), where on each floor's plan an elevator or a stairway
is, where the odometry was unsure, and an occupancy grid, which only `strataslam export --format grid` made, in
Python, 2.5 min for a building of 2700 keyframes.

**Decision.** Written by the map, each optional for a reader (maps before 1.0.0 have none):
- PCD fields by name (`PointCloud` gains `intensity`, `floor`, `keyframe`, `seen`, `range`): the keyframe clouds carry
  the LiDAR's `intensity` (any integer or float `intensity` field of a PointCloud2, a LaserScan's intensities; one
  that cannot be read leaves the scan in, without it), averaged where the scan and the floor's voxels merge points;
  `floor_cloud.pcd` adds, per voxel, the keyframe that saw it nearest, how many keyframes saw it and from how far;
  the global clouds add each point's floor. `read_pcd` (C++ and Python) reads any binary PCD by field name and skips
  what it does not know (rgb also as PCL's float).
- `transitions.yaml`: `at_from` and `at_to`, the base at `kf_before` and `kf_after` in their floors' frames, as
  `keyframes.csv` places them at save; `transit`, the keyframes taken on the stairs or the ramp that a floor kept.
- `floor_<k>/unreliable.csv`: the keyframes tracked `degraded` or `lost`, kept across a run that continues the map.
- `floor_<k>/occupancy.pgm` + `.yaml` (`output.grid`, on by default): the grid of `strataslam_tools.grid` ported to
  the core (`floor_grid`, `strataslam_grid`), the same pixels; written by a thread of the node after the map, not by
  an autosave.

Summit E3 (2758 keyframes, the bag that made ADR-0192's map) with it: the run is the same to the keyframe (180 loops,
the same output jumps); every keyframe and voxel has an intensity (1-255); 17 of floor 0's 1822 keyframes and 48 of
floor 1's 934 are degraded; both rides placed on the plans. The map grows from 119 to 174 MB (the floor and global
clouds 26 bytes a point instead of 12). Its grids: 37 s in C++ against 2 min 39 s in Python, identical to the pixel;
up to 4 bytes a cell and layer of 0.1 m while they are made (340 MB for floor 0's 2803 x 1503 cells; refused over
4 GB, a coarser resolution then).

**Consequences.** A voxel's `seen` counts keyframes only when each keyframe's points come in one call (as the floor
cloud is built). The grid's height band and resolution at save are the exporter's defaults (0.05-2.0 m, 0.05 m); for
another robot, `strataslam export --format grid` with its own. Traversability (ADR-0194) builds on these fields.

**Tests.** `Clouds.PcdKeepsWhatTheMapSaysOfEachPoint`, `VoxelAccumulator.EachVoxelKeepsItsNearestKeyframeAndHowManySawIt`,
`InputChecks.NonFinitePointsLeaveWithTheirTimeOffsets`, `MapIo.ATransitionsPlacesOnThePlanAreSavedAndOlderMapsHaveNone`,
`MapIo.TheKeyframesTrackedBadlyAreSaved`, `MapLoad.TheSystemTakesTheSavedFloorsKeyframesAndLevels`,
`Scenario.TheSavedBuildingIsContinuousAcrossTheStairs`, `OccupancyGrid.*`,
`test_malformed_clouds.py::test_the_lidars_intensity_reaches_the_maps_points`,
`test_sim_export.py::test_a_profile_that_fuses_on_save_leaves_the_fused_building_beside_the_map` (the saved grid
against the Python exporter's), `test_cli_tools.py::test_a_pcd_with_what_the_map_says_of_each_point_reads`.

## ADR-0194 · Traversability: what the ground is like, for any robot, and a robot's costmap

A map had an occupancy grid (ADR-0193), the obstacles in a band of heights; not whether the ground between them can
be driven: a kerb, a stair's edge, a ramp, a rough patch, a table a robot passes under or not, an opening down to the
level below. What a robot can drive depends on the robot, so the map cannot say it once; what the ground is like does
not.

**Decision.** `strataslam traversability <map>` (`strataslam_tools.traversability`, Python with numpy and SciPy;
nothing in the core, no dependency on nav2 nor on a costmap library: it writes files) measures, on cells of 0.1 m of
each floor's frame, from its `floor_cloud.pcd`, keyframes, route and occupancy grid:
- `ground_height`: the 20th percentile of the cell's points within 0.3 m of where the ground should be (under the
  nearest pose of the route, as far below its base as the ground is under the keyframes): a low quantile, neither the
  lowest point (a stray) nor the median (a box on the ground); at least three points.
- `step`, the largest jump to a neighbour of the ground's 3 x 3 median (the passes over a floor disagree by a few cm);
  `slope` and `roughness`, the plane fitted to the ground of 0.5 x 0.5 m about the cell (by box-filtered sums: a floor
  of a million cells in a second) and the spread about it.
- `clearance`: from the ground (or where it should be) to the lowest point more than 0.3 m above it, not counting
  what the occupancy grid saw through more often than it hit (a person who walked along, a door opened since).
- `no_ground`: openings seen down into. The cells where the rays to the points well below the ground crossed its
  height, with no ground there, two rays at least; never within 0.3 m of the route (the robot stood there). Not the
  cells the points are in: through an opening a LiDAR sees the level below under the floor around it. The ray
  starts at the keyframe that saw the point nearest (`keyframe`, ADR-0193), as high above its base as the point's
  `range` says.
- `driven` (how far from the route), `transient` (the share of a cell's observations that saw through it),
  `observed_free` (the grid's free cells).
Each a float32 TIFF (GDAL, OpenCV, PIL read it) with `layers.yaml` (origin, resolution, units) in
`<map>/traversability/floor_<k>/`. From them and a robot's limits (`--max-step`, `--max-slope`, `--max-roughness`,
`--height`, `--allow-no-ground`), `costmap.pgm` + `.yaml` for nav2's map_server: lethal where a limit is passed, free
where the ground was seen or the rays crossed the cell, unknown elsewhere; `--reuse` makes another robot's costmap
from the layers already written. `traversability/transitions.yaml`: each stairs or ramp with its `transit`
keyframes, its rise, its run (the way's length in plan on both floors) and its mean and steepest (over 1 m) slope.
A map saved again in the directory removes `traversability/`, as it does `fused/`.

Summit E3: the hall of each floor has a round well about 3.5 m across, one above the other, which the robot went
around; floor 0's points below the floor (down to 4 m, a level's height) lie all over the hall, under the floor
around the well. Marking the cells the points were in made 4400 cells of the hall `no_ground`; where their rays
crossed the floor, the well comes out whole, on both floors, and 1800 and 1600 cells in all (the wells, another
opening on floor 1, speckles off the route), none on the route. On the route 136 of 13538 and 99 of 9233 cells are
lethal with the default limits (rough or sloped patches where the passes disagree, 1 %). S15: the
stairwell down from floors 1-3; the stairs' steepest slope 34-38 deg. S17: the ramp's 3.04 deg against its 2.9.
Both floors of E3 in 2 s and 680 MB.

**Rejected.** A ray that crossed the floor's height on ground was bounced (a polished floor, whose mirror image
of the hall is points below it) or went through glass; but the crossing cell has no ground often too (far from the
LiDAR a floor gives few points), so the test is only whether there is ground there. Points seen by more than one
keyframe, the mirror image's counterpart above the floor, the size of the patch: none told E3's speckles from S15's
stairwell. Each stair's riser from the keyframes' clouds: 150-500 points a flight in S15, the steps' heights did not
come out (0.03-0.14 m against 0.175 m); `step` along the stairs is as close as the clouds allow.

**Consequences.** SciPy is a dependency of the tools (`python3-scipy`; AUD-015 had removed it unused). The layers
and the costmap are of a floor's frame, as its occupancy grid; a fused building's costmap is not made. The mean slope of
a transition counts the landings and the walk onto it: the steepest is the stair's or ramp's own.

**Tests.** `test_traversability.py` (the ground, steps, slopes, clearance, an opening against a polished floor, a map
without the per-point fields, the costmap of two robots, the occupancy grid's free and transient cells, the TIFFs,
a ramp's profile, the command), `MapIo.ASavedMapReplacesTheOneInItsDirectoryWhole`.

## ADR-0195 · More LiDARs join the primary's sweeps, each point at its own time, and lead while it is silent

A profile had one LiDAR. A robot with two (front and back, or horizontal and vertical as NTU VIRAL's drone) had to
merge them into one topic before the node, as NTU's bags were converted: each horizontal cloud paired with the
vertical one nearest in stamp, so the vertical's points were tied to a sweep 0-60 ms off, and a pairing that went
wrong lost half the clouds without a word (the first conversion of eee_01 kept 1830 of 3987, ADR-0188). And when the
one LiDAR stopped the run had no scans.

**Decision.** `sensors.lidar.extra_topics`: a list of 3D LiDARs (sensor_msgs/PointCloud2), each placed on the primary
(`lidar.topic`) by the TF of its clouds' `frame_id`, looked up once per frame. `LidarMerger` (core):
- Each extra point keeps its own time, from its sweep's per-point times (or its stamp). A scan takes the extras'
  points up to the end of the primary's sweep and starts at the earliest point it holds; what came later waits for
  the next scan, so a point is in one scan only, and none is before the scan before it (dropped and counted).
- A primary's sweep waits until every extra speaking (one within the last second) has reached its end, at most until
  the primary's next sweep. An extra's own range limits apply from its own origin, before it is moved onto the
  primary's frame (the robot's body is near it, not near the primary). They share the primary's `time_offset`.
- The primary silent for three of its periods (at least 0.3 s): the first extra speaking leads, each of its sweeps a
  scan with the others' points. The primary's next sweep leads again; one the extras have led past is dropped. The
  node says when the primary stops and when it is back, and the extras' messages go in order with the primary's
  (after the scans the gyroscope holds, ADR-0188, and with the frames that wait for the wheel odometry, ADR-0071), so
  that a sweep waiting there is not taken as silence.
- The primary must speak once for the pipeline to start: the others are placed on its frame. `strataslam doctor`
  listens to the extras and checks their mountings; `/diagnostics` counts them as `extra lidar <topic>`, each on its own (ADR-0212).

NTU VIRAL, the six flights with the IMU, `/ntu/lidar_horz` with `extra_topics: [/ntu/lidar_vert]` against the bag's
`/ntu/lidar_merged` (re-merged by nearest stamp, ADR-0188), the same code, ATE RMSE (max):

| flight | merged in the bag | horizontal + vertical as an extra |
|---|---|---|
| eee_01 | 0.043 m (0.092) | 0.040 m (0.090) |
| eee_03 | 0.035 m (0.148) | 0.026 m (0.054) |
| sbs_01 | 0.036 m (0.076) | 0.034 m (0.273) |
| nya_02 | 0.033 m (0.089) | 0.026 m (0.059) |
| rtp_01 | 0.057 m (0.188) | 0.048 m (0.135) |
| spms_01 | 0.104 m (0.638) | 0.081 m (0.335) |

eee_03 with the horizontal LiDAR cut from 60 to 80 s of the bag (200 sweeps): with the vertical as an extra the
vertical leads for those 20 s and the flight ends at 0.041 m (0.233); without it, 2.326 m (4.684).

**Consequences.** A scan is as long as the primary's sweep plus what an extra started before it (the gyroscope's
deskew covers up to 0.5 s). Extra points older than half a second before a scan's end are dropped, and an extra's
points wait two seconds at most. A 2D scanner has no extras. Several cameras are not in this decision (1.1.0).

**Tests.** `LidarMerger.*` (a primary alone, an extra's sweep at its own times, an extra lagging or quiet, the
extras leading and the primary back, old and untimed sweeps, a primary sweep overtaken), `Rules.ExtraLidarsAreOtherThreeDTopics`,
`test_extra_lidars.py` (a room split between two LiDARs, one turned and raised, and the primary stopping),
`test_doctor.py::test_extra_lidars_are_listened_to_and_their_mountings_checked`.

## ADR-0196 · A backup IMU stands in for the primary while it is silent, frozen or saturated

A profile had one IMU. When it stopped, the run went on without gravity, without the gyroscope's deskew (ADR-0188)
and without elevator rides: a ride with the IMU silent was seen by nothing on a robot whose odometry does not measure
it. Many robots carry a second IMU, in the camera or the LiDAR, that nobody read.

**Decision.** `sensors.imu.backup_topic`: another sensor_msgs/Imu, placed on the primary (`imu.topic`) by the TF of
its messages' `frame_id`. `ImuFailover` (core), before the pipeline, which goes on seeing one IMU:
- The backup leads while the primary is silent (no sample for five of its periods, at least 20 ms), frozen or
  saturated (the same rules as the pipeline's), if the backup itself speaks. The primary leads again after a second
  healthy. Without a backup speaking, the primary's samples go whatever they are, as before.
- Its samples go as the primary would have read them: turned into its axes, with the centripetal acceleration of the
  lever arm between them, less the offsets learned while both were healthy. The mounting, scale and biases the
  pipeline learns of the primary therefore hold for them. The lever arm's tangential term (the angular acceleration's)
  is left out: it averages out, and differentiating the rate adds its noise.
- The offsets come from both streams' means over half-second windows, each window weighted by the inverse of its
  variance, over the last five minutes. A robot standing says a hundred times more of them than one shaken by its
  wheels; an average of the last ten seconds took in 0.14 m/s^2 of the wheels' noise, and a ride integrates it twice.
- The rotation between them is the TF's unless their readings show another: the one that best takes the backup's
  pushes and turns (biases apart) and its gravity to the primary's, used when it is over 10 deg from the TF's and the
  TF's leaves 1.25 times more unexplained. The pipeline learns the primary's mounting when its TF is wrong; turned by
  that wrong TF, the backup's samples would not be in the axes it learned.
- A primary not heard yet is not silent: the pipeline starts from it, and the failover starts from its last two
  samples. The first runs on the Summit had the backup, heard first, lead for the first second.
- The node says who leads, why and with which offsets; `strataslam doctor` listens to the backup and checks its
  mounting; `/diagnostics` counts it as `imu backup`.

- A backup under 50 Hz aliases the wheels' shaking: the node warns that a ride it measures alone may be missed or
  mismeasured. The odometry restarted out of a ride is levelled by the IMU at rest from 8 samples in the last second (20
  before, which an IMU at 9 Hz never gave).

NUFR-M3F's ISEC (1540 s, six elevator rides over five floors, one ring in four of the Ouster's 128), the VN-100 (200 Hz)
silent for 38-55 s over each ride, the Ouster's own IMU (100 Hz) as the backup; no reference, scored by the route:

| run | rides measured | false floor changes | floors (5) | rides' sum (0) |
|---|---|---|---|---|
| the VN-100 whole | 6 of 6 | 0 | 5, each its own | +0.00 m |
| silent over the rides, no backup | 0 of 6 | 2 | 4 | - |
| silent over the rides, the backup | 6 of 6 | 0 | 5, each its own | -0.18 m |

The backup's rides differ from the VN-100's by 0.01-0.57 m (the largest, 13.66 m against 13.09).

A Summit XL's E4 (2026-12-01), its IMU silent over the three rides, its camera's IMU recorded at 8.7 Hz as the backup,
is the case under 50 Hz: the first two rides 3.42 and 3.47 m (3.53 and 3.58 by the primary), the third -25.6 m (-7.3), a
bump 18 s before it taken for its push, and two false ramps. Without the backup, no ride is seen. The primary's TF is
168-172 deg off the camera's IMU by their readings at the three takeovers. With the primary whole, the backup changes
nothing (the same map).

**Consequences.** The backup shares the primary's `time_offset` and `noise`: while it leads the run is as good as the
backup is. Two IMUs are not fused: with both healthy the backup only has its offsets learned. The primary must speak
once.

**Tests.** `ImuFailover.*` (the offsets learned, a silent primary replaced as it would have read, frozen and saturated,
no backup speaking, the backup heard first, a TF half a turn off, a right TF kept, the offsets of a shaken robot),
`Rules.ABackupImuIsAnotherTopic`, `test_imu_backup.py` (the primary silent for two seconds: one takeover, one return,
tracking throughout), `Gravity.ASlowImuAtRestGivesTheUpDirectionToo`,
`test_doctor.py::test_a_backup_imu_is_listened_to_and_its_mounting_checked`.

## ADR-0197 · The odometry carries its covariance, and /diagnostics the state of each sensor and of the SLAM

`/strataslam/odometry` had a covariance of zeros: a filter that fuses it took it for exact, also in a corridor whose
axis no scan observes (audit MAT-08, re-audit MAT-06). `/diagnostics` (ADR-0123) counted the messages of each input
and nothing else: a sensor that stopped stayed OK for ever, what the core refused (a frozen IMU, ADR-0186) was
nowhere, against what ADR-0100 says (CIERRE-01), and neither a lost tracking nor a floor of doubtful height was said
outside the log and `floor_state`.

**Decision.**
- *Covariance.* `OdometryUncertainty` (core) keeps the covariance of the odometry's pose in its own frame since it
  started, with the noise the floor's graph gives the same motion: `odom_sigma_*` per keyframe step, ten times that
  when Degraded, along the unobserved directions only when the scans say which (ADR-0103, the same function in both).
  The heading's error carries over the distance driven. It counts the distance, not the scans, so a robot standing for
  an hour adds nothing. Along a direction no scan observes and the prediction carries, time adds as much as walking
  pace would. Lost, or out of a restart, it grows by `bridge_speed` and `bridge_turn_rate`, as the link between two
  sessions does; a ride adds a tenth of the height it gave. Gravity holds roll and pitch at the frontend's bound (on
  a ground robot whose IMU's heading is not learned yet, that and twice the tilt it reads), and `mode: planar` the
  height.
- It is not reset by a loop closure. The closure moves `floor_<k> -> odom`, not the odometry (REP-105): a filter that
  wants the odometry's motion takes the velocity, whose covariance does not grow.
- The twist is filled too, in the base's frame: the mean velocity of the last three frames, or zero with a sigma of
  1000 when there is none (lost, just restarted).
- */diagnostics.* Per input: ERROR when it is silent for 2 s (or five of its periods, if longer) or never spoke, WARN
  when the core refused samples of it in the last second or messages were lost, with the refusals by reason. A sensor
  that stops, and one that is back, are said in the log. Points that are not finite are counted and no warning: many
  drivers send them in every scan.
- One status more, `slam`: ERROR when the tracking is lost; WARN when most frames of the last second were Degraded, the
  robot waits to be relocalized, the floor's height was not measured (ADR-0174) or nothing places it (ADR-0168), or the
  graph refused a keyframe. Its values have the odometry's sigmas and the counts of keyframes, loops, ambiguous loops
  refused, restarts and disagreements with the wheels.

**Consequences.** The covariance is the noise model's, not a measurement: it is as good as `odom_sigma_*` are for the
sensor. A wrong registration taken for Good is not in it. Offline (`bag:=`) there is no `/diagnostics`, as before.

**Tests.** `OdometryUncertainty.*` (against the same steps drawn at random, scans of 1 and 25 cm, an hour standing,
Degraded and unobserved, a loss, a ride, what gravity and a plane hold, the pipeline along a featureless corridor), and
`test_diagnostics.py`: along that corridor the `slam` status leaves OK and the published sigma grows, every published
covariance is positive definite, a frozen IMU is a warning with its reason, a stopped one and a barometer that never
speaks are errors.

## ADR-0198 · Each frame takes the IMU's samples up to its own stamp, and waits for them

A Summit XL's E4 (2026-12-01), its three rides right from the bag, lost the third when the same bag was played to the
live node: 7.3 m down, closed as no floor change, and the ground floor was mapped again on floor 2. One live run of
seven lost it, and another measured it as -7.9 m.

The floor manager is stepped once a frame with the mean vertical acceleration of the IMU's samples *that had come*
since the last one. From a bag that is the samples up to the frame. Live, the IMU comes in a thread of its own (ADR-0123)
and the frames may wait for the wheels (ADR-0071): with the machine busy, a second of samples came before the ten scans
they were taken with; the first scan took their mean and the others had none. In the bad ride the manager had 473
samples of 600 and read a brake of 0.50 m/s for 0.77.

**Decision.**
- *Core.* A frame takes the samples up to its stamp; the later ones wait for the next frame. An IMU whose clock runs over
  2 s ahead of the frames' is taken as it comes, as before.
- *Node.* A frame waits until the IMU has reached its stamp, 0.5 s at most and not once the IMU has been quiet for a
  second, as it does for the wheels.

**Consequences.** The odometry is published when the first IMU sample after the frame has come: 5-10 ms more with an IMU
at 100-200 Hz, 0.1 s with one at 9 Hz. From a bag, the samples recorded between a frame's stamp and its message now go
to the next frame, so that a ride can be seen a scan later: until then the pose stays on the floor left.

The same E4, the rides by the IMU, from the bag and played to four live nodes at once (at twice the speed but one):

| run | ride 1 (up) | ride 2 (up) | ride 3 (down) |
|---|---|---|---|
| from the bag, before | 3.535 | 3.576 | -7.342 |
| live, before (7 runs) | 3.49 to 3.57 | 3.54 to 4.01 | lost, -7.91, and five -7.19 to -7.42 |
| from the bag | 3.564 | 3.610 | -7.289 |
| live (3 runs at 2×, 1 at 1×) | 3.564 | 3.609 to 3.610 | -7.288 to -7.289 |

The map from the bag scores as before (heights 0.37 m RMSE at the marks for 0.39, revisits 0.45 m for 0.49; a run's
spread is of that size).

**Tests.** `ElevatorRide.ARideIsMeasuredTheSameWithTheImuAheadOfTheScans` (with the IMU a second ahead the ride was lost),
`test_diagnostics.py::test_a_scan_waits_for_the_imu_to_cover_it`.

## ADR-0199 · Overloaded, the node keeps its pose on time and says so

Live, up to 100 scans waited to be processed and the oldest was dropped beyond them. On a machine too slow for its
sensors that queue stays full: the SLAM works on what came ten seconds ago for as long as the overload lasts. With the
node held to 8 % of a core on a Summit XL's recording, its pose came 10 s late (16 s at worst), 64 % of the scans were
lost with gaps of 3 s, and only a line in the log said so (re-audit PERF-01).

**Decision.**

- *An overload* starts when a frame (scan or image) arrives and the oldest one waiting has waited 0.5 s. A shorter pause
  (a loop closure, a save) loses nothing, as before. It is over when, in 5 s, no more than one frame in twenty had to be
  dropped. When it comes back within a minute, the next one lasts twice as long, up to a minute: what it sheds does not
  fit, and is tried less and less.
- *Meanwhile the frames waiting are thinned,* every other one at each arrival, down to the newest of each sensor. Dropped
  in a row they would leave the tracking a gap as long as the wait. The IMU, the barometer and the wheels are never
  dropped.
- *And the SLAM sheds what the pose can wait for* (`SlamSystem::set_load_shedding`): the loop search, with its search for
  a rival, and the registration of revisits (a keyframe is added instead) are done only while one is foreseen to hold the
  poses for less than 0.25 s, and for a quarter of the time at most. A search's length is foreseen from the time the
  tracking takes now and how many times longer the last searches took. The tracking, the floor changes, a relocalization
  and the anchors on a frozen map go on. A loop missed is found by the next keyframes.
- */diagnostics* has it: the `slam` status warns while it lasts, with the keyframes that had no loop search, the pose's
  delay since its frame came, and the time per frame, tracking and verifying (mean and maximum of the last second).

Offline (`bag:=`) nothing is dropped nor shed, whatever the machine.

A Summit XL's E1 (2026-11-30), the pose's delay as a listener sees it:

| run | delay, median | p99 | scans dropped | loops |
|---|---|---|---|---|
| 8 % of a core, 300 s, before | 10.1 s | 14.8 s | 64 % | 10 |
| 8 % of a core, 300 s | 0.28 s | 0.69 s | 51 % | 1 |
| played at 16 times its speed | 0.01 s | 0.29 s | 52 % | 64 |

At 8 % of a core one scan's tracking alone takes 0.2 s, up to 0.4 s: that machine is too slow for this LiDAR, and the
delay is what one scan waiting and one being tracked take. The first version searched no loop at all while overloaded:
none in the whole recording at 16 times its speed, where there is time for some.

**Tests.** `test_load_policy.cpp` (a simulated queue: no drop on a machine with time, the delay bounded on one without, the
end of an overload, one that comes back), `FloorRevisit.AnOverloadedCallerShedsTheLoopSearch`,
`test_diagnostics.py::test_an_overloaded_node_keeps_its_pose_on_time_and_says_so` (a node stopped 95 of every 100 ms).

## ADR-0200 · A graph update takes the poses it changed

After every keyframe the floor's graph asked iSAM2 for its whole estimate and checked every pose of it: 0.2 ms at 1000
keyframes, 6.2 ms at 20000 on one floor (re-audit PERF-03). iSAM2 itself changes a few.

**Decision.** `FloorGraph::commit` keeps iSAM2's correction of each pose. After an update, the poses whose correction is
another, or whose linearization point moved, are taken; the rest are the same to the last bit. An update refused is undone
as before, and after a rebuild of the solver all of them are taken once.

A keyframe takes 1.2 ms at 20000 on one floor. A Summit XL's E4 gives the same map byte for byte.

**Tests.** `FloorGraphBatch.ThePosesKeptAreTheSolversWhateverEachUpdateChanged`: along a chain, with gravity priors, loops
that move most of it, an update refused and a batch optimization.

## ADR-0201 · What a barometer missed in a gap is no pressure step

With the barometer, a Summit XL's E1 read its first ride as 2.43 m, for 3.87 m before ADR-0155 and 3.9 m of storey, and
the ride back down opened a third floor. In the elevator going up at 1 m/s, its ZED's barometer said nothing for 0.85 s,
came back with the reading from before the gap, and 0.12 s later had the 1.36 m it had missed. The gate of ADR-0155 judges
a change by the time since the previous sample: 1.36 m in 0.12 s is no motion, it stayed, and it was taken out of the
height as a step of the air pressure.

**Decision.** After a gap (more than 2.5 of the sensor's periods), and for as long as the gap lasted, a change is also
judged from the last sample before it: a motion that fits in the whole time is one. A step of the pressure in that
moment passes, as one inside the gap already did; later, or larger than any motion makes in that time, it is a step.

The six Summit XL recordings with the barometer, m:

| recording | rides, 0.9.2 | rides |
|---|---|---|
| E1 | +3.88, -3.77 | +3.87, -3.84 (+2.43, -3.84 before this) |
| E2 | +4.32, -3.87 | +4.31, -4.09 |
| E3 | +4.52, -3.84 | +4.64, -3.81 |
| E3b | +3.89, -3.83 | +3.86, -3.75 |
| E4 | +3.89, +3.81, -7.63 | +3.93, +3.95, -7.60 |
| E4b | +3.72, -4.22, +8.15, -7.57 | +3.85, -4.09, +7.91, -7.49 |

**Tests.** `BarometerGate.WhatASensorMissedInAGapIsNoStepOfThePressure` (a gap in a ride, with 0, 1 and 3 old readings
after it: the height of a filter with no gate; a step long after a gap or too large for it is still taken out).

## ADR-0202 · A save during the run is made in a thread of its own

`~/save_map` and the autosave made the map in the executor: every floor optimized in batch and every keyframe's cloud
placed and copied, 0.8 s with 3000 keyframes, the pose late by as much (re-audit PERF-04); `~/save_map` wrote it there
too, and waited for the grids of the save before.

**Decision.** `SlamSystem::snapshot_task` takes what a map is made of and returns the task that makes it. What changes
later is copied: the graphs without their solvers, the transitions, the calibration. What a keyframe on a floor was made
with (its cloud, colours, descriptors) never changes nor goes away while the system lives, and is pointed at. The node
runs the task and writes the map in one thread, one save after the other (`SaveQueue`); `~/save_map` is answered by it
once the map is written. The map of the run's end is made where it was, once the saves before it are done.

Taking it is 2.1 ms with 2700 keyframes of a Summit XL's E4 (0.7 s before, by the re-audit's 0.27 ms each). The map
of a run is the same byte for byte.

**What it leaves.** The map made is a copy: while it is written the node takes about twice its memory, as before (0.4 GB
for 2500 keyframes without images). And the run's map lives in memory, some 50 KB a keyframe, 0.5 GB an hour of new
ground.

**Tests.** `FloorRevisit.ASaveMadeInAnotherThreadIsTheMapAsItStood` (the run walks on while the task runs),
`test_save_queue.cpp`; `test_autosave.py` and `test_live_input.py` save during a live run.

## ADR-0203 · The profile takes the LiDAR's own settings, and not the registration's

A comparison on NTU VIRAL's flights asked why the LiDAR's cells, neighbours and local map could not be set in the
profile. They were tried there, each away from its default (ATE, m, LiDAR alone):

| | default | 0.2 m cells | 20 neighbours | 80 m map |
|---|---|---|---|---|
| eee_01 | .095 | .106 | .093 | .094 |
| nya_02 | .126 | .130 | .128 | .126 |
| rtp_01 | .183 | 6.83 | .186 | .183 |

**Decision.** What the sensor or its mounting decides is in the profile: its range, clock, deskewing, the bound to the
IMU's gravity (`max_tilt_deg`), the other LiDARs, and now `sensors.lidar.keyframe_voxel`, the cell each keyframe's cloud
is kept at. That one is the density of the map, a choice of who uses it, and was fixed at 0.3 m (0.05 m with a planar
scanner, still the `auto`). The registration's cell, neighbours and local map stay internal: none of them improved a
flight that tracks, and thresholds counted in points (what a scan observes, ADR-0103 and ADR-0131) go with its cell. A
key added to the profile later breaks no profile.

A Summit XL's E1 at two cells, one thread:

| | rides, m | loops | global cloud | a scan (99 % under) | memory at its peak |
|---|---|---|---|---|---|
| `auto` (0.3 m) | +3.87, -3.84 | 188 | 73 MB | 10.4 ms (100 ms) | 1.1 GB |
| 0.1 m | +3.87, -3.84 | 178 | 129 MB | 12.0 ms (119 ms) | 2.2 GB |

With `auto` the map is the same byte for byte as before.

**Tests.** `Rules.TheLidarKeyframesCellIsAutoOrGiven`, `LidarFrontend.TheKeyframesKeepTheirCloudsAtTheProfilesCell`.

## ADR-0204 · A session no relocalization placed is placed by its loops only where they agree

ADR-0177 leaves a session whose place verifies at two places of its floor where it was lost, linked to its last keyframe
by a weak factor (its sigma is what the body could have gone while blind). Driving on from there showed what came next:
in the two rooms built alike, 22 m apart, the first loop closure after it, two keyframes later, put the session in the
other room, and every right loop was refused against that until the end of the run. The link is weak enough to allow
either room, and the place recognition leaves out the 20 latest places, the room the session was lost in among them:
only its twin was offered.

**Decision.** A session kept on its floor without a place found for it is unplaced until a loop with the sessions before
it places it.

- Its loops are searched among every place of the floor, the latest before the loss as well. So is a relocalization on
  the floor kept, which had only the last keyframe before the loss.
- Every loop of a keyframe that verifies and that the graph allows is a vote for where it puts the session, instead of
  the first one being taken. At one place, it places the session as before. Once two places fit (or a relocalization
  found so), the session is placed where three keyframes voted, twice as many as at any other place, as on a frozen map
  (ADR-0192).
- A session placed on one that is not placed itself is not placed either, and the keyframes of a session whose scans
  fit two places are no loop's candidates for the others: they do not say which place it is.

**Consequences.** In the re-audit's rooms, the session is placed where it is once it leaves the room (0.4 m off after
16 m, 22 m before), and until then it stays where it was lost. A keyframe of an unplaced session verifies every
candidate, up to ten registrations.

In the Summit's six runs with elevator rides every session is placed when it starts, and none of this comes in: it is
checked in simulation only.

**Tests.** `LoopAmbiguity.ASessionLostInOneOfTwoRoomsBuiltAlikeIsPlacedInNeither` (the run goes on out of the room),
`ScanContext.DatabaseFindsRevisitAndSkipsRecentEntries` (the places before a restart).

## ADR-0205 · A gyroscope bias is said only if it is there between the turns too

ADR-0156 says a bias that the turns show and the integration does not take off. On CARLA's runs it said 0.014 rad/s of a
gyroscope whose bias is a fifth of that: against the simulator's own ground truth, that gyroscope reads a turn of 90 deg
24 deg over and another 17 deg under, a third of it once the turn is over, and right while the car goes straight or
stands. A least-squares bias spreads those turns' errors over the time around them, and one or two turns make it look
significant.

**Decision.** The bias is also taken as the median of the seconds in which the base turned slower than 0.05 rad/s, once
there are 5 of them: a real bias is in all of them, what a turn leaves in few. It is said, and the mounting not
confirmed over it, only if both are over 0.005 rad/s from what the integration takes off. A body that is never that
still (a hand-held rig) is judged by its turns, as before.

**Consequences.** What the estimate feeds is unchanged: the mounting, and the bias the gravity of a hand-held rig waits
for (ADR-0173). A gyroscope whose scale is wrong is not said by this warning: it is not a bias.

**Tests.** `ImuMount.AnErrorOfTheTurnsAloneIsNotAGyroscopesBias`,
`ImuMount.AGyroscopeBiasLeftInIsSaidAndTheMountingNotConfirmed`.

## ADR-0206 · At an elevator's doors a ground robot stays, or goes, as its wheels say

ADR-0190 warned that the LiDAR odometry left the wheels at elevator doors and did not say why. Parked in front of an
elevator, with the wheels at 0 and the gyroscope still, the pose of the Summit runs moved 0.6 to 1.4 m along the doors
while they slid open: the registration follows what covers most of the view and fits well, so nothing called it
degraded and the wheels' veto (ADR-0103) did not look. The floor the ride led to was placed as much aside.

**Decision.** With `ground_contact` and wheel odometry, the pose the wheels say is judged against the registration's by
how many of the scan's points each lays on the surfaces of the local map (0.1 m from the plane of the nearest point).

- Still for 0.3 s by the wheels and by the gyroscope, the robot keeps its pose. In a confined space (an elevator's cabin
  or its door) and in motion, its translation is the wheels'; the turn stays the registration's.
- The registration is taken all the same if it lays more points, by over 5 % of them and over twice the square root of
  their number (a cabin is seen with a hundred points: a few more are chance): the wheels are stuck, or slip. Further
  than 1 m from the registration, the wheels' pose has to be the one that lays more. So it has from a refusal while
  still on, until the scans have the robot standing for 1 s where they put it, or the wheels turn: stuck wheels must not
  hold a robot that moves.
- Neither holds for a jump, a registration farther off than a body moves in a scan (30 m/s^2 over it, 0.3 m at 10 Hz):
  that is no motion the wheels missed. One scan put E1, crawling at a door, 1.005 m aside on as many points; another
  put E4, refused by one scan's noise two seconds before, 1.24 m aside as the doors opened.
  It is judged so on any scan, not only standing or in a confined space: the third scan out of E1's cabin fell 0.5 m
  aside and up, on 116 points of the map where the wheels' pose lays 278. The step up opened a ramp that was not there,
  whose keyframes look for no loop, and 140 s later the output jumped 4.2 m.
- While the pose is kept, the local map takes the present scan twice a second in place of the one before. With the
  doors closed in it, the first scan in motion slid as far as the ones before had not.

**Consequences.** The Summit's two runs with elevator rides where the operator pressed at marks one above the other,
processed without the barometer, before and after:

| Run | Marks one above the other: apart by (m) | After fusion (m) | Largest jump of the output (m) |
|---|---|---|---|
| E1 | 1.21 -> 0.22 | 0.25 -> 0.17 | 2.89 -> 0.55 |
| E2 | 1.12 -> 0.11 | 1.08 -> 0.18 | 3.99 -> 0.30 |

A robot without wheel odometry, or without `ground_contact`, is as before.

**Tests.** `LidarDegeneracy.AParkedRobotStaysWhileWhatIsAroundItMoves`,
`LidarDegeneracy.AParkedRobotThatIsPushedIsHeldWhereItStands`,
`LidarDegeneracy.InAConfinedSpaceTheWheelsCarryPastWhatMoves`,
`LidarDegeneracy.AScanThatJumpsFartherThanABodyMovesDoesNotOverruleTheWheels`,
`LidarFrontend.WheelsStuckDoNotHoldARobotThatMoves`.

## ADR-0207 · The leans of the odometry's frame and of the IMU are not counted against its heading

The heading of the IMU on a ground robot is learned from the robot's accelerations (ADR-0058), and taken only if the
TF's leaves clearly more of the accelerometer's horizontal force unexplained. The Summit's IMU is mounted half around
from its TF: in four of its runs the wheels alone put it at 175 to 180 deg. Yet in two of them the TF was "confirmed by
the motion", and in a third too once the odometry's frame leaned 1.7 deg off gravity instead of 0.8, by chance of the
first second of driving; that run lost its rides. A lean of a degree leaves in the force, at any heading, more than a
gentle drive does: 5.1 times the motion's energy at the IMU's own heading and 9.0 at the TF's, under twice as much.

**Decision.** Two forces say nothing of the heading: the one a lean of the frame leaves, the same in the frame's axes
whichever way the robot heads, and the one a tilt of the IMU in the base (or its offset) leaves, the same in the base's.
Each window of motion comes with the base's heading, and what the two explain together, each up to a lean of 3 deg, is
taken out of a heading's remainder. Each restart of the odometry (an elevator ride, a loss) levels its frame anew, so
each frame has its own lean. A steeper one is a slope read with the wrong heading, and stays.

The heading itself is the one the accelerations ask for, as before, unless another leaves less than half as much: on a
loop driven one way the leans bend it by tens of degrees. It is then the one they ask for without the leans.

**Consequences.** The six runs of the Summit, with the barometer. The heading by the wheels is the one that best turns
the IMU's horizontal force onto the wheels' acceleration (four of the runs):

| Run | IMU's heading by the wheels (deg) | Before | Now |
|---|---|---|---|
| E1 | -175 | TF "confirmed" | learned, 175.1 deg from the TF |
| E2 | -176 | TF "confirmed" | learned, 169.2 |
| E3 | 180 | learned, 178.8 | learned, 178.1 |
| E3b | -178 | learned, 175.5 | learned, 175.8 |
| E4 | | learned, 163.7 | learned, 167.3 |
| E4b | | learned, or the TF "confirmed" and its rides lost | learned, 168.4 |

**Tests.** `ImuMount.AnImuTurnedHalfAroundIsLearnedUnderALean` (either lean and both, turned over by a ride halfway;
and the TF kept when it is right).

## ADR-0208 · A ride measured through a gap of the IMU leaves its floor's height unknown

> A ride's sigma also grows with its height and with the IMU's noise since ADR-0270.

ADR-0169 left undone what a ride measured by an IMU with gaps is worth: a warning about the IMU, and the floor drawn at
the height read, as if measured. A driver's stall of 0.6 s in the brake reads 2.1 m for a ride of 3.9 m.

**Decision.** A gap over 0.3 s in the samples a ride is integrated from hides up to its length of a cabin's
acceleration (1 m/s^2) if the cabin pushed or braked on either side of it, or if it is a second or longer, which a whole
push fits in. The speed missed is carried to the end, half of it taken back by the zero-velocity update: the height may
be off by up to speed x ride's time / 2, taken as three sigma in the transition's covariance. Over 0.5 m of sigma
(three sigma, 1.5 m: no telling a floor from the next) a new floor it reaches is one of unknown height (ADR-0174), a
warning says so, and the fusion does not take that ride for a measure of it. A gap while the cabin cruises hides
nothing and changes nothing.

**Consequences.** Gaps of 0.4 to 1 s placed over a ride of 3.9 m: every ride read wrong (1.9 to 3.5 m) is marked, and
its error is within the three sigma it declares. The level was still assigned by the height read (ADR-0213
looks at every level the ride may have reached). Not done: with the push cut half-way
the ride is not seen at all, and its two floors are one; ADR-0169's warning speaks only of an IMU that misses 10 % of
ten seconds. A barometer, or a backup IMU (ADR-0196), measures it.

**Tests.** `ElevatorRide.ARideMeasuredThroughAGapOfTheImuLeavesItsFloorsHeightUnknown`.

## ADR-0209 · After a ride, the cabin is no place until the scans come out of it

ADR-0107 keeps the keyframes a ride was ridden with out of the floor's places. The ride over, the robot is still in the
cabin: its doors open, it backs out, and the first keyframes of the floor reached were places and looked for loops. A
Summit XL's E1, back on floor 0 with its pose 0.1 m from where the cabin had been before the ride, closed its first
loop from there, 2.9 m and 28 deg off; it passed the gate, the bridge to the floor being loose (1 m, 0.2 rad), and the
output jumped 2.7 m, and back 3 s later with the next loop.

**Decision.** From the end of a ride the odometry did not see until the first scan out of a confined space (ADR-0060:
95 % of its points within 3 m, until it sees twice that), the keyframes join their floor's graph, but are no place of
it (`not_places`, ADR-0179) and look for no loop. Only after a ride: a small room is a place like any other.

**Consequences.** The first loop after a ride waits for the robot to be out in the hall, a few seconds. A rig without
a LiDAR has no confined scans and is as before.

**Tests.** `ElevatorRide.TheCabinAfterARideIsNoPlace`.

## ADR-0210 · Back on a floor by elevator, the first loop agrees with the ride or waits for others

A ride followed all along says where the robot is on the floor it returns to: within 0.4 m on the Summit's runs, but
for one whose odometry had slid at a door. Its link to the floor's graph is as loose as any session's (1 m, 0.2 rad), so
the first loop places the robot alone, and that one is seen from the elevator's door, where halls look alike from many
sides. In E2 the two first loops were false (2.5 m and 25 deg, 1.8 m and 11 deg off): the output jumped 2.5 m, and back
by 2.6 and 3.0 m a minute later, when enough right ones outweighed them.

**Decision.** The ride is the first vote for the session's place, with the votes of ADR-0204. The first loop that puts
the robot within 1 m and 15 deg of where the ride did is taken at once. One that puts it elsewhere waits, and the log
says how far: three keyframes have to agree on a place, twice as many as for the ride's. From then on loops are taken
as before.

**Consequences.** Where the ride is wrong the correction comes a few keyframes later. A floor reached for the first
time has no loops to an earlier session, and a session lost across the ride is relocalized as before.

**Tests.** `ElevatorRide.TheFirstLoopAfterARideAgreesWithItOrWithOthers` (the ride right, and 1.6 m wrong).

## ADR-0211 · Once the IMU's scale is learned, it reads gravity at rest

The floor manager takes the vertical acceleration from what the IMU reads at rest, which it learns slowly and only while
the reading is small. Learning the mounting (ADR-0058) also gives the accelerometer's scale, applied from that moment
on, and the rest learned with the scale before was kept. On a Summit XL whose accelerometer reads 1.3 % of gravity short
that is a step of 0.13 m/s^2, over the 0.1 that says a cabin stands. When the mounting was learned a few seconds before
an elevator ride, the ride opened its transition, nothing after it was ever calm, and the two floors were mapped as one.
Whether a run did depended on which second of driving completed the learning.

**Decision.** The scale learned is the one with which the accelerometer reads gravity at rest: from then on the rest is
zero, and learned from there. The seconds of acceleration held, which a ride under way is measured from, are taken to
the new scale; if the accelerometer's sign was wrong they are forgotten.

Not the rest learned before, carried to the new scale: an accelerometer 1.9 % short is over that 0.1 from the start, its
rest was never learned, and carrying it made the same step where there was none.

**Consequences.** An accelerometer over 1 % off whose scale is never learned still reads over the calm at rest until the
slow mean reaches it.

**Tests.** `FloorManager.ARideRightAfterTheImusScaleIsLearnedEnds`.

## ADR-0212 · One corrupt stamp, another clock or a sensor that says nothing are told apart, and said

> The IMU's own stamps, which this left out, go through the same watch since ADR-0268.

The backup IMU and the extra LiDARs (ADR-0195, ADR-0196) compared the stamps of two sensors as if one clock gave both
and every stamp were right. One sweep stamped 1000 s ahead, or a scanner on TAI (37 s ahead of UTC), made the primary
LiDAR silent for good: its sweeps were dropped as late. An IMU 40 ms behind the backup, by its clock or its transport,
changed hands once a second. A clock set back (a bag that loops, NTP at the start) left the run without a LiDAR or
without an IMU. With both IMUs at full scale the cut samples were hidden from the pipeline, which knows how to treat
them (ADR-0187). And `/diagnostics` said OK of a frozen primary IMU, of an extra LiDAR that had stopped beside
another, of an odometry read from `/tf` that had stopped (the robot's other transforms counted as its own) and of a
SLAM that no scan reached.

**Decision.**
- `StampWatch`, one per stream (each LiDAR, each IMU, the gyroscope's preview, the wheels). A stamp over 1 s from the
  one before (or twice the last step, of a slower sensor) is dropped, unless the next one follows it: then the clock
  jumped, and if it went back what was kept by the old one is forgotten.
- A sensor's silence is measured by the other's samples with none of its own between them, on the other's clock, never
  by the difference between their stamps. A driver that delivers in batches is given what its batches take.
- Clocks apart (IMUs, over 0.2 s; LiDARs, over 0.3 s), by the stamps of each as they come between the other's: the
  backup does not take over and the extra joins no scan nor leads. The log and `/diagnostics` say by how much.
- The backup takes over only after a second with every sample usable. Where it is no better the primary's samples go
  as they came, the cut ones too, for the pipeline to judge as with one IMU.
- A cloud with no points (a covered scanner) is as if its LiDAR had not spoken, and makes no scan.
- A window of the IMU with cut samples gives no gravity: not at the start, not for the priors.
- `/diagnostics` has a status per extra LiDAR (`extra lidar <topic>`), a warning on the IMU whose place the backup
  takes and on a second sensor whose clock is another, the external odometry's silence by its own transform, and the
  SLAM's once 2 s go without a scan or image tracked. A sensor's period is taken from its arrivals, so a slow one is
  not silent between two.
- Each extra LiDAR is subscribed once, whatever QoS its driver has, and thinned on its own when overloaded (ADR-0199):
  counted together, two extras could go without a turn. The frames wait for the IMU and the wheels by the stamps with
  `time_offset`, as they are processed.

**Consequences.** After a silence of over a second a sensor loses one sample. A slow sensor (under 0.2 Hz) can be called
silent once, before its second message. Not used is not corrected: two clocks a constant apart need `time_offset` or, better,
one clock. The windows with cut samples changed nothing measurable in the simulated drives, where the rest of the
vibration is symmetrical.

**Tests.** `StampWatch.*`, `ImuFailover.*` (clocks apart, batches, a corrupt stamp, the clock back, both at full scale,
a frozen backup), `LidarMerger.*` (a covered extra, another clock, the clock back),
`SlamSystemRobustness.AWheelPoseOfTheFutureLosesThatOneAlone`, `LoadPolicy.EachSensorIsThinnedOnItsOwn`,
`SweepHold.AClockThatGoesBackHoldsTheScansStill`, `test_second_sensors.py`.

## ADR-0213 · A ride through the IMU's gaps may have reached any level within what it hides

ADR-0208 says how far off a ride measured through a gap of the IMU may be, and the level it reached was still chosen by
the height read. Down two storeys (7.8 m) with 0.6 s of the push lost read 3.6 m: the floor one storey down, alike, whose loops
then closed on it. On a map only localized on (ADR-0192) a ride that read 2.1 m for 3.9 was on a level the map does not
have, and the robot was localized no more, on any floor.

**Decision.** The levels looked at are those within the ride's own bound (ADR-0208), except the one it left, which a
ride seen as one is not back on. Over 0.5 m of sigma:
- Mapping, one that could be two floors opens a floor of its own, of unknown height (ADR-0174), as a loss does.
- On a frozen map the floor is unknown until places of the map agree on it (ADR-0192), looked for on every floor. The
  cabin is no place there either (ADR-0209).
- The odometry's covariance in z grows by what the ride may be off by.

**Consequences.** A floor visited twice, the second time by a ride with a gap, can be two in the map until `strataslam
fuse` or a loop joins them: two copies of one floor can be joined, two floors drawn as one cannot be told apart. A ride
back measured whole goes to the floor it left.

**Tests.** `ElevatorRide.ARideThroughAGapOfTheImuIsNotPutOnTheWrongFloor`,
`ElevatorRide.AFrozenMapIsLocalizedOnAfterARideThroughAGapOfTheImu`,
`OdometryUncertainty.ARideThroughGapsLoosensTheHeightAlone`.

## ADR-0214 · A map is in its place only once all of it was written, wherever that is

ADR-0120 writes a map beside its folder and swaps the two. Nothing looked at whether the last bytes of each file had
reached the disk: with the disk full, a map cut short took the place of the whole one, and the save said it had gone
well. A map's folder that was a link was replaced by a folder, and the map it pointed to stayed old. One that is a
mount point (a container's volume) cannot be renamed, and nothing was saved. In the node, `~/save_map` with a floor
change open counted the keyframes it had left out as saved: with nothing more mapped, Ctrl+C did not save, and the
floor reached last was lost. With a fixed `map_dir`, an autosave over that map took its grids away.

**Decision.**
- Every file of a map, of its fusion and of its grids is closed and checked: any failure is the save's, and the map
  before stays.
- A link is followed. In a mount point the new map is written in a hidden folder inside it and moved in entry by entry,
  the manifest last; the map before is kept aside until then. What a killed run leaves halfway has no manifest, so it does
  not read as a map, and the next save puts the one before back first.
- The node counts as saved only the keyframes in the map. The grids are made once no save waits, and not at all for a
  map replaced since; the save at the end of the run does not wait for them. An autosave over a map of `~/save_map`
  writes what goes beside it again.
- `strataslam_tools.mapio.validate_map` refuses a cloud, a payload or an edge cut short, as the C++ reader does.

**Consequences.** For a moment of a save in a mount point there is no readable map in it: a folder inside the volume as
`map_dir` has none of that.

**Tests.** `MapIo.AFileCutShortAtItsEndIsAnErrorAndTheMapBeforeStays`, `MapIo.AMapIsSavedThroughALink`,
`MapIo.AMapIsSavedWhereAFileSystemIsMounted`, `SaveQueue.WhatCanWaitGoesAfterTheSaves`, `test_autosave.py` (a floor
change open, the grids after an autosave), `test_cli_tools.py`.

## ADR-0215 · The fixes that agree are judged by the receiver's errors, not by 2 m

ADR-0191 fitted the map's place to the fixes within 2 m of each other. A receiver 3 to 8 m off has a few that agree by
chance: with simulated errors of 3 m and more, 95 to 100 % of the runs were outside the three sigma they declared, and
said `georeferenced: true`. A map continued by another run placed every fix by its stamp alone: two runs whose clocks
overlap (a simulated time, a robot without a clock of its own) swapped theirs.

**Decision.** The bound starts at 2 m and grows by 1.4 up to 40 m while the errors are cut by it: the mean squared
residual over 0.275 of its square (0.33 would be errors spread evenly up to the bound), over half as many fixes again within 1.4
times it, or fewer than ten in it. The fixes of a loaded map stay on the keyframe each was placed by, and a run's own
are placed on its own poses. The UTM heading is taken within one hemisphere: at the equator it was turned half around.

**Consequences.** Simulated (100 runs a case, errors of 1 to 8 m a fix): with errors independent or lasting a few
seconds the fit uses 88 to 99 % of the fixes and 1 to 2 % of the runs are outside three sigma; with errors that last a
minute, 10 to 18 %. A receiver 15 m off for a minute at a time still places wrong 14 of the 20 runs it places. The
Summit's four maps: three are the same as before; the canyon one, where fixes reflect on the walls, uses 245 fixes and
not 108, its heading 6.19 deg (sigma 1.36) where it was 6.79 (0.87).

**Tests.** `Georeference.APoorReceiverIsNotTakenForAGoodOne`, `Georeference.TheGridHeadingHoldsAcrossTheEquator`,
`Georeference.FixesStayWithTheRunThatGotThem`.

## ADR-0216 · What was never seen is unknown to nav2 too, and the ground is judged from where the rays start

The grids (ADR-0193, and `strataslam export` before) mark an unseen cell 205, which map_server reads as 0.19608
occupied, under the `free_thresh` of 0.25 written beside it: nav2 took the unknown for free, and planned through it. In
`strataslam traversability` (ADR-0194) an opening was placed as if the LiDAR stood over the base: with one 0.5 m
ahead, half a metre off. A low block seen from a base well above the ground was removed as something that had moved. And a robot
lower than the window the ground is taken from (0.3 m) had no walls.

**Decision.**
- `free_thresh: 0.196`. A cell is free as before, hit less than 25 % of the time, and written 206 at least.
- The rays start at the keyframe's `cloud_origin` or `depth_origin`, the one as far from the point as its range says.
- The grid removes a point only in the band of heights it was made of.
- A robot needs, whatever its height, a clearance of the ground's window and 0.1 m more.
- `--reuse` measures again if `--resolution` is another than the layers'.
- The node's grids take at most 1 GB to make, with cells twice as large where they would take more; the command keeps
  4 GB and refuses.

**Consequences.** A grid written before is read right with `free_thresh: 0.196` in its YAML. A robot under 0.4 m cannot
be sent under a table 0.35 m high: the layers do not tell its top from a wall's foot.

**Tests.** `OccupancyGrid.*`, `test_grid.py`, `test_traversability.py`.

## ADR-0217 · A live run autosaves unless told not to

ADR-0122 left the autosave off because each one paused the processing. Since ADR-0202 none does, and what is lost
without it is the whole run, by those who did not know the option was there.

**Decision.** `output.autosave_period_s` is 300 by default. With `localization_only`, which saves nothing, there is
none: another period than the default is said not to be used. It was an error, which would refuse the profile a map is
saved with, the default written out in it.

What a profile asks for and is not used is a warning: `imu.gyro_deskew` without the IMU or the LiDAR's deskew (the node
held every sweep for it), `imu.backup_topic` and `imu.gravity_priors: true` without the IMU, `fuse_on_save` with
`localization_only`. `load_map` with the camera's odometry is refused by the loader, not by the node once data comes.

**Consequences.** A run that is stopped well writes its map as before, in the folder of its first autosave. During a
save the node takes about twice its memory. The time to write goes on the disk every five minutes: 0 turns it off.

**Tests.** `Rules.WhatIsNotUsedIsSaid`, `config_test.cpp` (the default), `MapLoad.TheProfileAsksForLocalizationOnly`,
`test_autosave.py`.

## ADR-0218 · What the IMU does not see of the odometry's tilt is no slope

Until a ground robot has turned and sped up enough for its IMU's heading to be learned, the IMU bounds only the size of
the LiDAR odometry's tilt, not its direction. A Summit XL (E4) starting where its LiDAR saw little, 190 points of the
downsampled scan for over 1000 in the corridor beyond, reached that corridor with the odometry's frame leaned about 1.5
deg, and drove it, flat and 100 m long, down at 0.03 m per metre: over the 0.025 that keeps a climb open. Without the
barometer the run drew a ramp and a floor 2.9 m below, four floors for three. The frame had leaned before too, about 0.8
deg, under the bound by chance: how much depends on what the first scans lie on.

**Decision.** From the start of each odometry frame, the base's tilt by the odometry is compared with its tilt by the
IMU (`FrameLean`): what the IMU does not see is the frame's lean, up to 2 deg, and the floor manager adds its slope to
those that make a climb (`FloorSample::attitude_slope_error`, ADR-0164). On a ramp both tilt, and nothing is added. Only
the size of each tilt is compared, so neither the IMU's heading on the base nor its own fixed tilt matters. Once the
heading is learned the direction is bounded too, and nothing is added.

**Consequences.** The Summit XL's runs without the barometer: E4 has its three floors again, with 178 loops for 133;
E1, E2 and E3 keep theirs, and RR its four real ramps (keyframes tilted by up to 4 to 10 deg on each).

**Tests.** `FrameLean.IsWhatTheIMUDoesNotSeeOfTheOdometrysTilt`.

## ADR-0219 · A map is saved with its robot's costmap when the profile gives the robot's limits

The occupancy grids are saved with the map, but the traversability (ADR-0194) had to be asked for by hand on each map:
who did not know the command did not know there was one. And measured on the Summit XL's E4 and E4b, 0.6 to 7.9 % of the
cells the robot itself had driven over came out lethal by floor, most of them as rough: the passes over E4b's upper
corridor are up to 0.18 m apart in height in the map, and what a keyframe sees of the ground 10 m away is off by some
10 cm (a tilt off by 0.6 deg).

**Decision.** `output.traversability`: `enabled` (off by default: the limits have to be the robot's) and the limits of
the command, `max_step`, `max_slope_deg`, `max_roughness`, `height`. After the map and its grids, at the end of the run
and at each `~/save_map`, the node runs `strataslam traversability` on it with them: a process of its own, at a lower
priority and in a process group of its own, so that the Ctrl+C that ends the run does not end it half way. If it fails
the node says so, with the command to run by hand; the map is already saved. With `localization_only` it is said not to
be used, and without `output.grid` that fewer cells will be free.

The ground is measured with each keyframe, and what it saw, moved in height to the mean of the keyframes within 0.6 m in
plan and 0.3 m in height; and in a cell only from the points seen from no farther than twice the shortest range (and
1 m) of its own and its neighbours'. The cells driven over that come out lethal: 0.1 to 0.6 % by floor.

**Rejected.** To make free whatever was driven over: a robot that climbs a kerb would hide it from one that does not.
The layers in C++ in the node, a second copy of what is in Python: the grids have one because every map has them.

**Consequences.** Three floors 100 m long take 4 s and 0.9 GB, once the run is over or beside it. `ground_height` is that
of the passes' mean. An older map, without the points' `keyframe` and `range`, is measured as before.

**Tests.** `test_traversability.py` (passes that disagree, the ground seen from near), `RunCommand.*`, `Rules.*`,
`ProfileWriter.*`, `test_profiles.py`, `test_sim_export.py` (the map saved with it, the same as by hand).

## ADR-0220 · By the door of a cabin the gyroscope's tight bound holds until the base walks away

For 10 s after a confined space a scan may turn away from the gyroscope by 2 deg and a fifth of its turn, no more: the
local map is still mostly the cabin (ADR-0080). But it stays so for as long as the base stays there. A Summit XL that
left an elevator and waited in front of it turned 7.6 deg in one scan 14.3 s after, the gyroscope still and the wheels
with it: under the 10 deg bound of the open, and the live map had the whole floor turned by it. The fusion squared it
again, from the walls the floors share.

**Decision.** The tight bound holds for 10 s and until the base is 5 m away in plan (`gyro_gate_m`) from where the
scans came out of the confined space; once away, for good: the local map is then the floor's.

**Evidence.** That recording (three floors, four rides), the live turn of floor 2 against the fused map: 10.1 deg
before and 0.9 after without the barometer, 2.4 and 0.2 with it. Floor 1, where nothing turned, stays within 0.7.
Ten runs in all, five recordings of that robot with and without the barometer: the same floors, rides and heights before
and after. One more turn goes from 3.9 deg to 1.0; two change by 0.2-0.4 the other way (1.1 to 1.5 the most); and the
recording whose floors were turned 2 to 4 deg keeps them so: there the scans lose the heading in steps of under 2 deg, which the
bound allows, while the robot manoeuvres in front of the door (ADR-0222). The fusion squares them.
Hand-held (Elevator-VIGS, 16 sequences at 6 settings of `min_range`): 79 of the 96 runs identical, 7 better, 10 worse, no
difference to tell from chance (p = 0.63).

**Tests.** `LidarFrontend.ByTheDoorOfACabinTheGyroscopesTightBoundHoldsUntilTheBaseWalksAway`.

## ADR-0221 · A measured ride ends as soon without a storey height as with one

Without `floor_height_prior` a transition closes after 5 s of calm, not 2 (ADR-0136): a stair's landing is as high as a
level. That held for elevators too, and a robot that drives out sooner keeps its odometry from being calm: a Summit XL's
ride closed 18 m down the corridor, and the keyframes of those metres were on no floor. The profile's templates have no
storey height.

**Decision.** A height that the barometer or the IMU measured and the odometry did not follow is a cabin's, which stops at
no landing half-way: 2 s are enough, with a prior or without, once the odometry sees out of the cabin. While it sees the
cabin only, the 5 s stay: restarted behind closed doors, the odometry had the cabin for a map and was lost for 2.4 s when
they opened. Stairs and ramps keep the 5 s.

**Evidence.** Five recordings of that robot without a storey height, with and without the barometer (ten runs): the same
floors and rides as before. In the one that closed late the floor's map starts three keyframes after the ride instead of
91, and the live turn of its third floor goes from 4.1 deg to 0.6.

**Tests.** `FloorManager.WithoutAPriorARideEndsWhenItSettlesAsWithOne`; the closed doors,
`ElevatorRide.AGroundRobotsRideIsMeasuredInOneFrameAndItsFloorIsNotRaisedByTheDoors`.

## ADR-0222 · Around a cabin the heading is the one the scans had settled at

A registration's heading swings by a degree or two while the base manoeuvres and comes back with the next scans. In a
cabin the turn is the gyroscope's: entered on such a swing, nothing brought it back, and the floor reached was mapped
turned by it (2.5 deg on a Summit XL turning to face the cabin). Out by the door the opposite: each scan's turn was held
to 2 deg off the gyroscope's (ADR-0080, ADR-0220), and steps under it added up to 2-3 deg in a few seconds, some of them
with the base still.

**Decision.** The frontend keeps how far the scans' heading has gone from the gyroscope's and takes the median of the last
5 s over the scans in which the body hardly turned (under 10 deg/s; at least five): the heading they had settled at.
- Into a confined space the turn starts from it, not from the last scan's.
- By the door (10 s and 5 m, ADR-0220) a scan that ends more than 1 deg (`gyro_settled_deg`) plus a fifth of its turn away
  from it takes it, carried by the gyroscope, and registers the translation only. A slow drift moves the median with it.

Elsewhere nothing changes: away from cabins the registration corrects itself against its map.

**Evidence.** Five recordings of that robot without the barometer, the live turn of the seven upper floors against the
fused map: 11.7 deg in all before and 6.3 after, the worst 4.1 and 1.7. Two of them move the other way, by 0.4 and 0.5
deg. With the barometer, and ADR-0221, the seven go from 10.0 deg in all to 9.3 and the worst from 4.2 to 2.7. The floors, the rides and their heights are the same. The first part alone was not enough: the turn lost by the
door stayed, and one floor went from 0.9 to 2.8 deg.
Hand-held (Elevator-VIGS, 16 sequences at 6 settings of `min_range`), against 1.0.0: every run changes, 49 for the better
and 47 for the worse (p = 0.92), the mean error of the height 0.69 m before and 0.54 after. Station1, Office3 and Office2
gain the most; Office4, Station3 and Residential3 lose 0.4-0.6 m.

**Tests.** `LidarFrontend.ACabinIsEnteredAtTheHeadingTheScansHadSettledAt`.

## ADR-0223 · A run that continues a map is placed where several of its keyframes agree

A run that continues a saved map (ADR-0146) and is not relocalized where it starts is kept on the floor given, linked to
its last saved keyframe, until a loop places it. ADR-0204 asks for three keyframes that agree only once two places have
fitted; until then one loop places the session. After a short loss that is enough: the robot is near where it was. A new
run starts anywhere on the floor. A Summit's recording on the map of another one of the same building, with
`start_floor: 1`, was placed by its first loop, beside the elevator and turned by some 70 deg: every loop after was
judged against that, and the floor was saved with the second run across the first, up to y = 215 m in a building that
ends at 107 m. ADR-0146 had been checked in simulation only.

**Decision.** The first session of a run on a loaded map is ambiguous from its start: its loops place it where
`frozen_confirmations` (3) keyframes agree, twice as many as anywhere else, as on a frozen map (ADR-0192).

**Consequences.** The same recording is placed 2 s later and both runs lie on each other on floors 1 and 2; 283 loops,
81 before. A run that starts where little of the map is seen waits for three keyframes that verify. A place that the
relocalization itself verifies, looked for on every floor or the one given, places the run with one keyframe as before.

**Tests.** `MapLoad.AContinuedRunIsPlacedWhereKeyframesAgree`.

## ADR-0224 · The turn across an elevator's ride is the gyroscope's, once what it errs by is known

The scans lose a degree or two of heading while a robot manoeuvres by a cabin's door (ADR-0222), and the floor reached
hangs from the keyframe there. The gyroscope does not lose it, but integrated as it comes it is no better: on a Summit
XL it reads 0.4 to 0.9 % short (0.7 deg in a quarter turn) and its rate in motion is 0.02 deg/s from the one at rest,
in all five recordings (0.8 deg in 40 s). Its resolution, 0.06 deg/s, asks for the mean of its rate, not the median.

**Decision.** `RideHeading` learns those errors and gives the ride its turn.
- The rate at rest is measured while the wheels stand still, 5 s of it at least and near the ride.
- The scale and the rate in motion come from the turns over 20 s inside the floors, against the headings of the graph:
  five of them at least, of the last 15 minutes. The rate starts from the one at rest: a robot that always turns the same
  way does not tell it from the scale.
- The turn is taken between the median headings of the 40 s in motion before the ride and after it, not between its two
  keyframes. The headings are the scans', also where no keyframe is taken because the place was mapped before.
- It replaces the yaw of the transition, and turns a floor reached for the first time about its arrival. Over 5 deg one
  of the two is wrong, and the scans' is kept.

Only on a ground robot with LiDAR odometry and the wheels as its prior: without them nothing tells when it rests.
Without rest, travel or stretches enough the ride stays as it was.

**Evidence.** Five recordings of that robot, the live turn of the seven upper floors against the fused map of 1.1.0: 9.4
deg in all with the barometer and 6.4 without it before, 4.0 and 4.1 after; the worst 2.7 and 1.7 before, 1.4 after. Of
the fourteen, eight improve, two stay and four lose up to 0.3 deg. The floors, their keyframes, the rides and their
heights are the same. The floor left at 1.4 deg is reached by two rides in a row, with too little travel between them.
Hand-held (Elevator-VIGS, 16 sequences at 6 settings of `min_range`): the 96 results are those of 1.1.0, as it should be.
One rate for rest and motion was tried first: the errors came out all of one sign, 6.4 and 5.8 deg in all.

**Tests.** `RideHeading.*`, `ElevatorRide.TheTurnLostByTheDoorIsTakenFromTheGyroscope`.

## ADR-0225 · A heading lost between two floors is taken from their walls

Carried by hand, the scans lose far more heading by a cabin's door than on a robot (ADR-0222): 17 deg in a recording of a
building of four levels. The gyroscope sees no turn in the cabin and explains less than half of it. When the way down by
elevator and the way back up by the stairs agree on the wrong heading, both as sure as ever, the fusion believed them
against the structure: a basement and a ground floor were left 9 deg turned from the two floors above.

**Decision.** Before the graph is built, `fuse` looks at the direction of each floor's walls: that of the straight
stretches of its structure, modulo a quarter turn. It is clear when 45 % of them or more lie within 3 deg of it, and 2.5
times as many as about any other. A transition between two floors whose walls are clear, 3 to 30 deg off them, takes
their heading about where the body arrived, when the floors' structures lie on each other at least a tenth better so.
Its place is then as uncertain as that turn over the distance travelled. It is said as a warning. `--stacking off` leaves
it out, as it does the rest of the structure.

**Evidence.** Fused floors of buildings with straight corridors agree on their walls within some 3 deg. 58 saved maps
fused before and after, Summit, hand-held, car parks, a round building (ISEC), GNSS runs and simulated ones:
- the recording above, given its storey height: 8.7 and 7.8 deg off the walls before, 0.7 and 1.5 after, all six
  transitions and all four stackings accepted (two of three before);
- the same recording without it: the basement goes from 1.8 to 0.7 deg, moved 3.8 m, and the elevator is no longer
  rejected;
- five Summit maps have a transition turned by 4 to 13 deg; the fusion already recovered from it, and their floors move
  by 0.6 deg and 8 cm at most;
- the other 51 do not change. The round building's walls have no clear direction, and it is left alone.

**Limitation.** Equal floors built turned from each other by 3 to 30 deg would be put straight: the structure cannot tell
them from a heading lost. Two maps of an older version (0.9.2) with a floor 5 to 7 deg off stay as they were.

**Tests.** `Fusion.TheHeadingEveryTransitionLostIsTheWalls`, `Fusion.AFloorBuiltAtAnotherAngleKeepsItsTransitionsHeading`,
`FloorStacking.TheWallsTellTheBuildingsAxesUnlessItIsRound`.

## ADR-0226 · The ground beside the route is followed down its ramps

**Context.** The traversability layers (ADR-0194) expected the ground beside the route as high as at its nearest pose,
within 0.3 m. A gentle ramp the robot passed by but did not drive goes lower than that a few metres away: its ground was
taken for the level below seen through an opening, and the ramp was `no_ground`, lethal in the costmap. On a building
whose entrance ramps go down 1 to 2 m, two bands of each ramp were.

**Decision.** From the ground the route tells, the ground is followed down on cells of 0.5 m. A cell is ground if it goes
on gently to every cell around it (12 deg at most, and never more than the 0.3 m that already pass) and to the ground
followed so far: within 3 m, or up to 8 m away where the slope of the ground before the stretch not seen leads. It is a
ramp if 40 such cells joined to one another (10 m2) are below the 0.3 m, and never lower than 12 deg from the route would
leave it. There the ground is expected at its height, interpolated across what was not seen; and an opening is where a ray
goes well under that ground (0.15 m: some graze it), not where it crosses the height of the route. Past the last ground
seen, a ramp may go on at 3 deg: only what is lower tells an opening. Its step, slope and roughness are told where it was
seen from within 15 m: from farther the passes over it disagree by 0.1 to 0.3 m.

**Consequences.** Ramps are free or limited by their own slope. Where no ramp is found the layers do not change by a cell:
17 of the 19 floors compared, with an atrium, stairs down and drops. Edges, stairs and a drop at the foot of a ramp stay
`no_ground`. Ramps of less than 10 m2 below the 0.3 m stay lethal, the safe side, and so do those that go up: what rises
from the ground is still an obstacle. A drop of less than some 0.6 m in a stretch of ramp that was not seen is not told
from the ramp. About one second more a floor.

## ADR-0227 · The stairs that go up are ground too, tread by tread

**Context.** The layers (ADR-0194) told the first two treads of a stair going up, within 0.3 m of the floor. The rest was
an obstacle over a ground not seen: lethal while lower than the robot, and above it unknown or free in stripes. The step
layer did not show the stair, a legged robot could not use it, and the costmap drew free cells on its upper treads.

**Decision.** In each cell, the lowest thing seen is a tread if it is flat. Where those rise between 20 and 45 deg, within
0.1 m of a plane, there is a flight; it is taken over all of its plane, up to its sides and its last tread. It has to rise
0.6 m, cover 1 m2 and start at the ground, or up to 2.5 m away from the top of another flight, whose landing is ground
too. The treads are the ground there; `step` is the jump from one to the next, without the median that takes the
disagreement of the passes off the other ground, and `slope` is the flight's all over it, seen or not.

**Consequences.** A wheeled robot's costmap has the whole stair lethal; that of a robot whose limits allow it may climb it.
On the building with three floors the flights of its stairs are found in five recordings, at 30 to 33 deg (the last tread
of some was not seen by the LiDAR, and stays unknown), and none where the robot drove; none on two street maps, an office, a drone's flight and the simulated floors. A slanted structure as
large as a stair may be taken for one (three in a car park, where nothing was known). A stair down is still an opening.

## ADR-0228 · A stop on a ramp tells nothing of its slope

**Context.** A ramp walked slowly is a floor change since ADR-0162, but the guide still said it was not, below 0.4 m/s.
Checking it, the speed was not the matter: at a steady pace the change is seen from 0.12 m/s. It is missed when the body
stops. The slope is judged over the last 2 s and 8 s, which a stop empties; the climb is then none, and the floor's
reference, which follows the odometry's drift with a time constant of 5 s, goes up to the height of the stop. Simulated,
a robot that drives 5 s and stops 5 s never left the floor on a ramp of 5 %, at any speed up to 0.6 m/s.

**Decision.** (1) The slope windows are counted in time walked. While the body stands (within 5 cm for 1 s) nothing is
added to them, and what the last metres said holds: the reference does not follow. (2) In a transition, a stop is an
arrival as before, also right at the top of the stairs, unless a ground robot's base is tilted by more than the slope
that makes a climb (2.3 deg): then it is still on the ramp.

**Consequences.** The ramps of 5 to 18 % simulated are one change of the whole height, at 0.2 to 0.6 m/s with those
stops. A hand-held camera up a ramp of 5 % at 0.5 m/s, stopping 4 s every 2 m, maps two floors (one before). On a Summit
XL, seven recordings with elevators and ramps, five of them also without the barometer, and GEODE's three stairwells end
with the same transitions and keyframes. Elevator-VIGS, hand-held, 16 sequences at 6 settings of `min_range`: 42 of the
96 results change, 19 closer and 23 farther, the mean error 0.54 to 0.52 m, a floor too many in 11 runs (13 before).

Two things stay. A ramp of 3 % with many stops is missed or measured short: its tilt is under what tells it from a floor.
And a hand-held rig's tilt says nothing, so a stop high enough on the ramp may close the change there, below the floor.

**Tests.** `FloorManager.ARampDrivenWithStopsIsOneFloorChange`, `FloorManager.ADriftingFloorDrivenWithStopsIsNoClimb`,
`Scenario.ARampWalkedWithStopsIsAFloorChange`.

## ADR-0229 · The walls tell a new floor's heading while it is mapped

**Context.** Carried by hand, the scans lose up to some 18 deg of heading by a cabin's door. `fuse` takes it from the
floors' walls (ADR-0225), but the map being made kept it: the floor reached, and those reached from there, turned until
the map was fused. The gyroscope's turn across a ride (ADR-0224) is a ground robot's, and corrects 5 deg at most.

**Decision.** After a floor change of any kind and on any platform, the walls of the two floors are compared by the rule
of ADR-0225 as the floor reached is mapped: after 15 m of it, then each time half as much again has been walked, up to
150 m, and when the body leaves it. When they tell another heading, the transition takes it, as `fuse` would, and a floor
seen for the first time turns with it about where the body arrived. A floor reached for the first time from one that was
turned is turned with it. On a frozen map, or after a turn nothing measured, nothing is looked at.

**Consequences.** A hand-held recording of a building of four levels, the walls of the floors after the elevator against
the first floor's, live: 17.0, 19.0 and 22.4 deg before, 2.6, 0.5 and 2.8 now. Given its storey height, 8.0 and 3.4 deg
before, 0.7 and 5.3 now: the last floor has an error of its own, which the other one hid in part. The maps of ten Summit
XL runs and sixteen of Elevator-VIGS do not change. Comparing the walls took 0.15 to 0.2 s offline, and is done some six
times a floor.

The body's place in `map` jumps when the heading is taken, more the farther it has gone: 3.6 and 12.4 m there. The
odometry's does not. What limits ADR-0225 limits this too: a floor really built turned by 3 to 30 deg would be put
straight.

**Tests.** `ElevatorRide.TheTurnLostCarriedByHandIsTakenFromTheWalls`,
`ElevatorRide.ARideThatKeptItsHeadingIsNotTurnedToTheWalls`.

## ADR-0230 · The GNSS fixes hold the map to the Earth as it is made

**Context.** ADR-0191 left the fixes out of the graph. In open ground a LiDAR has little around to hold its heading: a
car's map of a motorway (CARLA's Town04) is bent by tens of metres in its middle, where no loop closes, and no sensor on
board says so. A receiver does, even one that is a few metres off, as its errors do not grow with the distance.

**Decision.** `sensors.gnss.correct_map`, on by default with the receiver.
- Each floor's graph has one more unknown, where the floor's frame is on the Earth (east, north and up of the run's first
  fix). A fix ties it to the last keyframe, by the odometry's motion to the fix's stamp and the antenna's place on the
  robot.
- One fix every 5 s, once the robot has moved 1 m. A receiver's errors last about a minute, so each counts with
  sqrt(2 * 60 / 5) = 4.9 times the uncertainty the receiver publishes: 60 s of fixes say little more than one.
- They wait until there are 10 over 20 m, or 5 times their uncertainty if that is more: before that they do not say which
  way the floor looks. Its frame is level within 0.02 rad.
- A robust kernel (Cauchy, k = 3) leaves out reflections. With k = 1 it also left out the good fixes that showed the
  drift, as they disagreed with the map by tens of metres.
- None on a floor change, in a cabin, or on a frozen map (localization only).
- While the fixes hold a floor, a step the LiDAR itself doubts (`Degraded`) and whose scans had no shape along the way may
  be longer or shorter by half of itself, and its turn is twice as uncertain. On the motorway the LiDAR measured 1.0 m of
  every 2.2 m for some 20 s. With the odometry's usual weights, stiff in length and loose in turn, the graph took the
  missing metres by bending the road, and the map jumped at every fix.

**Evidence.** *The motorway* (Town04, 16.6 km in 47 minutes, a LiDAR alone, fixes simulated with errors that last a
minute and one in fifty 20 to 60 m off). Absolute error of the map against the ground truth, and the jumps of the car's
place in `map` of over 1 m:

| Receiver | Error (RMS) | At most | Jumps over 1 m | The largest |
|---|---|---|---|---|
| none (0.9.2) | 37.4 m | 147 m | 26 | 16.3 m |
| good to 1.5 m | 2.7 m | 10.8 m | 55 | 9.7 m |
| good to 0.5 m | 1.0 m | 6.6 m | 34 | 15.2 m |

Without the rule of the doubted steps: 5.8 m (at most 30) and 4.2 m (39), with 72 jumps over 1 m at 0.5 m.
*The Summit XL's four recordings in and out of a building*, whose receiver says 1 to 5 m in most places: two maps are as
they were within 1.3 cm; the third moves 1.8 cm in plan and 0.45 m in height; the fourth 0.69 and 0.44 m, and its fixes
fit it better (median 0.64 m, 0.78 before). No jump is over 0.2 m. There is no ground truth of them.

**Consequences.** A map outdoors is as right as its receiver, and one with a poor receiver is as it was. The weight is
what the receiver publishes: one that claims less than its error bends the map, and `correct_map: false` keeps the old
behaviour. Between floors nothing changes: the transitions place them.

**Tests.** `GnssFactor` and `FloorGraph` tests in `backend_test.cpp`,
`Backend.AFixMakesADoubtedStretchLongerAndDoesNotBendIt`,
`Georeference.ARunIsHeldToTheFixesOfAGoodReceiver`, `RgbdSystem.ACamerasMapIsHeldToTheFixesOfAGoodReceiver`.

## ADR-0231 · A map says where a GNSS receiver can be trusted

**Context.** A robot that goes in and out of buildings has to choose between its receiver and its LiDAR, and the receiver
does not say it well. On the Summit XL's four recordings out of a building, the uncertainty it declares orders its errors
against the map (rank correlation 0.89, 0.96, 0.85 and 0.58) and falls short of them: where it said 2.6 m, one fix in ten
was over 10.8 m off.

**Decision.** `strataslam traversability` writes, for a map with fixes, the layers `gnss_error` (m, root mean square in
plan) and `gnss_trust` (the probability of an error under 2 m, or `--gnss-within`), and both along the route in
`gnss_route.csv`. At each pose, over the fixes within 5 m, the variance is the mean of two kinds of sample: the receiver's
own, times how much larger the whole map's errors are than it says (never less than one), and the squared residuals of
each pass, one a pass, as a receiver's errors last about a minute. The probability is Rayleigh's. Without a fix for 5 s
the trust is 0. Farther than 5 m from the route nothing is said.

**Consequences.** `strataslam_to_navmap` brings them to the NavCels as any other layer. What the quality of a place's
first pass said of the later ones could be checked on 50 fixes only, none of them in the open: 1 % said and 0 % seen
under 2 m (22 fixes), 35 % and 27 % (26). A cell takes the nearest pose's value, also through a wall. A map continued
without the receiver says 0 where that run went alone.

**Tests.** `test_gnss_quality.py`.

## ADR-0232 · What goes along with the robot can be left out of the odometry, when asked for

**Context.** On CARLA's Town04 motorway the live map jumped by up to 16 m when a loop closed. The LiDAR's odometry had
measured short: the cars around it went at its speed, and to the registration they are the world standing still. It is
what a group walking with a robot does to it in a corridor (ADR-0190). On KITTI's motorway (sequence 01), with little
traffic beside the car, there is none of it.

**Decision.** `sensors.lidar.drop_moving`, off by default. `MovingPoints` judges each scan once it is registered, by the
nearest point in each direction of 1 degree. It keeps one scan a metre of the last 15 m driven as a view. A point gets a vote for each view that saw past its place, one
against for each that saw something standing there, and one more for it when what was there in the scan before, as seen
from the sensor, moved (it goes along, and those in front hide it from the views). With more votes for than against it
moves. The points of the next scan at the same place as seen from the sensor are not registered nor kept in the local map;
the keyframes' clouds keep them. What moves otherwise (oncoming, across) is not told apart: it does not hold the pose back.
When over 40 % of a scan would move, the pose is wrong and nothing is taken out. A sensor that has not moved for 3 s takes
what is around it as standing (an elevator's doors, once closed).

The first version judged a scan before registering it, from the predicted pose. At a sharp corner (Town07) the prediction
was some degrees off, what stood there was taken out, and what was left agreed with the prediction: 4 degrees of heading
lost at once. It cost a quarter to a half more time a scan, too.

The votes against are for railings and panes, seen past from afar and in their place from near. Without them, the rule
took out the ones along the Summit XL's corridor, and a ramp of 1 m was no longer a floor of its own. Judging once a
metre was no cheaper, and lost the group walking with the robot (28 to 40 m off in the worst layouts).

**Evidence.** Town04 whole (16.6 km in 47 minutes, the LiDAR alone):

| | Error (RMS) | At most | Jumps over 1 m | The largest |
|---|---|---|---|---|
| Without the rule | 37.5 m | 147 m | 28 | 18.8 m |
| With it | 1.3 m | 2.9 m | 3 | 3.1 m |

Town06 whole (13.4 km of motorway) goes from 1.1 to 0.8 m, from 7.1 to 3.1 m at most and from 11 jumps over 1 m to 8,
the largest of 4.0 m before and 4.4 m now. Town07 whole (7.1 km of country roads, with little traffic) has nothing to
gain and loses nothing: 0.14 m without and 0.11 m with it, 0.6 m at most in both.

**Consequences.** It is an option because of what it costs: the LiDAR's part of a scan on one thread takes up to an eighth
longer with a car's LiDAR in a town, but two to three times as long with the Summit XL's 64 lines indoors, where nobody
goes along and it has nothing to give. Off, the maps are what they were. On, the Summit XL's recordings (E1-E4) keep their
floors and heights within 0.01 m; of its four ramps, two come out 0.3 m off. Stopping early on the points that stood the
scan before was cheaper, and lost the walking group in five layouts of 12.

A corridor of 60 m simulated with 8 people walking ahead, in 12 layouts (1.5, 2 and 2.7 m apart, from the start or joining
at 10 m, the pilasters at two phases): the worst error is 35.8 m without the rule and 2.6 m with it, on average, and 8.1 m
in the worst layout, where they hide one another all along.
ADR-0190's warning against the wheels stays.

**Tests.** `MovingPoints.*`, `LidarDegeneracy.AGroupWalkingWithTheRobotDoesNotHoldItBack`.

## ADR-0233 · An IMU tilted off its TF is told from the ground, and turned, at the first corner

> What was mapped before the corner is levelled with it since ADR-0274, and the odometry's frame since ADR-0279, which also
> turns the mounting at 3 to 3.5 deg, where the tilt was only said.

**Context.** ADR-0172 left an IMU mounted some degrees off its TF as a limitation: the turns alone read the tilt short,
because the odometry is held to the IMU's own up, and gravity against the floor alone also reads so on a ramp. Over 3 deg
the node only said it, after a minute at headings all round.

**Decision.** `MountingTilt` asks for both, once a second:

- *The up against the floor.* The IMU's up minus the floor's normal, in the base frame, is the tilt of the IMU, the same
  at every heading, plus the floor's own slope, which turns with the heading. Both are fitted by least squares, looks far
  from the fit weighing less. One corner tells them apart. A floor whose slope comes out over 0.3 of the tilt is not
  level enough to judge: a start on a ramp and then a level floor fits half of the ramp as each.
- *The turns.* Over at least 60 deg turned, the gyroscope's axis has to lean from the odometry's towards the same side,
  by at least 0.15 of that tilt and 0.5 deg. On a ramp wound round a column both turn about the same axis, and an
  accelerometer's offset does not tilt the gyroscope. In simulation an IMU on its TF leans 0.3 deg at most, and one 5 deg
  off 1.1 to 2.4 deg.

The tilt has to be over 3 deg by two sigmas of the fit. Without that, the GEODE stairwell alpha, whose IMU is on its TF,
read 3.0 deg over 27 looks at stairs, and 2.0 over a minute.

With `accel_bias: auto`, the IMU's mounting is turned by it, once, and what is left is measured again as
the accelerometer's (ADR-0074). With a depth camera and no LiDAR the floor is its depth's. The log gives the angles for
the TF: what was mapped before the corner stays tilted.

**Evidence.** *Simulated*, S06 with the IMU 5 deg off its TF in four walks, 3 m of stairs between two floors. Pitched
forwards or backwards (eight runs), the stairs come out 2.9 to 3.0 m high in seven and the trajectory's error is 0.3 to
1.3 m; without it, their floor changes were of -6.1 to 10.3 m and the errors of 1.8 to 3.1 m. Rolled (four runs), the
stairs were right before too, and the error goes from 0.2-0.3 to 0.04-0.2 m. Three of the twelve pass every criterion.
What is left is the first corridor, walked before the corner: it makes a floor too many in five.
*Recorded*, a Summit XL that goes out of a building and back, whose IMU's mounting is learnt from the motion and came out
8.4 deg tilted: turned, it stands upright on the base within 0.9 deg, as such an IMU is mounted, and the floor it was
turned on goes from a slope of 1.6 deg to 0.3. The GEODE stairwells alpha and beta are as they were, and the ISEC
sequence of NUFR-M3F takes no correction.

**Consequences.** The first corridor stays wrong: the log asks for the TF to be corrected and the run repeated. Holding
the floor changes until the first corner was tried and was no better: fewer floors too many, and larger errors.
`KnownCritical.C10AnImuFiveDegreesOffItsTfDrawsNoFalseFloor` stayed `WILL_FAIL` until ADR-0274. A tilt under 3 deg is still taken as the
accelerometer's.

**Tests.** `MountingTilt.*`, `Scenario.AnImuTiltedOffItsTfIsTurnedAtTheFirstCorner`.

## ADR-0234 · A GNSS fix holds the map only when it agrees with the one before

**Context.** On CARLA's Town04 motorway, with a receiver good to 0.5 m and one fix in fifty reflected 20 to 60 m off, the
car's place in `map` jumped 13 m and, 6 s later, 15 m back. One fix in five or so holds the map (ADR-0230), and that time
it was a reflected one, 21 m off, in a stretch where the odometry was in doubt: the robust kernel weighs a fix against
what the graph says, and there the graph says little.

**Decision.** Each fix is compared with the one received before (`FixStep`): both have to have moved alike by the
receiver and by the odometry, within 3 sigma of the two and a tenth of the distance. While the floor's heading on the
Earth is not known, only the distances are compared. A fix that does not agree holds nothing, and the next one that does
takes its turn. After a reflected fix the first right one is left out too.

**Evidence.** The same motorway whole (16.6 km), the LiDAR and the receiver:

| | Error (RMS) | At most | Jumps over 1 m | The largest |
|---|---|---|---|---|
| Every fix | 1.00 m | 6.6 m | 34 | 15.2 m |
| Those that agree with the one before | 0.92 m | 6.5 m | 22 | 9.6 m |

The jumps left are the LiDAR's own: the cars at its speed hold its odometry back until a loop closes or a fix corrects it.
The Summit XL's four recordings in and out of a building give the same map.

**Consequences.** A receiver that stays off for several fixes (a street between tall buildings) still holds the map, with
the uncertainty it says.

**Tests.** `FixStep.OnlyAFixItsNeighbourAgreesWithIsTaken`, `Georeference.ALoneFixOffDoesNotHoldTheMap`.

## ADR-0235 · A ramp is seen at any pace, and a gentle one by the IMU's tilt

**Context.** Two ramps were still one floor with the one they lead to (ADR-0162, ADR-0228): those driven at under 0.1
m/s, and those of under 2.5 %, or of 3 % with many stops. Simulated with 1 cm of noise in the odometry's height, a robot
at 5 cm/s never left the floor on a ramp of 5 %. Three things did the first. Whether the base stood was judged by the
second, and 5 cm/s is within 5 cm of standing. A transition was closed by force after 120 s without 0.3 m of climb, which
2.5 mm/s do not make. And the slope came from the two ends of its window, whose noise over a metre is that of a slope of
1.5 %. The second is a bound: an odometry that drifts climbs as a gentle ramp does. Its attitude is no witness, since the
two lean together: on a Summit XL (E2, no barometer) it saw a level corridor climb at 3.3 %, and the base tilted by as
much.

**Decision.** (1) The slope is judged on the path, a point every 5 cm, by a line fitted to all of them; the base stands
when it has added none for 1 s. (2) A climb goes on, without a barometer, while the path climbs or the base stands tilted
on it, however long it takes; and it ends after 2 s of calm that are also a metre, or a stop. (3) On a ground robot whose
IMU's heading is learned, a climb is one from 1.2 % on when the IMU's tilt along the way says the same slope over 5 m,
within half of it. The tilt is measured from its mean over the last 30 m on the floor, in the base's frame, so that
neither the IMU's own tilt nor the base's counts. Begun, it goes on from half that slope. (4) Under 2 % it may as well be
the ground outdoors, and is a change of floor only once it has climbed 2.2 m in one go. (5) A ramp
after such a slope is measured from its own foot, not from where the slope began: from where the odometry's climb alone
would have opened it, if it is by then half as steep again as the 5 m of way before.

**Evidence.** *Recorded*, the IMU of a Summit XL over 5 m of way: on level floors its tilt stays within 0.4 % (95 % of
the windows); in E2's corridor of 3.3 % it reads 0.0 %; on the ramps driven, 4.2 % for 3.9, 10.4 % for 10.7.
*Simulated*, a climb of 3 m measured within 0.3 m, of ten runs with that noise, at 5 cm/s / 25 cm/s / 1 m/s:

| Ramp | Before | Now, without an IMU | Now, with it |
|---|---|---|---|
| 1.5 % | 0 / 0 / 0 | 0 / 0 / 0 | 0 / 10 / 10 |
| 2.5 % | 0 / 0 / 0 | 0 / 0 / 0 | 8 / 10 / 10 |
| 2.5 %, stopping 5 s every 5 s | 0 / 0 / 0 | 0 / 0 / 0 | 10 / 10 / 10 |
| 3 % | 0 / 0 / 10 | 0 / 10 / 10 | 10 / 10 / 10 |
| 4 %, with those stops | 0 / 2 / 10 | 9 / 10 / 10 | 10 / 10 / 10 |
| 5 % | 0 / 10 / 10 | 10 / 10 / 10 | 10 / 10 / 10 |

A level floor whose odometry drifts by 1 to 2 % opens nothing, in 120 runs of each.

*On a robot*, with ADR-0236 to ADR-0238: a Summit XL's seven recordings of elevators, stairs and ramps, five of them with
and without the barometer, have the floors and the changes of floor they had, within 1 cm but for one ride (0.15 m, nearer
the 3.92 m measured); GEODE's two stairs with a reference, the same map to the centimetre. The Summit's ramps of 1 m and
3 m measure as before.

**Consequences.** Without an IMU, before its heading is learned (the first turns), or hand-held, whose tilt is the
hand's, a ramp under 3 % is still taken for drift. With it, one of 2 % with many stops is missed in some three runs of
ten at a walking pace, and in most of them at 5 cm/s. One of under 2 % that joins two floors less than 2.2 m apart is
taken for the ground's slope.

**Tests.** `FloorManager.ARampDrivenAtAFewCentimetresASecondIsOneFloorChange`,
`FloorManager.AGentleRampTheImuFeelsIsAFloorChange`,
`FloorManager.ACorridorTheOdometryClimbsAndTheImuDoesNotIsAFloor`,
`FloorManager.ASlopingPavementIsNoFloorChangeAndNoPartOfTheRampAfterIt`,
`FloorManager.ARampCountsFromItsOwnFootNotFromThePavementsBefore`.

## ADR-0236 · Between levels nearer than a storey, the place decides

**Context.** An arrival whose height could be either of two levels is a level of its own, and the place is not asked:
floors built alike look the same (ADR-0108). On a Summit XL's recording (down a ramp of 1.1 m and one of 3 m, and back
up both) the arrival on the middle level, 0.2 m from it, was known within 0.31 m, over a quarter of the 1.1 m to the
next; so was the last one. Five floors were mapped for three, each of the two seen again drawn twice, 0.2 m apart.

**Decision.** (1) Two floors built alike are a storey apart. Levels nearer than 2.2 m, with twice what their distance is
known to, are two places, and the walls tell them apart, compared as `strataslam fuse` compares floors (ADR-0031): those
seen from the last keyframes of the climb, at the height it ended, against each level's. It is the nearest of them if
60 % of those walls are its own, at one pose only, and half as many again as on any of the others. Otherwise, as before,
it is a level of its own. (2) A plateau under `plateau_min_change` (1 m) is a level where one is known, within a quarter
of the way there: the last ramp of that recording measured 1.02 m, 0.95 m without what the odometry crept.

**Evidence.** That recording has its three floors: -1.10, -3.06, +3.23 and +0.96 m, and 1.18 m and 4.28 m below the start
once fused. The walls seen on arriving are 76 % the middle level's, and 0 % the other's. The recordings of ADR-0235 with
floors a storey apart are as they were; so is another with the same two levels, crossed once.

**Tests.** `FloorManager.AnArrivalBetweenLevelsNearerThanAStoreyIsForThePlaceToDecide`,
`FloorManager.ALowRampBackToAKnownLevelReachesIt`; those of ADR-0108 as they were.

## ADR-0237 · A route driven back the other way is closed from where the graph puts it

**Context.** The scan context finds a place again from another heading if the scan sees all around. A robot's front LiDAR
sees 270 deg, its body behind it: driving back, it sees the half of each place that it did not see on the way out. On a
Summit XL's recording (two ramps down and back up) the middle level, crossed once each way, had no loop: its second pass
was mapped 0.9 m beside the first, and nothing in the graph said so.

**Decision.** When the scan context gives no loop, the nearest keyframe of the floor is tried: under 3 m in the plane,
facing more than 90 deg away, of the same session and over 30 s old, at most once every `loop_cooldown_keyframes`. It is
registered from where the graph puts the two, not from a match of descriptors, and has to pass what every loop passes:
fitness, residual, no rival place (ADR-0104), and the graph's consistency.

**Evidence.** On that recording the middle level has 9 loops, and its two passes are 1 to 3 cm apart on the open
part; 0.2 to 0.3 m are left on the ramp, whose keyframes are not searched. The recordings of ADR-0235 keep their floors.
In a long corridor the two half views share too little to be registered, and the loop is not taken: there the way back
stays as the odometry leaves it.

**Tests.** `LoopDrivenBack.ARouteDrivenBackTheOtherWayIsClosedOnTheWayOut`: with the scan context finding nothing, no loop
before; those on the way back now.

## ADR-0238 · Small slips of the scans in a row take the gyroscope's heading

**Context.** A registration that turns 10 deg further than the gyroscope in one scan is not believed (ADR-0080). One that
slips a few degrees a scan is, each time. At the end of a Summit XL's recording, in the curve into a round hall, the scans
turned 32 deg in 2 s; the gyroscope turned 15 and the wheels 16. Its last minute was mapped 16 deg turned, up to 3 m from
the first, and the graph refused the 319 loops that said so: they were that far from an odometry it had no reason to
doubt.

**Decision.** What the scans' headings add up to off the gyroscope's over the last 2 s is bounded too: 6 deg
(`gyro_slip_deg`) plus a quarter of what the gyroscope turned meanwhile (`gyro_slip_fraction`), room for its scale and for
the delays between the two in a turn. Past that, the scan takes the heading of 2 s before, turned by the gyroscope since,
and only its translation is registered, as after a snap of one scan. The bounds by an elevator's door (ADR-0220,
ADR-0222) are tighter and stay as they are.

**Evidence.** On that recording the two differ by 3.4 deg at most over 2 s in 20 minutes, but for that curve: 11 deg and
growing, where the bound acts once. The last minute's walls fall 1 to 2 cm from those of the first (0.4 m and turned
before), 85 % of their points within 15 cm (36 % before). The other recordings of
ADR-0235 keep their floors and changes of floor. GEODE's third stairs, where an Avia sees too little to say how far it
climbs and there is no reference, had two floors without this bound and three with it; four before
these ADRs.

**Tests.** `LidarFrontend.ScansThatSlipAFewDegreesEachTakeTheGyroscopesHeadingOnceTheyAddUp`: 20 deg slipped in a second
stay under 12; 4 deg stand.

## ADR-0239 · A climb made before a ride is a floor change of its own

**Context.** When the IMU accelerates as a cabin does while a transition of the odometry's is open, it takes it over, and
what the odometry had is taken for its drift: no floor change. On a hand-held recording it was a climb of two floors,
measured 6.28 m for 7.84. That is nearer half a storey than a whole number of them, so it waited to be walked on, as a
landing may be that high (ADR-0162); six seconds into the floor reached, the IMU began to send in bursts, its mean dipped
as a push does, and the climb was gone. The floor above was mapped as the basement's. Whether the dip came before the
climb closed or after it changed with the version and with 2 cm of `min_range`. The recording then ended in that ride,
which no height was known of, and a level 3 to 11 m down was made of it.

**Decision.** (1) A climb of a floor's height that had settled and only waited to be walked on when the
push began is closed as a floor change, at the level it reached; the rig may have been lowered since, by less than a
plateau's height. The ride, if it is one, opens from there. (2) A ride the IMU opened without a cabin's push (0.3 m/s)
ends when the rig is seen to have been put down or picked up: what it felt was that. (3) With `floor_height_prior`,
several storeys climbed at once may measure up to 22 % short, and a climb that arrives at no known level is matched to the
one that many storeys away, within a quarter of a storey. (4) A run that ends during a ride whose height the IMU's gaps
leave unknown by more than 2.2 m (ADR-0208) ends on the floor it was on, as one that ends before the brake does
(ADR-0152): nothing of another floor is mapped.

**Evidence.** The hand-held recording (office, two flights of stairs, an elevator to the basement, three more flights) with
four settings: without `floor_height_prior`, and with 3.92 m at three `min_range` 2 to 3 cm apart. Before: one of the four
right, one without the last climb, two with an elevator at the end that nobody took (-2.9 and -6.4 m). Now the four give
the same four floors and the same six changes, the last climb (6.28 to 7.16 m measured for 7.84) back at the first floor.

**Tests.** `FloorManager.AClimbMadeBeforeTheImuTakesOverIsAFloorChangeOfItsOwn`,
`FloorManager.ARideThePutDownOpenedEndsWithIt`, `FloorManager.AClimbMeasuredShortArrivesAtTheLevelItsStoreysReach`,
`FloorManager.ARideTheRunEndsUnmeasuredForTheImusGapsIsNoFloorChange`.

## ADR-0240 · The floor's reference left behind says nothing standing still, nor of the whole way

**Context.** Elevator-VIGS (16 hand-held recordings, three settings), run against the version before ADR-0235 to 0239, lost
an elevator ride of 12.7 m and a way down, and gained a level twice. The slope read from the path (ADR-0235) sees climbs the
odometry's noise makes, and moved each case over a limit it had been under by centimetres. (a) The last steps into a cabin
gained 0.17 m, a climb under way: the floor's reference waited for the walk to go on, and the IMU opens no ride with the
odometry's height over 0.15 m from it. (b) The odometry jumped 0.2 to 0.6 m in single scans all along a way down, and
ADR-0239 took no climb with jumps in it for one. (c) A scan that missed the ground half-way through a put-down ended the
hold of ADR-0150, 1.1 m down. (d) A ramp back up in two parts, 0.7 and 3.8 m: the first, too low to be a level, was taken
for drift, and the second fell 0.8 m short of the floor it reached.

**Decision.** (a) Standing (under 5 cm of path in a second), the reference's height does not keep the IMU from opening a
ride: what the odometry must not see is the push. (b) A settled climb is judged without its jumps: what is left of it has to
be a floor's height. (c) A put-down being held goes on through a scan without the ground, or with it up to 0.4 m off. (d) A
climb that arrives at no known level is measured again from where the robot arrived at the floor it left: a level known
there, within its tolerance, is the one reached. It never opens a level.

**Evidence.** The 48 runs, before ADR-0235, with ADR-0235 to 0239 and with this one: 0, 1 and 0 rides lost; 6, 7 and 5
with a third floor; 0.49, 0.77 and 0.47 m of height error on average. Only the LiDAR's `min_range` differs between the
settings.

**Tests.** `FloorManager.ARideStartsWithTheFloorsReferenceLeftBehindAtTheDoors`,
`FloorManager.AClimbMadeBeforeTheImuTakesOverIsAFloorChangeOfItsOwn` (with jumps),
`FloorManager.APutDownOnAPlateauOutlastsAScanThatMissesTheGround`,
`FloorManager.AClimbWhoseFootWasTakenForDriftIsBackOnItsFloor`.

## ADR-0241 · What the odometry drifted before a ride does not hide it

**Context.** Of eight runs of S06 with a tilted IMU, a camera and no barometer, the way back down of one was dropped: the
IMU had measured the ride at 3.02 m, but the odometry's height since the transition opened had to be under a share of it,
and the camera had drifted 1.81 m down on the way to the cabin. The drift became the change of floor. The version before
ADR-0235 did the same with another seed.

**Decision.** When the IMU takes over a transition the odometry had opened, the odometry's height is noted. What has to be
still for the ride to be the IMU's is the odometry from there on; what it gained before was gained on the floor left. A
climb of a floor's height made before the ride is still a change of floor of its own (ADR-0239).

**Evidence.** The last ride of the eight runs: 2.93 to 3.08 m for 3.0, one wrong before.

Two other simulations rested on one seed, right before ADR-0235 and wrong after it, with as many of the others the other
way round. They now run a seed that is right in both versions and wrong without the decision each one checks. S11 with a
loss up the stairs and neither IMU nor barometer is right with 5 seeds of 16 (4 before). S06 at the accelerometer's full
scale is up to 5 m off with other seeds, more than ADR-0187 says: the camera's odometry, on its own, drifts that far.

**Tests.** `FloorManager.ARideIsNotHiddenByTheDriftFromBeforeIt`, `Scenario.AnImuTiltedOffItsTfIsTurnedAtTheFirstCorner`.

## ADR-0242 · Several cameras: one pose of the robot from what all of them see

A profile had one RGB-D camera. Facing a bare wall, or in the dark, it lost the tracking while another camera of the same
robot had plenty to follow; and a corridor walked back was not recognized, as the camera saw it from the other end.

**Decision.** `sensors.camera.extra_cameras`: a list of `{rgb_topic, depth_topic, info_topic}`, each camera placed by the
TF of its depth images' `frame_id`.
- `CameraRig` (core) puts together the images of about one time: a frame of the primary waits until each camera speaking
  has one within a quarter of its period, at most until the primary's next, and takes the nearest of each within half a
  period (50 ms at most). No image is used twice. With the primary silent for three periods (at least 0.3 s) the first
  extra speaking leads.
- The tracker keeps one map of landmarks, in the odometry's frame, that all the cameras look for and add to: what the
  front one found, a side one follows after a turn. The pose is the base's: RANSAC on the matches of all of them, from
  the prediction and then from three measured points of any camera, refined on pixels and depths. Each camera is put
  where the base's motion had it when its own image was taken.
- A keyframe is asked for when what is followed falls under its share of the most followed since the last keyframe, not
  of what was followed at it: landmarks are added at a keyframe and seen after it. In a dark corridor, a person walking
  behind the robot held the pose back, and 1.2 s passed without a new landmark. With one camera the rule stays as it was.
- Each camera's view of a keyframe is a place of its own for the loops, compared with the views of every other, and
  colours the map. As many keyframes are verified as with one camera, each by its two views most alike.
- Only with `features: orb`. One camera runs the code it ran before: the simulator's maps are the same to the byte.

**Evidence.** A robot with four D455 (front, left, right, rear), no wheel odometry, cameras and IMU alone, against the
published trajectory. ATE RMSE:

| what the odometry uses | Indoor (lit, 104 s) | Dark (night, 169 s) |
|---|---|---|
| the front camera | 0.122 m, 2 losses | 7.01 m, 48 losses |
| left, right or rear, each alone | 6.14, 2.35, 1.76 m | 5.90, 6.22, 6.91 m |
| front and rear | 0.265 m, no loss | 11.2 m, 16 losses |
| the four | 0.042 m, no loss | 1.97 m, 3 losses |
| the LiDAR | 0.041 m | 0.078 m |
| the LiDAR, with the four for the loops | 0.041 m | 0.068 m |

The rear camera measures every stretch 5 % long: with the front one alone to hold it, it made the pair worse. In Dark the
first minute is within 0.1-0.3 m every 5 s; it comes out short later, with a person walking behind the robot and a glass
wall beside it. Four 30 Hz cameras take 9 ms a frame of the four with four threads, 13 with one, keypoints apart.

**Consequences.** Each camera costs the time of its keypoints and of its search of the map's landmarks, in threads of
their own unless `runtime.threads` is 1; the result does not depend on the threads. The depth clouds of all the cameras
are merged as if measured from the leading one, so the free space of a grid made from cameras starts at it. The saved map
holds the leading view's keypoints; the others' are not needed to load it.

**Tests.** `CameraRig.*`, `RigPose.*`, `RigTracker.*`, `RigFrontend.*`, `Rules.ExtraCamerasHaveTheirOwnTopics`,
`Scenario.SeveralCameras*`, `test_extra_cameras.py`, `test_doctor.py::test_an_extra_camera_*`.

## ADR-0243 · A start that speeds up does not pitch a robot levelled on the floor it sees

**Context.** One of the recordings of ADR-0242 starts as the robot drives off at about 1.3 m/s^2. The first frame's floor
levelled it within 0.3 deg. A second later the IMU's provisional vertical (ADR-0164), 9 deg off by that acceleration,
bounded the odometry and pitched it by 7 deg in one frame; it climbed 0.25 m in 5 s and opened a change of floor that
stayed open to the end. In the simulator, without vibration, the same start passed for a rest, and its vertical was
trusted at once.

**Decision.** For a ground robot:
- a start is no rest if the odometry moved more than 5 cm while the IMU settled;
- after a start levelled on the floor, a provisional vertical more than 3 deg from the odometry's does not bound it until
  they agree, for nine seconds at most (three of the loop's time constants). The most a provisional vertical was off
  without such an acceleration is 2.6 deg.

**Tests.** `Scenario.AStartThatSpeedsUpDoesNotPitchALevelledRobot` (5.6 deg of pitch without it, under 1.5 with it).

## ADR-0244 · An accelerometer at its full scale most of the time counts as silent

**Context.** ADR-0187 reads no force at the full scale. On a vibration that reaches it all the time (S06, 3 m/s^2 at
30 Hz cut at 11 m/s^2, a camera, no barometer) no ride is measured, and the map came out worse than with no IMU at all.
Over seeds 42-49 the two floors were drawn as one, or as three, or as two up to 5 m off; without the IMU, as two, every
time. Two things were left as if the force were read:
- the IMU counted as a height sensor sending all along: the loss of the tracking in the cabin was "no floor change", and
  the session was put back on the floor it had left;
- the vertical started from the samples between the peaks, which are what is left of a cut vibration and not the force.
  Leaned, it bounded the odometry, whose height drifted into ramps.

**Decision.** The accelerometer is blind when it is at its full scale for more than half of the last two seconds, the
time between two such samples under a tenth of a second apart counted in, and until that is under a quarter. While
blind:
- none of its force is read, the samples in its range neither;
- it does not count as a height sensor, as when it is silent (ADR-0100): a loss long enough for a ride opens a floor
  whose height is a guess, for the fusion or the anchors to place;
- a vertical that had not converged is dropped, and starts again once the force is read. One that had is carried by the
  gyroscope.
The log says when it starts and when it ends. A burst (an impact) leaves the IMU in use, as before.

And the time blind across a second loss, which decides whether a floor change could have gone unseen, counts from the
first of the session's keyframes made at one place (30 cm): one made in the cabin by the pose's noise cut a ride of 7 s
short of the 6 s a change takes (seed 48).

**Evidence.** The sixteen runs of S06 (seeds 42-49, the vibration along z and along every axis): two floors in
every one, every keyframe on its floor, and the upper floor at most 0.08 m off as published, as without the IMU. Before:
one floor in ten, three in one, and in five two, the upper one 1.8 to 5 m off. A run whose accelerometer never
reaches its full scale does not go through this code.

**Tests.** `SlamSystemRobustness.AnAccelerometerAtItsFullScaleMostOfTheTimeIsNoHeightSensor`,
`Scenario.AnAccelerometerAtItsFullScaleDrawsTheFloorsThatAreThere` (one floor, or metres off, without the decision).

## ADR-0245 · Several cameras: a depth measured short, a jump and a moment without matches do not carry the pose

**Context.** With cameras alone (ADR-0242), a robot driven in the dark beside a glass wall was 2 m off over 71 m of
path. Against the published trajectory:
- through the glass, the left camera measured what was 6 to 10 m away at 0.37 of its distance, and what was at 4 to 6 m
  at 0.54. With most of the matches, it drew the others along: 0.29 m/s where the robot made 0.46. Its landmarks,
  averaged with the pose they had bent, agreed with it, and it was the good cameras that seemed to measure long;
- a consensus of wrong matches moved the pose by 0.4 to 2 m from one frame to the next, eight times in the run;
- when nothing matched, with keypoints in sight, the pose stood still, and after two seconds the odometry started again
  there, 1.6 m behind the robot;
- in a floor that shone, it climbed 13 to 20 cm in 2 m along its own vertical, without its nose rising. The sum of it
  was at times taken for a ramp.

**Decision.** With several cameras:
- each landmark keeps the range it was measured at and from where. Once its parallax tells its distance (10 px), the
  ratio of the two goes to the record of the camera that measured it. A camera whose median ratio, over its last 60
  landmarks, is under 0.8 of the other cameras' gives only the landmarks whose own ratio is not, while there are enough
  left. It is the ratio to the others that tells, not to 1: with the pose bent, the one that bends it reads 1. And only
  the short side is doubted, which is how a glass or a mirror fails;
- the pose has to be where the body can be: from the velocity of the last four frames, 7.5 cm and 3 m/s times the
  frame's time, and the like for the turn. After the last refinement too, which could leave that reach by itself. With
  an external odometry it is that one's veto, as before;
- for a second at most, a frame without a pose goes on at that velocity and starts the local map again there;
- `platform: ground`: the base does not leave its floor plane by more than 1 cm and 3 % of the way over the last metre.
  A ramp is climbed with the nose up, and is not touched.

With one camera nothing changes: it has nothing to compare its depth with.

**Evidence.** The dark recording, four cameras: 0.67 m (1.28 at most) for 1.97 (4.45), one floor, no loss of the
tracking for three. The one with the lights on: 0.04 m, as before. Each part is needed: on a first version of the
three first, which gave 1.4 m, taking one out gave 6.5 m (the ratios), 2.6 (going on) and 2.0 (the reach). Without the
bound on the climb, some thresholds drew a second floor. With the ratio's threshold at 0.75 and 0.85, 0.72 and 0.71 m.

**Alternatives.** The IMU to tell a wrong velocity: the drag grew over twenty seconds, at 0.02 m/s^2, which no
accelerometer of a robot tells. A robust weight in the refinement: worse in three runs of three (0.72 to 0.91 m). A
tighter bound of the tilt by the IMU: no better.

**Tests.** `RigTracker.ACameraBehindAGlassDoesNotShortenTheWay` (0.5 m of 1.2 without the ratios),
`RigPose.NoFurtherFromTheGuessThanTheBodyCanBe`, `RigFrontend.GoesOnAsItWasGoingThroughAMomentWithoutMatches`,
`RigFrontend.OnTheGroundItDoesNotLeaveItsFloorPlane`.

## ADR-0246 · A landmark is averaged by the precision of each measurement

**Context.** With a camera alone, a gentle ramp (S13, S17: 2.9 degrees, 30 m) came out up to half a metre too high or too
low. The error is the drift of the pitch: what the translation adds is 6 cm at most. The local map's landmarks were the
plain mean of their first eight measurements. Driving forward, those are the farthest ones, whose depth is worth the
least (its noise grows with the square of the range), and the good ones from close never came in.

**Decision.** Each measurement has its covariance: the pixel's noise across the ray, the depth's along it, and 5 cm every
way for the camera's own place, which is not known better. A landmark is averaged by precision, over up to 30 of them.
The pose's refinement does not weigh the landmarks by theirs: it made no difference on the ramps, and with several
cameras the pose was lost while one of them was blind.

**Evidence.** The height along the ramp, odometry alone, 20 runs: 0.144 m rms before, 0.114 weighted. In S13 and S17, with
ADR-0247, the floors' height error is about half, and the error within a floor went from 28 and 32 mm to 23 and 28. The
four cameras in the dark (ADR-0245), four runs with 900 to 1050 keypoints: 0.74 m on average, for 0.85. Three hand-held
recordings with an OAK-D alone are as they were: the error per 3 m (p90) went from 0.35, 0.26 and 0.76 m to 0.34, 0.29
and 0.63, lost as often.

**Alternatives.** Without the camera's own 5 cm, the measurements from close were believed too much: the error within a
floor grew by 1 to 5 mm in nearly every run of every scenario with a camera (S01: 0.024 to 0.028 m). With 2 cm, half of
that. A plain mean of 30 does as well in the simulator and worse on the recordings. A longer local map, or to take the
floor for flat before and after the ramp: no better.

**Tests.** `Tracker.ALandmarkIsPlacedByItsBestMeasurements`.

## ADR-0247 · Few matches hold the pose when nearly all agree and the body can have moved so

**Context.** Close to a bare wall, as when turning on the landing of a ramp, the camera sees little: 29 matches, all of
them right, and the tracking was lost, because a pose asked for 30 inliers. It started again in a new session, and the
ramp's floors were not joined, or joined at the wrong height: every failure of S13 and S17 with a camera.

**Decision.** From 15 inliers a pose holds if they are 70 % of the matches and it is where the body can be from the
prediction (the reach of ADR-0245, now with one camera too). Not after a gap or a loss, when the prediction is worth
little, nor with an external odometry, which has its own veto. From 30, as before.

**Evidence.** S13 and S17, seeds 1001-1020: 39 of 40, for 36 in 1.3.0 (the other, 0.26 m for a bound of 0.25). The floors'
height error went from 0.117 to 0.072 m in S13 (0.186 at most, for 0.251), and from 0.154 to 0.076 in S17 (0.262, for
0.506). Without the reach, a real ramp got a
jump of 0.8 m from a handful of wrong matches that agreed.

**What it does not do.** A camera alone still does not map a real ramp outdoors: it sees too little within the reach of its
depth, and is lost many times (four ramps of 0.8 to 2.6 m, mostly not followed, before and after). That takes the wheel
odometry or a LiDAR.

**Tests.** `Tracker.FewMatchesHoldThePoseWhenTheyAgree`.

## ADR-0248 · A hand-held LiDAR tells the floor's slope by its walls

**Context.** A carried rig's odometry drifts by 2 to 6 cm of height a metre walked, as fast as a gentle ramp climbs. Without
a barometer, a level corridor became a ramp and a floor that is not there. A ground robot has its tilt to tell them
apart (ADR-0218); a carried one's tilt is the hand's, and the IMU's vertical is only known to about a degree.

**Decision.** A wall is plumb whether its floor is level or a ramp. At each LiDAR keyframe, the normals of the walls in
sight over the last 4 m give the vertical, and what the floor is off square to it is its slope. It uses neither the
odometry's attitude nor the IMU. Where the walls do not tell the vertical along the way (a bare corridor), it says nothing.
- If they say level over the last 4 m, the odometry's climb opens no transition and does not keep one open.
- If they say so over the last 10 m, what the odometry climbed beyond them is taken out of the height as it is walked.
- Not above a slope of 12 %: a stair's treads are level. Not with a barometer. Only on the hand-held platform.

**Evidence.** On level floors the slope adds up to 1 to 10 mm a metre, for 20 to 60 of the odometry. `main` and this, several
values of `min_range` each:

| Recording | Before | After |
|---|---|---|
| Hand-held, 4 floors, 8 runs: floors found | 6.1 on average, never 4 | 4.6 on average, 4 in three runs |
| Hand-held, another building, 8 runs: floors found | 3 to 5 | 3 in all |
| Elevator-VIGS, 16 sequences, 3 runs: mean and median error | 0.451 and 0.282 m | 0.457 and 0.266 m |
| Elevator-VIGS: runs with their 2 floors | 44 of 48 | 45 of 48 |

It takes 4 to 25 ms a keyframe on average by the LiDAR and the place (hand-held walks and Elevator-VIGS), and 45 with a
64-beam one outdoors (KITTI).

**What it does not do.** Station3 of Elevator-VIGS still gets a third floor. On one recording a climb came out 0.7 m
short: the LiDAR slipped on the landing, which the drift had hidden (ADR-0250).

**Alternatives.** To take the drift out over 4 m, as the first test does: it ate 0.2 to 0.6 m of a real ramp of 4.6 m, in
eight runs of eight.

**Tests.** `FloorSlope.*`, `FloorManager.ACorridorItsWallsSayIsLevelIsNoRamp`,
`FloorManager.StairsAfterADriftingCorridorMeasureTheirOwnHeight`,
`FloorManager.ATransitionOpenedByAPushAndWalkedLevelIsNoRamp`, `FloorManager.AGentleRampItsWallsSeeIsAFloorChange`.

## ADR-0249 · A ride of the IMU's that is walked, contradicted or never braked is no ride

**Context.** Without a barometer, a ride is the double integral of the accelerometer from its push to its brake. A hand's
movement opens rides too, and some were never dropped. One whose push stayed under a cabin's (0.3 m/s) was held open
through 118 m of walking and closed as -277 m. Another, opened by a jolt at the head of the stairs, was still open when
the recording ended: -13.7 m, in place of the 6.9 m climbed. The rule that drops an unbraked ride at the end (ADR-0152) did
not count when the last sample fell in a gap of the IMU.

**Decision.**
- 30 m walked end a ride whatever its push: no cabin is that long.
- A ride against a storey that the odometry, tracking, climbs or descends meanwhile is no ride.
- A ride not braked when the run ends is dropped, in a gap of the IMU too. If the odometry climbed a storey within the
  same transition, that is the floor change.

**Evidence.** Eight runs of the recording: three had a ride of more than 10 m, and now none does. Elevator-VIGS, all real
rides, is the same to the centimetre.

**What it does not do.** A short false ride, of 1.5 to 2 m, could still pass for a floor (ADR-0252).

**Tests.** `FloorManager.ARideThatNeverHadACabinsPushIsEndedByAWalkLongerThanACabin`,
`FloorManager.ARideAgainstTheStoreyTheOdometryClimbsIsNoRide`,
`FloorManager.AnUnbrakedRideTheRunEndsInAnImuGapIsNoRideAndKeepsTheStairsBeforeIt`.

## ADR-0250 · A LiDAR scan that jumps is registered again to what is near

**Context.** From a stair's landing, a hand-held LiDAR sees at once a flight that is not in the map. Its points matched
the flight below, up to 1.5 m away, and pulled the pose down 0.88 m in 0.1 s. The climb then read 2.9 to 3.2 m of 3.9.

**Decision.** A registration that leaves its prediction by more than the platform can accelerate in a scan (0.3 m at 10
Hz) is repeated, turned as the gyroscope measured and moving only its position, with the points matched within 0.4 m.
The second is kept if clearly more of the scan's points lie on the map's surfaces (71 % against 48 % in that case).
Without a gyroscope it is not repeated.

**Evidence.** The climb now reads 3.8 to 3.95 m and the way down 3.7 to 3.8, in five runs. Elevator-VIGS, 48 runs: a
mean error of 0.462 m, and 0.457 without this; the difference is a tenth of what one run differs from another. The
Summit's floor changes are the same.

**Alternatives.** To let the near points turn the scan too: they turned it by degrees, and Elevator-VIGS lost its two
floors in 7 runs of 42 (3 without this). On the simulator's stairs, without a gyroscope, the map tilted. To keep the
turn of the scan before: it was 3 degrees off on the landing, and the climb read 2.9 to 3.1 m again.

**Tests.** `LidarFrontend.AScanThatSeesWhatTheMapHasNotDoesNotJumpToIt`.

## ADR-0251 · Lost without a gyroscope, a hand-held LiDAR restarts level

**Context.** In one recording the IMU goes silent after 177 of 473 s. The bearer then rides an elevator whose cabin is
nearer than `min_range`, and the odometry is lost. It restarted at the attitude from before the loss, while the hand had
turned the rig meanwhile. The map went on 17 to 35 degrees tilted, and level corridors read as climbs of up to 75 m. An
old IMU sample was also taken for the present gravity.

**Decision.** A gyroscope covers a loss only if its samples reach its end: one gone silent read as a body that had not
turned. Without one, a hand-held LiDAR restarts with the floor it sees as its level, sought up to 40 degrees off, and
waits up to 10 s for one to be in sight. An IMU silent for half a second says nothing of the gravity.

**Evidence.** Five runs of the recording: the restart is level in all (within 1 degree of the floor it sees). The false
climbs of up to 75 m are gone, and three runs read a plausible walk: some 8 m up, 3 to 4 down, 4 up.

**What it does not do.** In the other two runs the attitude drifts later, on the stairs, with no IMU to hold it, and
they descend some 14 m that were not. A ride with neither IMU, barometer nor tracking is not measured by anything: its
floor is placed by what is walked after it.

**Tests.** `LidarLoss.CarriedByHandWithoutAnImuItGoesOnLevelByTheFloorInSight`.

## ADR-0252 · A ride that is walked through is no ride

**Context.** A cabin that starts gently is found back from its brake: an opposite push is looked for in the
accelerometer's history. The means of a walk sway both ways, and two of them answered each other. A walk on one floor
gained a floor 1.6 m below.

**Decision.** Whoever rides a cabin stands in it. If steps jolt the rig in most of the seconds from that push to that
brake, there is no ride.

**Evidence.** The steps spread the acceleration by 1.4 to 2.1 m/s^2 in that walk, and a real ride in the same recording
by 0.05 to 0.38. The recording has its 4 floors in the three runs. Of 200 simulated walks, 6 gained a floor before and
none does now. Elevator-VIGS, all real rides, is the same to the centimetre.

**Tests.** `FloorManager.APushAndABrakeWalkedThroughAreNoRide`.

## ADR-0253 · Without an IMU, a hand-held LiDAR is held upright by the walls

**Context.** The IMU's gravity bounds a LiDAR's roll and pitch. Without one, or once it goes silent (ADR-0251), nothing
does. In two of five runs of a recorded walk the odometry leaned some 3 degrees on a flight of stairs, and the level
corridors after it went down 14 m that were not. The walls told the vertical all along (ADR-0248).

**Decision.** At each keyframe of a hand-held LiDAR without a working IMU, the odometry's frame is turned about the body
until the walls of the last 4 m stand plumb, by a degree a keyframe at most and only from half a degree on. The walls
count if they stand both ways (one way at least 5 % of the other), if 45 % of the upright normals agree each way, and if
the floor is in sight. The local map turns with it, so the registration goes on as it was.

**Alternatives.** Turning from one degree on left the runs further apart (9.5 to 13.1 m at the end) and KITTI worse
(0.63 m). Without asking the walls to agree, hedges and cars took KITTI from 0.41 to 0.46 m. Without asking it each way,
four odd corners at the brow of a ramp leaned an exact odometry by 3 degrees. On a stair, where the scans slip on the
treads, turning the map lost two simulated climbs: hence the floor in sight.

**Evidence.** Height at the end of the walk, whose IMU goes silent after 177 s, in five runs that differ in `min_range`:

| | before | this |
|---|---|---|
| The walk whose IMU goes silent | 0.6, -1.9, 11.8, 15.5 and 13.0 m | 12.0, 11.7, 12.4, 13.3 and 12.3 m |
| Another walk with its IMU ignored, 2 runs | 13.7 and 12.3 m | 8.6 and 9.6 m |

In the second, the floor it comes back to is 0.5 m off the start, and the last flight still opens a level too many. KITTI
is the same to the millimetre.

**What it does not do.** Outdoors, on the stairs themselves and in a bare corridor nothing holds the tilt. The height
the odometry had lost by then is not given back.

**Tests.** `LidarWalls.WithoutAnImuTheyHoldTheVertical`, `FloorSlope.UpIsWhereTheWallsStand`.

## ADR-0254 · A height held in a narrow stairwell is no plateau left

**Context.** A plateau of a climb that the odometry leaves the other way is a floor of its own, once it was kept
`settle_s`. In a narrow stairwell a LiDAR does not see the height, which is held where it was (`vertical_observed` false).
On a recorded walk with the IMU off, a half landing was held 5 s, the odometry slipped down as it came out of it, and a
level that is not there was closed at half a flight.

**Decision.** That time counts only while the odometry sees the height.

**Evidence.** The end of that walk, with the IMU off: a level at the half landing in one run of two, and in none of 16.

**Tests.** `FloorManager.AHeightHeldInANarrowStairwellIsNoPlateauLeft`.

## ADR-0255 · Scans that come seconds late are not on another clock

**Context.** Each frame takes the IMU's samples up to its own stamp (ADR-0198), except from an IMU over 2 s ahead of it,
which was taken for one on another clock: the frame had them all. In the last minute of a recorded walk the scans were
written in bursts, up to 3 s late. The first scan of a burst took 3 s of IMU and those after it had none. The walk was
measured as an elevator ride, the stairs climbed just before it were dropped, and the IMU, which had no gap, was said to
be without data 13 times. The same can happen live, with a driver or a network that stalls.

**Decision.** Once a frame has come with the IMU less than 2 s ahead, the two are on one clock: a late frame takes the
samples up to its stamp. The IMU is taken as it comes only if no frame ever came so, or if its oldest sample waiting is
over 2 s ahead too (its clock jumped). An IMU or a barometer whose samples have reached the frame's stamp is not silent,
though none came since the frame before.

**Evidence.** That walk, in eight runs that differ in `min_range`:

| | before | this |
|---|---|---|
| Warnings of an IMU without data | 13 a run | none |
| The last climb lost to a ride that was not | 3 runs of 8 | none |
| Every floor right to the end | 2 runs of 8 | 4 of 8 |

In three of the others the last climb comes out 0.5 to 1.5 m short, and in the fourth the first way down 0.9 m: the floor
it returns to is taken for a new one. Of 69 recordings looked at, no other has scans this late.

**Tests.** `ElevatorRide.ScansThatComeSecondsLateAreNoImuOnAnotherClock`.

## ADR-0256 · The walls' patches are taken once

**Context.** The floor's slope against the walls (ADR-0248) looked at the points of the last five keyframes at each one,
though four had been looked at before. It took 32 ms a keyframe with a 64-beam LiDAR.

**Decision.** The flat patches of a view, their place and their normal, are found when it comes and kept with it. While
there are fewer than five views the older ones are taken again, as the points of the new one fill them in.

**Alternatives.** At most 20 000 points a keyframe changed which walls were seen. The same result to the bit, with a
faster search, saved a fifth.

**Evidence.** KITTI's error is the same to the tenth of a millimetre. Time a keyframe, on average, on one thread:

| Recording | Before | This |
|---|---|---|
| KITTI, 64 beams, outdoors | 32.5 ms | 9.2 ms |
| Elevator-VIGS, Campus1 | 16.8 ms | 4.4 ms |
| Hand-held walk, 2026-11-10 | 10.0 ms | 2.6 ms |
| Hand-held walk, 2026-11-17 | 9.7 ms | 2.5 ms |

A KITTI scan takes 55 to 57 ms for 66 to 72.

**Tests.** `FloorSlope.*`.

## ADR-0257 · A late scan is given the IMU of its own moment

**Context.** Where a scan does not see the floor, its height is the IMU's (ADR-0132). At the end of the walk of ADR-0255
the rig is taken into an office and put on a table, 0.24 m lower by its IMU, and the odometry went down 0.9 to 1.2 m. Its
scans come 3 s late, in bursts. The IMU's last 600 samples are kept, 2.4 s of that one: a late scan found none of its
own, and the height was the registration's. The vertical it was held to was the IMU's at its last sample, 3 s later, with
the rig tilted by 20 deg in between.

**Decision.** The samples that no frame has reached yet are kept, up to 10 s of them. For a frame more than 0.7 s behind
the IMU, the vertical is turned back to the frame's moment by the gyroscope, and what is read at rest is read there. Less
than that is the sensors' own delays: nothing changes.

**Evidence.** The end of that walk, in six runs that differ in `min_range`: put on the table, the rig went down 0.9 to
1.2 m in four of them, and goes down 0.22 to 0.39 m in all six. The other hand-held walks, Elevator-VIGS, the Summit's
recordings and GEODE's stairs, whose scans are not late, give the same results.

**Tests.** `ElevatorRide.ScansThatComeSecondsLateTakeTheirHeightFromTheImuOfTheirMoment` fails without either half.

## ADR-0258 · A climb through a narrow stair counts whole

**Context.** In a confined space the odometry tracks the cabin, and the height is held until the scans are out of it
(ADR-0060). A stair can be as narrow as a cabin. On the walk of ADR-0255 the scans of a landing and of the flight after
it were taken for a cabin's for 7 s, and the 1.2 to 1.6 m climbed in them were lost: 8.4 m by the odometry were a climb
of 6.7, which ended on a floor that is not there.

**Decision.** A hand-held rig is on a stair, not in a cabin, once it has gone over 2 m from where the space began, its
height by over a quarter of that, and no ride was felt. Its height then counts from the beginning of the space. What
the odometry does while no scan comes was not walked, and does not count.

**Alternatives.** The odometry's change of height alone: beside a real cabin, in a narrow corridor, it was 0.5 m off in
4.6 m walked, by the ground truth.

**Evidence.** That walk, in eight runs that differ in `min_range`, with ADR-0257:

| | before | this |
|---|---|---|
| The last climb | 5.4 to 7.2 m | 7.9 to 8.6 m |
| Every floor right to the end | 4 runs of 8 | 6 of 8 |

In the other two the first way down comes out 0.9 m short, and the floor it returns to is taken for a new one. Three
other hand-held walks and the 16 real recordings of Elevator-VIGS, with its rides in cabins, give the same results.

**Tests.** `FloorManager.AClimbThroughANarrowStairIsAllCounted`,
`FloorManager.AJumpOverAGapInANarrowSpaceIsNoClimb`,
`FloorManager.WhatTheOdometryDriftsInACabinWalkedThroughIsNoClimb`.

## ADR-0259 · The IMU too asks for a second registration

**Context.** A scan that comes into sight of what the map has not is registered again to what is near, once it leaves its
prediction by more than a body can move (ADR-0250), 0.3 m at 10 Hz. On the landing of that record, in two runs of eight,
the scan went up 0.22 m, and the ones after it 0.4 more, while the bearer walked down. The way down read 2.9 m of 3.8,
and the floor it returns to was taken for a new one.

**Decision.** The scan is registered again too when its height is over 0.15 m from the one the IMU carries from the last
second (ADR-0132), if that second's scans lie within 0.03 m of it (RMS). As before, the second registration is kept only
if clearly more of the scan's points lie on the map.

**Alternatives.** The IMU's height in place of the scan's: its offset and the tilt's error would go into every height,
and the scan has the last word on where it is. A bound of 0.1 or 0.2 m gives the same way down; 0.1 asks three times as
often, for nothing. Asking wherever the heights had been: in a stairwell seen by 16 beams (GEODE's Stairs_Alpha) they
jump by 0.2 to 0.8 m from scan to scan, the IMU's height is made of them, and the way down read up to 1.7 m shorter, or
was not told at all in two runs of eight.

**Evidence.** The record of ADR-0250 at eight `min_range`: the first way down, 2.84 to 3.94 m, reads 3.77 to 4.01, and
the floors are right in eight runs, not six. The three other hand-held walks keep their floors, and one run of another
loses one it had invented. The 12 runs of the Summit are the same. GEODE's three stairwells, 22 runs: Alpha and Beta keep
their floors and, but for a few decimetres in five runs, their heights; Gamma, which has no reference and already climbs
30 m in some runs, returns to its first floor in four of eight, not five. Elevator-VIGS, 48 runs: five change, and one,
Residential3, goes from 0.80 to 1.73 m; over nine settings of that recording two change, one for the worse and one for
the better.

**Tests.** `LidarFrontend.AScanThatSeesWhatTheMapHasNotDoesNotJumpToIt`.

## ADR-0260 · A profile written from a recording

**Context.** The profile is the first thing a new user writes, and the topics, the frames and which of two IMUs will do are
where it goes wrong. All of it is in a recording. The web form (`profile_builder.mjs`) asks for it instead.

**Decision.** `strataslam profile` reads the first seconds of a rosbag2, or listens to the live robot, and writes the
profile. It takes a sensor only if it can be used (its rate, its units, its transform to the base), and says why it leaves
the others out. It asks what no message says: what carries the sensors and what the place is like. Then it runs the
doctor's checks on what it read. It writes the same YAML as the form, and a test holds them together.

**Alternatives.** Reading the recording in the web page: large files, and messages of types the page would have to
know; ROS 2 is there already on the computer that maps. Measuring `min_range` from the points that go along with the
robot: a recording starts standing still, when everything does.

**Evidence.** Eleven recordings (Summit, Tiago, two hand-held rigs, NUFR-M3F, GEODE, VBR, Odyssey, a rig with four cameras),
in 1 to 3 s each: the core accepts the eleven profiles. Maps made with four of them as they were written: a Summit's two
elevator rides read 2.77 and 3.54 m, as with the profile tuned by hand; a walk up a storey, 4.0 m; and two recordings of
one floor stay on one.

**Tests.** `strataslam_tools/tests/test_profile_maker.py`.

## ADR-0261 · A gyroscope that reads every turn short

**Context.** Where the LiDAR's own turn cannot be trusted, in a cabin or a stairwell as narrow, the heading is the
gyroscope's. The gyroscope of a legged robot (GrandTour's ANYmal, three recordings) reads 10 % short on its three axes,
against the robot's own odometry and against the LiDAR. Its map bent by 10 to 35 degrees at each narrow stairwell, and
the plan ended up to 7 m off. Its bias was estimated already, its scale taken for right.

**Decision.** `GyroScale` compares, over stretches of 20 degrees of net turn, the gyroscope with what the registration
alone measured, along the axis of each: only what both leave off right counts. The median of eight stretches or more, off
by over 3 % beyond three times its error, puts the rates right from there on, with a warning, and follows the stretches
that come. `calibration.yaml` keeps the factor. A stretch where the two are over a quarter apart is the registration's
error and does not count. Only a LiDAR does this: a camera's turn is as good as its focal length.

**Alternatives.** Not giving the heading to the gyroscope in a stairwell, told from a cabin by the distance walked or
climbed: no rule told them apart in every recording, and in the cabins of Elevator-VIGS the LiDAR's turn is 20 to 90
degrees wrong while more of its points lie on the map. The slope of all the motion, second by second, instead of net
turns: the registration smooths a hand's sway, and it called 7 of the 16 gyroscopes of Elevator-VIGS 3 to 7 % long; the
reference trajectory puts them within 0.15 %. A key of the profile: whoever has such a gyroscope does not know it.

**Limits.** It takes a minute or so of walking with turns; what was mapped before stays as it was. A backup IMU is taken
to read as the first. The heights of a legged robot on stairs are not this one's matter: they change either way.

**Evidence.** The three recordings with `platform: ground`, at three `min_range`, against a total station. The plan's error
(RMS) goes from 6.56 to 0.45 m, from 0.97 to 0.10, and stays at 0.14 where no stairwell is narrow; the height's, from
1.22 to 0.75 m, from 0.27 to 0.56 and from 0.32 to 0.38. The factor learned is 1.10 to 1.15 at first. It is learned in no
other recording: 16 of Elevator-VIGS, 10 of the Summit and GEODE and four hand-held walks keep their floors, keyframes
and heights.

**Tests.** `GyroScale.*`, `ImuMount.AGyroscopeThatReadsShortIsPutRightBeforeACabinNeedsIt`,
`ImuMount.TheTurnsPairedBeforeTheScaleArePutRightToo`, `RideHeading.RatesPutRightOnTheWayAreOneRecord`.

## ADR-0262 · A confined space is seen by a whole sweep

**Context.** A scan whose points are all near is a cabin's, and its turn is the gyroscope's. A Livox Mid-360 at 20 Hz sends
half a sweep in each scan: on a legged robot (a Go2) the half that looks at the floor is all near in an open hall, and
the space was "confined" at every other scan.

**Decision.** A confined space is entered once every scan of the last 0.09 s is near. At 10 Hz that is the scan alone, as
before; leaving one does not change.

**Alternatives.** Two scans in a row at any rate: a cabin entered at 10 Hz would be known a scan later.

**Evidence.** JEPLO's Long_Stairs, at three `min_range`: with `platform: ground` the plan's error goes from 0.04 to 0.02 m;
with `handheld` from 3.00 to 0.02, and the third floor it invented is gone. The 30 recordings above are the same.

**Tests.** `LidarFrontend.HalfASweepThatSeesOnlyWhatIsNearIsNoConfinedSpace`.

## ADR-0263 · A ride has a cabin's push, clear of steps

**Context.** With `platform: handheld` an IMU without a barometer measures the rides that the odometry does not see. On a
legged robot (GrandTour's ANYmal) its steps opened such rides, and what they left in the speed was integrated through the
minute it then stood: rides of -1.7, -7.3 and -5.5 m in two recordings without an elevator, with their floors.

**Decision.** The height of a ride counts only if it holds a cabin's push or its brake: 0.3 m/s gained at once, with no
second of it jolted by steps. Steps take the acceleration up and down several times in a second, and a cabin once.

**Alternatives.** No ride if steps jolted most of it: a real ride of a hand-held recording was lost, 2.9 m that became a
stair of -12.4, because the person had walked for 28 s before the cabin left. The same over the seconds that moved the
rig, or a push of 0.3 m/s in all: the walk before the ride counts too.

**Limits.** Steps can still gain that at once by chance. With `platform: ground`, the one for a robot with legs, no ride is
taken from the IMU against what the odometry drives, and none was invented.

**Evidence.** The two recordings have no invented ride left; the height's error (RMS, against the total station) goes from
8.1 to 0.8 m in one and stays at 2.2 in the other. Every real ride stays: the 16 recordings of Elevator-VIGS, 10 of the
Summit and GEODE and four hand-held walks are the same.

**Tests.** `FloorManager.AFewStepsAndALongStandAreNoRide`: of 240 simulated walks with stands, 147 gained a floor before and 10
do now.

## ADR-0264 · A robot climbs a narrow stair too

**Context.** In a space as narrow as a cabin the height is held, and what is climbed in a stair as narrow was lost;
ADR-0258 counts it on a hand-held rig. A robot with legs climbs the same stairs: the ANYmal of GrandTour's ARC-3 went up
or down 5 m in four such stretches, and three of its flights came out 1 to 3 m short. In one of them its steps opened a
ride, and a space where a ride was felt stayed a cabin although the ride was then told to be none: 2.2 m.

**Decision.** ADR-0258 holds on every platform but an aerial one. A ride told to be none leaves the space as if it had not
been felt.

**Limits.** What the registration itself measures short stays so: up to a quarter of some of the ANYmal's flights, with 16
beams, while the flights of a Go2 are right to 0.1 m. ADR-0265 takes it from the robot's odometry.

**Evidence.** With `platform: ground`, against a total station and against the robot's own LiDAR and inertial odometry:

| | before | this |
|---|---|---|
| ARC-3, height (RMS) | 1.24 and 0.94 m | 0.69 and 0.65 |
| ARC-3, plan (RMS) | 0.29 and 0.44 m | 0.14 and 0.16 |
| ARC-3, floors, of 4 | 3, one of them two real ones | 5, the first one twice |
| CON-3, height (RMS) | 0.45 and 0.77 m | 0.64 and 0.88 |
| CON-3, floors, of 2 | 3 | 2 |

SPX-1 and the Go2's recording stay as they were. So do the 16 Elevator-VIGS walks, the ten Summit XL and GEODE
recordings and four hand-held walks. The 694 core tests and the 102 simulated ones pass.

**Tests.** `FloorManager.AClimbThroughANarrowStairIsAllCounted`,
`FloorManager.AClimbThroughANarrowStairCountsAfterARideThatWasNone`.

## ADR-0265 · On stairs, a legged robot's own odometry measures the climb

**Context.** The scans of an ANYmal with 16 beams measured some flights up to a quarter short, by an amount that changed
with every setting, while the odometry of its legs, which steps on every tread, was within 3 % of each. Neither the robot's
body in the scan, the deskew, the inertial unit nor the bound of the tilt explained it.

**Decision.** With `external_odometry` and `prior: true`, while that odometry climbs or goes down as on stairs over the last
second (0.1 m/s, and a fifth of the way walked) and the base is tilted by over 10 degrees, the height of each scan is the
previous one's plus the climb of that odometry. The rest of the pose is the registration's. A ramp of a building is under
that tilt. Wheel odometry is in the plane and never climbs, so nothing changes with it.

**Not done.** Gentler slopes. That odometry measures a ramp of 5 % better than the scans do (2.4 m down for the 2.2 of the
reference, the map 1.8), but on ramps and landings it makes the maps worse. Three rules (over 4 degrees and 8 %, over 1.5
degrees and 4 %, and over 4 % with any tilt), nine runs each: 0.22 to 0.26 m of error against the total station instead of
0.19, and CON-3's landings became levels in two or three runs of each. A first descent of ARC-3, by a ramp, stays 0.45 m
short.

**Evidence.** The three ANYmal recordings of GrandTour with `platform: ground`, each with the LiDAR's minimum range as it is,
5 and 10 cm longer (nine runs), with ADR-0266: the error of the height (RMS), mean of the three, against the total station and
against the dataset's LiDAR and inertial odometry (DLIO, which drifts by some 0.3 m itself):

| | before | this |
|---|---|---|
| SPX-1 | 0.38 and 0.42 m | 0.15 and 0.24 |
| CON-3 | 0.30 and 0.74 m | 0.12 and 0.41 |
| ARC-3 | 0.72 and 0.65 m | 0.32 and 0.33 |

The Go2's recording has no such odometry and stays as it was.

**Tests.** `LidarFrontend.OnStairsALeggedRobotsOwnOdometryMeasuresTheClimb`, `LidarFrontend.OffStairsTheClimbIsTheScans`.

## ADR-0266 · A floor reached again takes the height of the place the robot comes back to

**Context.** ADR-0092 puts the robot that comes back to a floor at the height of the floor's first keyframe. A floor is not
flat: in GrandTour's CON-3 the ANYmal leaves the ground floor 1 m over where it started, up a few steps, comes back by the
same stairs, and was put on the lower part: 1 m too low for the rest of the run, with the loop closures there refused.

**Decision.** Of the keyframes of the climb, from the last to the first, the one that passes within 1 m in plan of a
keyframe the floor already has, under 1.5 m from it in height (more is another flight over the same place), gives the
height. With none, the floor's first keyframe does, as before.

**Limits.** A robot that comes back through a part of the floor it has never seen opens a level of its own if the heights do
not agree: at the end of ARC-3 it does, 6 m from its start. Nothing measures there that it is the same floor;
`strataslam fuse` proposes it, to be confirmed with `same_level`.

**Evidence.** On the ANYmal alone, over ADR-0265: CON-3 from 0.47 to 0.12 m against the total station, ARC-3 the same against
it and 0.37 to 0.33 m against DLIO. Of the 16 Elevator-VIGS walks one changes (Office4, 0.43 to 0.37 m), of the ten Summit XL
and GEODE recordings one (E4b, its top floor 0.04 m lower), the four hand-held ones none. The 698 core tests and the 102
simulated ones pass.

**Tests.** `FloorRevisit.AFloorReachedAgainTakesTheHeightOfThePlaceItComesBackTo`.

## ADR-0267 · A floor is left from the height of the place the robot came back to

**Context.** What a floor change measures is added to the level of the floor left. On coming back to a floor over a part of
it that is above its level (ADR-0266), that is not where the robot stands: in one of three runs of CON-3 the ANYmal came
back 0.6 m over the ground floor's level, went down 1.1 m of steps to where it had started, and that opened a third level.

**Decision.** The floor manager is told how far over the level the place it came back to is. A height that reaches no known
level is then also measured from there, and when it reaches the level of the floor itself the robot has not left it.

**Not done.** The height of a floor first reached from such a part is still counted from the level: no recording has one.

**Evidence.** CON-3 has its two floors in the three runs, 0.04 m of height error against the total station instead of 0.12 in
the one that changes. The Elevator-VIGS, Summit XL, GEODE and hand-held recordings stay as with ADR-0266. The 699 core tests
and the 102 simulated ones pass.

**Tests.** `FloorManager.GoingDownFromTheUpperPartOfAFloorToItsLevelIsNoNewLevel`.

## ADR-0268 · One wrong stamp of the IMU does not stop its use

**Context.** After one sample stamped some seconds in the future (a driver that starts before its clock is set), the
gyroscope's turn was not read again until the clock got to that stamp, and after a clock set back, until it got to the old
time. The LiDAR of the simulated S02 then went without the gyroscope for those seconds: 5.8 to 8.9 m of trajectory error
instead of 0.02 (re-audit FUS-13).

**Decision.** The stamps of the IMU go through the same watch as the other sensors': a jump ahead is held until the next
sample tells whether the clock moved or the stamp was wrong. A clock that is set back starts the record of the gyroscope and
of the accelerations again.

**Evidence.** S02 with one stamp 3 to 10 s ahead: 0.014 m, as without it.

**Tests.** `SlamSystemRobustness.AnImuSampleOfTheFutureLosesThatOneAlone`, `SlamSystemRobustness.AnImuWhoseClockIsSetBackGoesOn`.

## ADR-0269 · An IMU in which no gravity is found is said, and its silence is no evidence

**Context.** The gravity tracker starts from the first sample whose force is within a tenth of g of gravity. A strong
horizontal vibration (8 to 9 m/s²) leaves none. Nothing measured a ride then, and a tracking loss in the cabin was taken for
no floor change, because "the IMU saw nothing": two floors merged, 38 false loops, no word about the IMU (re-audit FUS-05).

**Decision.** After 5 s without gravity it is said, once, with what to do about it. Until it is found, the IMU does not count
as a sensor that would have seen a floor change.

**Tests.** `SlamSystemRobustness.AnImuThatShowsNoGravityIsSaid`.

## ADR-0270 · What a ride's height is known to depends on time and on the noise

**Context.** Three measures were counted in samples or in none. The barometer's reference on a floor moved 2 % a sample: at
a camera's 30 Hz it followed a cabin at 0.25 m/s, and the ride was never seen (re-audit MULTI-07). A ride measured by the IMU
alone was said to be known to 0.20 m whatever its length (MULTI-09) and whatever the vibration (MULTI-08).

**Decision.** The barometer's reference follows with the same 5 s as the altitude's. The height of a ride by the IMU has a
sigma of at least 5 % of it, and of what the noise of its samples, integrated twice, makes over the time it took. Over the
height that is taken as known, the floor's height is said to be unknown, as with gaps in the IMU (ADR-0208).

**Tests.** `FloorManager.ASlowRideIsSeenByTheBarometerAtAnyRate`, `FloorManager.ARideThroughNoiseSaysHowFarOffItMayBe`.

## ADR-0271 · A climb made blind is known to half of it

**Context.** A camera that goes blind on a stair keeps the climb by the speed it had (ADR-0171). Whoever climbs may have come
to a landing at once or gone up the faster: over 8.7 s blind, 0.8 to 1.2 m too high, said to be measured to 0.15 m.

**Decision.** Half of what was climbed blind is added to the sigma of the transition's height. Lost again before anything was
seen, the last speed seen still counts. When that sigma is over what a height is taken as known to, the floor's height is
said to be unknown.

**Tests.** `FloorRevisit.AClimbMadeBlindDoesNotSayTheHeightIsMeasured`.

## ADR-0272 · A place that the map has more than once places nobody

**Context.** The search for a rival (ADR-0052, ADR-0104) looks for another pose that fits the scan as well as the one found. In
a corridor with bays built alike, a robot with a LiDAR alone that loses some seconds of scans ends in a bay the map does not
have yet: the one before it fits, no other is in the map within reach, and the session was placed a bay off. Of twelve
cases (bays of 6, 8, 10 and 12 m, 3 to 5 s blind), eleven had false loops, up to 16 m of error (re-audit PIPE-03).

**Decision.** Before a session is placed by one place, that place is compared with the rest of its floor: when its own scan
fits another keyframe, where the graph says it is not, it repeats. If the next one is within what the body could travel
blind, the session is not placed and it is said. Nor does a place that repeats count as a vote for a session that waits.
A ride that placed the session says which of them it is. A place that repeats turned round (the opposite corners of a ring of
corridors) is no row of bays that may go on past the map: the other one is in it, and the session is refused only when its own
scan fits there too.

**Limits.** The session stays apart until it reaches a place that does not repeat. Wheel odometry with `prior: true` avoids
the whole case, as before.

**Evidence.** The same twelve cases: no false loop. The error left, 3.3 to 5.3 m at the far end, is the way walked blind, which
a LiDAR alone does not measure.

**Tests.** `FloorRevisit.ASessionFoundInABayNotMappedYetIsNotPlacedInTheOneBefore`.

## ADR-0273 · A ground robot does not lean 40 degrees in one scan

**Context.** A recording of a Summit XL played from 4 or 5 s after its start opened a staircase and a second floor on a flat
one (re-audit V2-02; it came back with 1.3.0, ADR-0243). Two causes. In its first second there is no gyroscope to compare
with, and one scan turned 44 degrees in roll. And a start in a turn leaves the IMU's vertical in doubt for 31 s, in which
nothing held the odometry upright: it pitched 5.5 degrees.

**Decision.** With `platform: ground`, a scan whose registration leans the base over 10 degrees (or 100 degrees a second) from
the prediction keeps the prediction's attitude, where it fits the map about as well; a robot that did fall over does not.
While the IMU's vertical is in doubt, the one of the start, carried by the gyroscope, bounds the odometry.

This replaces what ADR-0164 says of the same recording.

**Evidence.** The recording from ten different starts, 0 to 9 s: one floor in all (two of them with two floors before).

**Tests.** `LidarFrontend.AGroundRobotDoesNotLeanTensOfDegreesInAScan`, `SlamSystemRobustness.AStartInATurnIsHeldLevel`.

## ADR-0274 · What was mapped before the IMU's error was measured is levelled too

**Context.** An IMU, a LiDAR or a camera mounted 2 degrees off its TF, or an accelerometer 0.3 m/s² off, is found and
corrected along the way (ADR-0072, ADR-0233), but only from then on. The first floor stayed tilted, and the next one, reached
from its far end, 1.3 to 2.9 m out of place (re-audit FUS-02, FUS-03).

**Decision.** The keyframes made before the correction keep the vertical the IMU gave them. When the error is measured, those
verticals are turned by it and added to the floor's graph, which is optimized again with its first keyframe free to tilt; the
floors reached so far are placed again from where each was left. A floor reached later is always placed so, from the keyframe
it was left from as its floor's graph has it: the odometry goes on where it was, and the floor left, once levelled or
corrected by a loop, does not. The error is judged after a minute of looks at the floor, or
of half a minute if the session ends before. Floors of a loaded map are not touched.

Only an error over twice what the looks scatter levels what is mapped. A sensor carried in the hand scatters 2 to 5 degrees,
and levelling recorded walks by the 0.7 degrees read over them made one of them 2 m worse.

**Evidence.** Simulated, floor placed against the truth: S06 with the camera 2 degrees off, 2.8 m before, 0.02 to 0.11 now;
with the accelerometer 0.3 m/s² off, 2.6 and 0.02; S11 in the hand, 1.2 to 1.3 and 0.1 to 0.2. Trajectory of S02 in the
hand: 0.6 to 0.7 m and 0.02 to 0.05. Without any error, a floor reached after a loop closes is placed better too: S15,
six seeds, 0.41 m before on average and 0.36 now.

**Tests.** `FloorGraphRobustness.AFloorIsLevelledOnceTheImusOffsetIsMeasured`,
`ImuMount.AShortSessionsOffsetIsJudgedAtItsEnd`, `Scenario.WhatWasMappedBeforeTheImusOffsetWasMeasuredIsLevelledWithIt`.

## ADR-0275 · The occupancy grid's heights are measured from the ground

**Context.** The grid takes as obstacles what is 0.05 to 2.0 m over the robot's base. The base of a rig carried in the hand
is 1.2 m over the ground: the lamps and the ceiling were obstacles and low furniture was not. On S11, 38 % of the occupied
cells were ceiling (re-audit ARQ-02).

**Decision.** By default the band is measured from the ground: the lowest height at which enough of the keyframes' points lie
under the base. Heights given by hand (`--min-height`, `--max-height`) are still from the base. The file says the ones used,
from the base, in `heights`.

**Tests.** `OccupancyGrid.TheBandOfABaseHighAboveTheGroundIsTakenFromTheGround` and the same in Python.

## ADR-0276 · Two stairs at the ends of a long floor share its drift

**Context.** Two transitions between the same two floors, both measured right, disagree by what the floors' own maps drifted
between them. The fusion did not know of that drift. With 1 m of it in 60 m it took one of the stairs for wrong and left the
metre at that end (re-audit MAT-03).

**Decision.** Where several transitions join two floors, each is loosened by 1 % (`floor_drift_per_m`) of its distance to the
middle of them, on each floor. The best measured one by half as much: two transitions loosened alike, one of them wrong by
metres, are as wrong as each other for the robust optimization, which dropped both.

**Evidence.** 1 m of drift in 60 m: both kept, 0.8 and 0.2 m at the ends instead of 1.0 and 0. A stair measured wrong by 3 to
10 m is still rejected.

**Tests.** `Fusion.TheDriftOfAFloorBetweenTwoStaircasesIsNotTheirError`.

## ADR-0277 · A drone that climbs over its floor stays on it

**Context.** The floor manager follows the height of the body. A drone that flies 1.2 to 2 m higher over the same floor opened
a level there (re-audit MULTI-10).

**Decision.** With `platform: aerial` and a LiDAR, while the drone flies less than 3.5 m over the ground of a floor it has been
on, the altitude the floor manager follows is that floor's: what its height over the ground changes is taken out. Higher up,
that ground may be another floor's, seen down an atrium: the altitude is the drone's, with all that was taken out, whether it
sees the ground or not. Coming down under 3 m over a floor's ground, it is that floor's again.

**Limits.** A LiDAR that does not see the ground (a narrow one, in a corridor) or a camera alone: as before.

**Tests.** `Scenario.ADroneThatClimbsOverItsFloorStaysOnIt`, `Scenario.ADroneThatFliesUpAnAtriumChangesFloor`,
`Scenario.ADroneThatComesDownFromHighIsBackOnItsFloor`.

## ADR-0278 · Places are described upright, however the LiDAR is mounted

**Context.** The place descriptor (Scan Context) is a view from above, and it was made in the LiDAR's own frame. With a LiDAR
mounted tilted, as many wide ones are, a place seen the other way round had another descriptor, and neither its loop nor a
relocalization there was proposed (re-audit PIPE-11).

**Decision.** When the LiDAR is mounted over 5 degrees off the vertical, by its TF, the scan is stood upright by its keyframe's
attitude before it is described; the turn the match gives is taken back to the LiDARs' own frames. Descriptors are made again
from the clouds when a map is loaded, so saved maps need nothing. The mounting says it, not the lean of each scan: that was
tried, and a LiDAR carried in the hand passed from one description to the other from keyframe to keyframe.

**Limits.** A narrow LiDAR (30 degrees) that is tilted sees other surfaces the other way round, and no descriptor makes up for
it. A LiDAR held tilted with no TF that says so is described in its own frame, as before.

**Evidence.** A LiDAR of 90 degrees pitched 20 to 45 degrees, started the other way round on its own map: placed in all of
them, in none before.

**Tests.** `MapLoad.ATiltedLidarFindsItsPlaceFacingTheOtherWay`.

## ADR-0279 · The odometry's frame is levelled with the IMU's vertical

**Context.** When an IMU's tilt is measured, what is mapped is levelled (ADR-0274), but the odometry went on in the frame it
had, which leaned with the IMU. The corrected vertical then pulled each attitude against a local map of the tilted one, and
what the two disagreed in came out as motion: half a metre down in the 4 m before an elevator, with a camera whose IMU is
5 degrees off its TF. The floor above was placed 1 m too low.

**Decision.** Before the next frame, the odometry's frame is turned upright, with all that is expressed in it: the local map,
the keyframes' odometry poses and the transition in progress. The graph does not change: it holds motions between keyframes,
not the frame. It waits while the odometry is lost, in a cabin, or not yet placed on its map.

- *By how much.* What the corrected vertical reads in that frame, the mean over the last 20 keyframes with a LiDAR and 10
  with a camera, about what their local maps are made of. Not the IMU's tilt: a LiDAR's odometry leans by less.
- *About where.* The body, so that nothing jumps. With a stair or ramp under way, its foot: the height made since is in part
  the lean's, and 1.3 m of it, walked on a level corridor, opened a floor that is not there.

A tilt just over 3 degrees fell between the two corrections: too much for the accelerometer's offset, too little for the
mounting's turn, whose margin is of two sigmas. Where the turns confirm it, the mounting is turned.

**Evidence.** S06, the IMU pitched or rolled 2 to 5 degrees off its TF, 18 walks: two floors in all, the published height of
the floor above off by 0.01 to 0.41 m and the trajectory by 0.03 to 0.16. Before (1.4.1), up to 4.8 m and 1.3. S11, a LiDAR
carried in the hand with its IMU 1.5 to 4 degrees off, five walks: 0.04 to 0.07 m, and up to 2.9 before.

**Tests.** `VisualFrontend.ItGoesOnInTheFrameItIsMovedTo`, `LidarFrontend.ItGoesOnInTheFrameItIsMovedTo`,
`Backend.TheWayWalkedIsTheSameInTheFrameTheOdometryIsMovedTo`, `TransitionFrame.AFrameTurnedUnderItKeepsWhatWasTravelled`,
`FloorManager.AFrameLevelledInADescentIsNoLossOfHeight`, `Scenario.AnImuTiltedOffItsTfIsTurnedAtTheFirstCorner`.

## ADR-0280 · The fusion takes the height between floors that the profile writes

**Context.** `multifloor.floor_height_prior` placed the floors while mapping, and the fusion did not read it: neither
`strataslam fuse`, unless it was given again as an option, nor `output.fuse_on_save`, which has no options. Who wrote the
height of the storeys got a live building held to it and a fused one that was not.

**Decision.** Both take it from the profile saved in the map, `profile.yaml`, which is the text the user wrote.

- *Only if it is written.* Left out, mapping takes 3 m. That is a guess, enough to tell a storey from a landing; it is no
  reason to move by 0.2 m a floor that a barometer placed. The templates and `strataslam profile` write `null` until told.
- *`--floor-height-prior`* on the command line comes first, and `none` fuses without any.
- *What it does is as before (ADR-0158):* it holds the heights measured within a tenth of it and leaves the others alone,
  with a warning. The command, and the node, say the height they take.

**Tests.** `Fusion.TheHeightBetweenFloorsIsTheOneTheProfileWrites`, `Fusion.TheToolTakesTheHeightOfTheMapsProfile`,
`test_a_profile_that_fuses_on_save_leaves_the_fused_building_beside_the_map`.

## ADR-0281 · An IMU that sends is no proof that the floor did not change

**Context.** A tracking loss was "on its floor" as long as a height sensor of the profile sent, and a ride was one only
if the cabin gained 0.3 m/s at once (ADR-0263). The audit of 1.5.0 merged two floors, with up to 38 loops between them
and without a word, wherever neither was true: stairs in the dark with an IMU, which opens no ride for them; a cabin at
0.35 m/s or less, or that starts at 0.2 m/s²; a gap of 2 to 4 s of the IMU at the cabin's push or its brake; an IMU or
a barometer that sends only invalid samples, or the same one over and over; an IMU whose clock is set back. Before
ADR-0263 the slow cabins were seen.

**Decision.** What is asked of a sensor is what it measured, not whether it sends.

- *The IMU measures the height gained while the odometry does not see the floor* (`HeightWitness`): its vertical
  acceleration integrated twice between two moments on a floor, with no vertical speed at either, and how far off it may
  be. Under half a storey with three sigma, the floor was kept. Clearly over it, it changed. Otherwise it is unknown, and
  the session gets a floor of its own, as without the sensor (ADR-0165). It takes 1.5 s on a floor to say. A body that
  climbs before that (a flight that lost its camera at the take-off) is measured up to when it left: otherwise what it had
  seen of the floor it left went to the one it reached.
- *A LiDAR sees the floor while it sees more than a cabin; a camera, only while it walks*: a cabin stands still to it.
  A camera that has not walked yet is on the floor the run started on.
- *A ride found once over.* Measured so while the odometry saw the body stand, it is the elevator it was, with its height
  and its error, and not an unknown change.
- *A gap in the ride.* Its push or its brake may be in it: the odometry restarts to see the way out instead of waiting for
  the brake, which kept it lost for the rest of the run, and the floor reached is unknown.
  If all that is felt is the other of the two, it never comes back to rest: integrated along the walk out of the cabin it
  read 17.7 m down. Such a ride is over once the body has walked 3 m out of it, and its floor is unknown.
- *An IMU that wanders says so.* Its noise does not show how much its bias wanders, which is what it is off by after 15 s.
  On a floor the odometry tells it, 15 s at a time, and it counts as much in the next loss. What is under two sigma is no
  change, if three cannot make it one and a half storeys.
- *No ride after all.* A session lost before a ride the IMU opened is pending again if there was none: each flight of
  stairs climbed slowly in the dark opened one, and both were dropped.
- *Nothing lost.* A body seen to stand rode only if the height measured is over half a storey and over four times the
  samples' noise: a robot that shook while it manoeuvred measured 1.15 m (0.42) on one floor.
- *A transition that went nowhere.* The odometry's own error opens one on a level floor. Lost in it, neither going up nor
  down, the body is lost on that floor: what it saw after the stairs in the dark was the rest of it. And a transition that
  ends where it started by jumps of the height leaves the floor unknown, as ADR-0106 does for one that ends at its level.
- *Floors alike.* A place that verifies on a third floor alone does not put the session there if another floor looks the
  same at it: with no more than twice the residual, which is not the bar of a loop, missed by a
  few millimetres. The height the IMU measured rules out the floors that are not at it, and says on which side a floor
  opened blind is.
- *From a floor whose height is a guess* (ADR-0167), stairs reach another floor only where the guess puts it. Two storeys
  off it, as far as the guess may be wrong, they were put on the floor the session had left. Its walls may still tell.
- *A barometer* whose pressure repeats exactly for 2 s, when it did not before, is taken as silent, and so is one without
  noise that stays the same a metre up a climb. Invalid samples of either sensor count as none. Back after a floor change
  it did not measure, it starts from there: it measured the same change again. With a barometer too, a hand-held LiDAR's
  walls say that a corridor is level (ADR-0248).
- *A clock set back* keeps the vertical the IMU had found.

**Alternatives.** A lower threshold for a ride's push: it brings back the rides that steps invent. Unknown after any loss
of 6 s with an IMU alone: simpler, and it gives every dark room a floor of its own, which 1.5.0 did not.

**Evidence.** 109 conditions, three seeds each, by 1.5.0 and now: the runs with a map that is wrong and does not say so.

| | 1.5.0 | now |
|---|---|---|
| floors merged | 101 | 0 |
| a floor missing | 19 | 1 |
| a floor that is not there, as if measured | 6 | 0 |
| a height over 0.5 m off | 0 | 1 |
| of 327 | 126 | 2 |

125 runs are better and two worse: blind for 25 s while walking on one floor, by one seed of three, the floor appears twice
and the second's height is said to be unknown. The two left are a LiDAR's cabin at 0.2 m/s, 0.74 m short, which was merged,
and a ramp by a LiDAR and a barometer without an IMU, whose top is missing, as in 1.5.0. Of 24 laps of one floor with a
barometer, the heights stay within 0.08 m; they sank 11 m.

Seventeen seeds more of each, 1853 runs. Of the 714 with no fault, or lost on one floor, 20 are wrong, the same runs as in
1.5.0. Of the other 1139, 35 were: 22 of a gap or a freeze of the IMU in a ride, five of the cabin at 0.2 m/s by a LiDAR,
one of a cabin at 1 m/s whose floors are right (its LiDAR drifts 0.6 m along one, as in 1.5.0) and seven of a landing
crossed in the dark. What is decided now makes all of the first two right, by 20 seeds the cabin, and leaves four of the
last: a body lost between two flights that only a camera or a LiDAR measures.

How far the IMU's height is off, against the odometry's, on 16 elevator recordings, four hand-held walks, seven of a ground
robot and three of stairs:

| blind for | 7 s | 10 s | 15 s | 20 s | 30 s |
|---|---|---|---|---|---|
| standing, or carried | 0.02 m | 0.03 | 0.05 | 0.06 | 0.09 |
| walking | 0.18 | 0.27 | 0.37 | 0.50 | 1.0 |
| on wheels, shaken by the floor | 0.25 | 0.40 | 0.71 | 1.2 | 2.3 |

The 36 recordings (16 elevators, four hand-held walks, ten of ground robots and six drone flights) give the floors, rides
and loop closures 1.5.0 gave.

**Limits.** Walking blind for longer than some 13 s (17 with a storey of 3 m in the profile), a floor that was kept is
taken for unknown, and appears twice: nothing tells it from the next. The floor that a
cabin at 0.2 m/s reaches is right, and by a LiDAR its height may be unknown. A session started again just after the stairs or the ride, its map saved before them,
is ADR-0283's. And 22 conditions of a drone that loses its sight about the take-off, or
that hovers 2 s over each floor, are wrong in 35 of 66 runs, as in 1.5.0: a climb begun blind is measured 0.6 to 1.1 m
short, and a stop of 2 s is no floor.

**Tests.** `HeightWitness.*`, `FloorManager.ARideFoundOnceOverReachesItsLevel`,
`FloorManager.AFloorOpenedBlindGoesWhereTheImuSays`, `FloorManager.ABarometerBackAfterTheRideItMissedMeasuresNoOther`,
`FloorManager.ABarometerBackOnAFloorOpenedBlindMeasuresNoRide`, `FloorManager.ABarometerDoesNotSilenceTheWalls`,
`FloorManager.StairsUpFromAFloorOfUnknownHeightDoNotReachTheOneUnderIt`,
`FloorManager.ARideWhosePushFellInAnImuGapEndsOutOfTheCabin`,
`FloorManager.ALossInATransitionThatWentNowhereIsOneOnItsFloor`, `FloorManager.AHeightLostOnTheWayIsNoReturnToTheFloorLeft`,
`Scenario.LostInATransitionThatWentNowhereItIsOnAnotherFloor`, `GravityTracker.AClockSetBackKeepsTheVertical`,
`SlamSystemRobustness.AHeightSensorThatSendsOnlyRubbishIsSilent`,
`SlamSystemRobustness.OnlyANoisyBarometerThatRepeatsItselfIsFrozen`, `Scenario.StairsInTheDarkWithAnImuAreAFloorChange`,
`Scenario.ACabinTheImuSeesNoRideOfIsAFloorChange`, `Scenario.AGapOfTheImuAtTheCabinsPushHidesNoFloorChange`,
`Scenario.LostBetweenThreeFloorsAlikeItIsNotPutOnAnother`, `Scenario.ALossOnAFloorWithAnImuStaysOnIt`,
`Scenario.AFlightThatHoversAndLosesTheCameraClimbsInItsTransition`. And
`scripts/floor_sweep.py`, which runs 131 conditions with this build and with a published one and says what got worse.

## ADR-0282 · A scenario's map is held to the building within its floors too

**Context.** The criteria of the scenarios said which floors there are and where, and the error of the trajectory only
where a scenario asked for it. Spoiled on purpose, S05's map passed with nine keyframes of ten gone or the rest strewn
5 m about, S02's and S03's with every floor leaning 20 deg or its keyframes turned round, and S11 with the robot's
published pose turning 76 deg at once (audit H11, M4, M5, M6). Nothing compared the clouds with the building.

**Decision.** Each floor is laid on the building by a heading and a place, as gravity gives the rest, and in every
scenario the 95th centile of its keyframes leans under 3 deg, is turned under 4 deg and is within 0.25 m of its height
(0.45 m where a camera or a LiDAR alone measures a climb: S03, S08, S13, S16, S17); that of its clouds' points is within
0.35 m of a surface; and the published pose never turns 10 deg at once, but for what the body turned while it was lost. S05, S06, S07, S09 and S11 are held to an error of
the trajectory (0.15 m; S07, whose camera drifts on two walks, 0.20) and to a coverage of 90 %, as the rest. Of three seeds of every scenario, the worst leant 1.3
deg, was turned 1.3 deg and was 0.28 m off in height (S16); S07's seed 7 is 0.17 m off in the fusion, over its 0.10, as
in 1.5.0.

**Tests.** `Scenario.AMapSpoiledWithinItsFloorsIsNotAccepted`.

## ADR-0283 · A run that goes on with a map is placed where the map has the walls it sees

**Context.** A run on a loaded map (ADR-0146) was placed by the first keyframe whose place verified. In a ring of
corridors its opposite side verifies as well: of 36 restarts of S11, 11 were put 11 to 26 m off, turned by 90 or 180 deg,
without a word, and the whole run was mapped there (audit K11). Started again just up the stairs, the floor below was the
only one mapped where it was, and two real floors became one (audit K12). And a run that took the stairs or an elevator
before it was placed was taken to have left floor 0, where the levels begin: a storey up, it was joined to floor 1.

**Decision.**
- Each verified place is a placement to look at, with those where the map looks the same: turned (ADR-0272), or on the floors
  over and under it. Every keyframe of the run is then tried at each placement that puts it beside one of the map.
- By the LiDAR, two measures of each try. The share of the walls in its scan (`wall_match.hpp`) farther than 0.2 m from every
  point of the map's nearest places, up to six within 4 m. And its residual there, in times its residual on the run's own
  keyframes.
- The run is placed after twelve tries or more over 2 m, three of them votes, if in half of the latest sixteen at most 4 % of
  the walls are missing, and their residual is at most 1.1 times its own (the geometric mean); eight are enough if at most
  1 % are. Where a part of the building has changed since, over 10 m or more, at most 10 %. A place in a row of equal bays
  does not vote.
- One recognised so waits while another placement is possible, and stays recognised with at most 10 % missing and twice its
  own residual: what told the other floor apart often comes where the building has changed.
- No other placement may be possible. One on the same floor is while its walls are there too. One on another floor is also
  until the tries whose walls the map saw through, from its places around, are 1.5 times those that find them: of a floor
  just reached it has little yet, and what it lacks says nothing. Nor does a try that stays where it is put with five times
  its own residual or more.
- The run waits for this up to 30 m while there are placements to look at. On a floor of its own no loop ties what it mapped
  to the map, and on the floor given a loop that places it later bends it.
- By the camera, three keyframes must agree, over 3 m or more, twice as many as anywhere else.
- A loop that places a run not relocalized follows the same rule.
- The last places of the map, those before the run that made it stopped, are searched as well: place recognition leaves out
  the latest, and a run goes on from there more often than from anywhere else.
- Without `start_floor`, a floor of the map that is not mapped there, and that no two places show to be built otherwise, may
  be the one: the run waits.
- A map saved during a floor change, or lost, says so (`floor_change_open`). The floor the robot went to may not be in it, so
  a run that goes on with it is placed only on a floor given.
- A run that leaves its floor before it is placed leaves one of its own, which no level of the map is compared with. It ends
  there too if no place is found: `placed: false`.
- With `start_floor` and no place found, its keyframes stay on that floor as before, `floor_state.localized` is false, and the
  end of the run says that they are not where they belong.

**Why both.** In a ring of corridors the residual of the opposite side is 1.02 to 1.5 times a scan's own, and that of the
right place on another day 1.1 to 1.4 on most of the way: a building changes, and ground and ceiling fit everywhere. So the
walls are asked for. But a corridor that the map does not have is, to the last wall, like the one it has on the other side:
where no wall is missing, the residual is 1.13 times or more, and the right place has under 1.1 somewhere near the start.

**Evidence.** Restarts of S02, S11 and S15 at 24 moments of the run, 5 to 15 s later, with no floor given. By two seeds (and
S10), 1.5.0 was wrong in 28 of 54 (19 put 3 to 19 m off, the rest with two floors in one) and right in 6. Now, by 18 seeds
more, none of 432 is put in a wrong place: 39 are right and 393 wait, all but 16 of those of S02 and S11 because the minute
they are followed for takes them nowhere the map has. Four of those that 1.5.0 had right ask for the floor now.
Four runs on the map that another day had of where they start, in a real building of three floors, with no floor given:
1.5.0 put three on the wrong floor and did not place the other; the four are right, after 2 to 10 m. Two that start where
the map has nothing wait, as before. Runs that only localize (ADR-0192) are placed as before.

**Limits.** A map with one floor cannot tell a run that starts on another built alike: only `start_floor` does. Two storeys
taken in one open transition before the map was saved may be one floor in it, and a run goes on with that. A run that only
localizes may still be placed in a corridor like its own that the map does not have.

**Tests.** `WallMatch.*`, `MapLoad.AContinuedRunIsPlacedWhereKeyframesAgree`, `MapLoad.APlaceThatHasChangedTakesALongerWay`,
`MapLoad.APlaceRecognisedOnceWaitsThroughWhatHasChanged`,
`Scenario.AMapGoneOnWithIsNotPlacedInTheWrongPlace`, `Scenario.AMapGoneOnWithInACorridorItDoesNotHaveIsNotPlaced`,
`Scenario.AMapGoneOnWithIsNotPlacedOnTheFloorBelow`, `Scenario.AMapGoneOnWithAfterTheStairsKeepsItsFloorsApart`.

## ADR-0284 · The manifest counts what the map was written with

**Context.** A map that had lost half its clouds, its edges or its transitions read as a whole one, in the C++ and the Python
readers alike: what is left agrees with itself (audit M3). The run that went on with it was 1.5 m off instead of 0.8.

**Decision.** The manifest counts each floor's keyframes, edges, clouds, payloads and other rows, and the map's floors and
transitions. Both readers refuse a map that has another count, and say what is missing. Maps written before are read as
they were: they count only their keyframes.

**Limits.** A file changed without losing a row or its length is not noticed, nor is a `metadata.yaml` cut short: its text has no count.

**Tests.** `MapIo.AMapThatLacksWhatItWasWrittenWithIsRefused`, `MapIo.AMapSavedDuringAFloorChangeSaysSo`,
`test_a_map_that_lacks_what_it_was_written_with_is_invalid`.
