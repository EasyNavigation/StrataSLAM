#pragma once

#include <memory>
#include <optional>
#include <vector>

#include "strataslam/frontend/frontend.hpp"
#include "strataslam/frontend/moving_points.hpp"

namespace strataslam {

struct LidarFrontendConfig {
  double min_range = 0.5, max_range = 50.0;  ///< m
  double scan_voxel = 0.4;                   ///< m, downsampling of the registered scan
  double map_voxel = 0.4;                    ///< m, downsampling of the local map
  double map_radius = 35.0;                  ///< m, keyframes farther than this leave the local map
  int map_max_keyframes = 60;
  double max_correspondence = 1.5;  ///< m
  int num_neighbors = 10;           ///< covariance estimation
  int max_iterations = 20;
  int threads = 1;
  bool deskew = true;                  ///< constant-velocity deskew when per-point times exist
  double keyframe_translation = 0.25;  ///< m
  double keyframe_rotation_deg = 10.0;
  /// Registration is `Degraded` when the smallest normalized translation eigenvalue of the
  /// Hessian falls below this (long corridors, elevator shafts).
  double degeneracy_threshold = 0.05;
  /// Keep the constant-velocity prediction along the weak direction when `Degraded`. Off by
  /// default: it diverged at the turn of a U-shaped stairwell (ADR-0012); the backend already
  /// widens the odometry covariance of degraded keyframes.
  bool pin_degenerate = false;
  /// m/s^2. When `Degraded` (and not pinned), how far the registration may leave the
  /// constant-velocity prediction, in any direction (ADR-0182): this acceleration over the time
  /// since the last pose squared (0.3 m at 10 Hz). A degraded registration can slide to a repeated
  /// structure, such as the next flight of a stairwell, or to a wrong minimum, and the velocity
  /// model would then carry the slide on; no robot or person moves its sensor at 3 g. 0 = no bound.
  double max_acceleration = 30.0;
  /// A scan observes the base's vertical when at least this many of its points face the base's z
  /// axis within 60 deg (`TrackingQuality::up_facing`): its floor and ceiling. Below it, a ground
  /// robot's height is held (ADR-0131) and, with the IMU, another's is the accelerometer's
  /// (ADR-0132). A floor in view gives 400 to 900; an elevator cabin or a stair landing 20 to 100.
  double vertical_facing = 200;
  /// s. With the IMU's vertical acceleration (`SensorFrame::vertical_accel`), for how long after
  /// the last scan that observed the vertical (out of confined spaces) a scan that does not takes
  /// its height from the IMU (ADR-0132): the last second of observed heights against the
  /// accelerometer's double integral, extrapolated by it. On a stair landing the registration
  /// slid down 1 m in 20 scans, each within `max_acceleration`. 0 = never.
  double imu_vertical_carry_s = 3.0;
  /// In a confined space (an elevator cabin) whose scan does not observe the vertical, the base's
  /// height is held (ADR-0132): the cabin moves with it, the IMU feels the ride, and the ride is
  /// the floor manager's. The registration's height there drifted 0.1 to 0.3 m over a ride, and the
  /// next floor was placed that much off.
  bool confined_holds_height = true;
  /// A translation or rotation fewer points than this observe (TrackingQuality's
  /// `translation_facing`, `rotation_facing`) is not observed: the scan's motion along it is the
  /// prediction's, the robot's odometry or the gyroscope when there is one (ADR-0103). A
  /// featureless corridor's axis has 2-8 (its walls' normals tilted by their noise), a round room's
  /// turn none; an end wall 15 m away, a pillar, 40 or more.
  int min_facing_points = 20;
  /// A ground robot (`robot.platform: ground`): its wheels do not move its base along the base's
  /// own z axis. When a scan does not observe the vertical (`vertical_facing`), the registration's
  /// motion along that axis is taken out (ADR-0131): in an elevator cabin a registration called
  /// Good put a standing robot 0.5 m higher in one scan. With the floor in view the
  /// registration's height stands: it corrects what a tilt a degree off adds as the robot drives
  /// (1.7 m in 43 s with the rule on every scan). On a ramp the base is tilted, and its height
  /// follows its forward motion.
  bool ground_contact = false;
  /// The points on what goes along with the sensor are not registered nor kept in the local map
  /// (`sensors.lidar.drop_moving`, ADR-0232).
  bool drop_moving = false;
  /// s. With nothing but the constant-velocity model to carry an unobserved direction, it is
  /// carried this long; then the scan is `Lost` (no pose), and the session restarts where it was.
  double unobserved_carry_s = 1.0;
  double min_fitness = 0.25;  ///< below: `Lost`
  MovingPointsConfig moving;
  /// Voxel size of the downsampled scans kept in keyframes (loop closure / mapping).
  double keyframe_cloud_voxel = 0.3;
  /// With the IMU's gravity (`SensorFrame::up_base`): the registered roll and pitch are kept within
  /// this of it, beyond it brought back to the bound (as the visual frontend does). A drifting
  /// attitude turns forward motion into a climb: on a ramp it is the error of the floor's height.
  double max_tilt_error_deg = 1.0;
  /// m. A scan whose points lie within this (95th percentile of their range) sees a confined
  /// space, an elevator cabin: a box of 1-2 m, often reflective, whose turns the registration
  /// gets wrong by tens of degrees. There, with the gyroscope (`SensorFrame::gyro_delta`), the
  /// rotation is the gyroscope's and the registration solves the translation only. Elsewhere the
  /// gyroscope vetoes the turns it did not see (`gyro_snap_deg`, `gyro_gate_deg`). Out of it once
  /// the scan sees twice as far. 0: never.
  double confined_range = 3.0;
  /// deg. A scan whose turn about the vertical differs from the gyroscope's by more than this plus
  /// `gyro_snap_fraction` of the gyroscope's turn snapped to a wrong match: it takes the
  /// gyroscope's rotation and the registration solves the translation only. Well above what the
  /// registration corrects against its local map from one scan to the next (2-4 deg after a fast
  /// turn of a hand-held rig, which a smaller bound locked in). 0: never.
  double gyro_snap_deg = 10.0;
  double gyro_snap_fraction = 0.5;
  /// deg. The same on what the scans' turns add up to off the gyroscope's over the last 2 s, plus
  /// `gyro_slip_fraction` of what the gyroscope turned in them: a slip of a few degrees a scan
  /// (ADR-0238). The scan takes the heading of 2 s before, turned by the gyroscope since. 0: never.
  double gyro_slip_deg = 6.0;
  double gyro_slip_fraction = 0.25;
  /// rad/s. A body that turns faster than this bends the scan by more than its own motion model
  /// takes out: the pose stands, said to be degraded (the backend weighs it less, a loop corrects
  /// it). At 6 rad/s a spin on the spot ended 15 deg off, every scan of it "good" (audit PIPE-06).
  double good_turn_rate = 3.0;
  /// The same after a confined space, for 10 s and until the base is `gyro_gate_m` (in plan) from
  /// where the scans came out of it, while its local map is still mostly the cabin: a
  /// registration turned 3-4 deg a scan at the door, with the gyroscope still.
  double gyro_gate_deg = 2.0;
  double gyro_gate_fraction = 0.2;
  double gyro_gate_m = 5.0;
  /// deg. There, the same bound on what the scans' turns add up to off the gyroscope's, from the
  /// heading they had settled at in the last seconds: steps under `gyro_gate_deg` turned a floor by
  /// 2-3 deg (ADR-0222).
  double gyro_settled_deg = 1.0;
  /// The scans come from a planar scanner (`lidar.type: 2d`, ADR-0066): the registration solves the
  /// sensor's x, y and heading only (the motion in its plane), its height, roll and pitch kept at
  /// the prediction. A sweep is one line of points in that plane, whose covariances cannot tell the
  /// wall's normal from the vertical: for the registration it is stacked in `planar_layers` copies
  /// `planar_layer_spacing` apart along the sensor's z, each wall a vertical strip. The clouds kept
  /// (keyframes, map) stay the sweep itself.
  bool planar_scan = false;
  /// Fewer points than this after the downsampling: the scan is not tracked. A 3D LiDAR always has
  /// hundreds; a planar sweep facing a wall a metre away has some 60 cells of 5 cm.
  int min_points = 100;
  int planar_layers = 3;
  double planar_layer_spacing = 0.1;  ///< m
  /// With the robot's own odometry as the prior (`SensorFrame::odom`, ADR-0071), a `Degraded`
  /// registration whose motion differs from the odometry's by more than `odom_veto_m` plus
  /// `odom_veto_ratio` of the step, or by more than `odom_veto_deg` plus that share of the turn, is
  /// taken for a slide and the odometry carries the scan. A `Good` one is the LiDAR's: wheels slip,
  /// and a skid-steer base's turns are what its wheels measure worst.
  double odom_veto_m = 0.10, odom_veto_ratio = 0.2, odom_veto_deg = 3.0;
  /// A ground robot whose wheels stand still, and whose gyroscope (when there is one) does not
  /// turn, for `still_for_s`, does not move: the scan keeps the pose. In a confined space (an
  /// elevator's cabin or door) one that moves goes where its wheels say. Not so when the pose kept
  /// lays fewer points on the map's surfaces than the registration's, by more than chance and than
  /// `1 - still_min_fit` of them (the wheels are stuck, or slip); more than `still_max_m` from the
  /// registration it has to lay more, unless the registration jumped there faster than
  /// `max_acceleration` allows. Such a jump is judged so anywhere. At an elevator, the doors
  /// sliding open took the registration 0.6 to 1.4 m along them (ADR-0206). `still_for_s`
  /// negative: never.
  double still_for_s = 0.3;
  double still_speed = 0.01;      ///< m/s, by the wheels
  double still_turn = 0.01;       ///< rad/s, by the wheels
  double still_gyro_turn = 0.05;  ///< rad/s, by the gyroscope (its bias under 0.02)
  /// s between the scans the local map takes while the pose is held: what is around may have
  /// changed by the time the robot moves on.
  double still_refresh_s = 0.5;
  double still_max_m = 1.0;
  double still_min_fit = 0.95;
};

/// Scan-to-local-map LiDAR odometry with GICP (small_gicp).
class LidarFrontend final : public OdometryFrontend {
 public:
  explicit LidarFrontend(const LidarFrontendConfig& config,
                         const gtsam::Pose3& T_base_lidar = gtsam::Pose3());
  ~LidarFrontend() override;

  FrontendResult process(const SensorFrame& frame) override;
  TrackingQuality quality() const override;
  void reset(const gtsam::Pose3& T_init) override;
  void request_keyframe() override;
  void moved(const gtsam::Pose3& M) override;

  /// Downsampled scan (lidar frame) of the last keyframe, for the backend; empty if not a keyframe.
  const std::vector<Eigen::Vector3f>& last_keyframe_cloud() const;
  /// The mean intensity of each of its points (ADR-0193); empty when the scans have none.
  const std::vector<float>& last_keyframe_intensity() const;

  /// Registers `source` to `target` (both in their own frames), returning T_target_source and the
  /// quality indicators. Exposed for loop-closure verification and tests.
  struct RegistrationOutput {
    gtsam::Pose3 T_target_source;
    bool converged = false;
    TrackingQuality quality;
    double mean_error = 0;
    Eigen::Matrix<double, 6, 6> hessian = Eigen::Matrix<double, 6, 6>::Zero();
  };
  static RegistrationOutput register_clouds(const std::vector<Eigen::Vector3f>& target,
                                            const std::vector<Eigen::Vector3f>& source,
                                            const gtsam::Pose3& init_T_target_source,
                                            const LidarFrontendConfig& config);
  /// Two clouds made ready for registration (downsampled, with normals and the target's kd-tree),
  /// for several registrations of one pair: prepared again for each, they took most of a loop
  /// candidate's time (audit PERF-06).
  struct PreparedClouds;
  static std::shared_ptr<const PreparedClouds> prepare_clouds(
      const std::vector<Eigen::Vector3f>& target, const std::vector<Eigen::Vector3f>& source,
      const LidarFrontendConfig& config);
  /// `register_clouds` of a prepared pair: the same result.
  static RegistrationOutput register_clouds(const PreparedClouds& clouds,
                                            const gtsam::Pose3& init_T_target_source,
                                            const LidarFrontendConfig& config);

  /// Where to look for another solution of a registration (ADR-0104): seeds `step` apart along the
  /// target's horizontal axes (`steps` each way along the longer, half as many along the other),
  /// and the source turned about its vertical by 90, 180 and 270 deg. A solution at least
  /// `min_offset` or `min_turn_deg` from the best is a rival when it fits as well: on the points
  /// within `tight_correspondence` of the target, `min_fitness` of the source's with a residual at
  /// most `error_ratio` times, or `error_margin` above, the best's; and what the target saw from
  /// its origin contradicts hardly more of it (`contradiction_margin`), points where the target saw
  /// through. The scans then do not tell the two places apart (a corridor's pilasters every 4 m, a
  /// room's symmetry). `steps` = 0: no search.
  struct RivalSearch {
    double step = 2.0;  ///< m: within the registration's reach (`max_correspondence`) of each other
    int steps = 4;
    int seed_iterations = 10;  ///< of the registration from each seed
    /// One source point in this many registered from each seed: enough to bring a seed to its
    /// minimum; the solution it reaches is judged on all of them.
    int seed_stride = 4;
    double min_offset = 1.0;  ///< m
    double min_turn_deg = 15.0;
    double tight_correspondence = 0.5;  ///< m
    double min_fitness = 0.55;          ///< as a loop's own (`SystemTuning::loop_min_fitness`)
    /// On a scan sampled from elsewhere a right solution leaves 1-6 times the residual of a scan
    /// from the same spot; a wrong one, where the place differs, 10-100 times.
    double error_ratio = 6.0;
    double error_margin = 0.03;
    double bin_deg = 1.0;          ///< the target's range image
    double range_tolerance = 0.5;  ///< m, from the plane of the surface the target sees there
    /// A target point stands for a surface only when the target saw its neighbours (those within
    /// two voxels) at least this wide across its view for their length (the ratio of their angular
    /// spreads): the points of one ring, or of a corridor's end, have no plane of their own.
    double min_spread = 0.25;
    /// The right solution of a repeated place contradicts as much of the source as the best does,
    /// within 3 points in 100 in nine cases of ten (16 and 32 rings); a wrong one in a furnished
    /// room 7.5 or more above the best.
    double contradiction_margin = 0.04;
  };
  /// The first rival of `best` (`source` registered to `target`, see `register_clouds`), if any.
  static std::optional<RegistrationOutput> rival_solution(
      const std::vector<Eigen::Vector3f>& target, const std::vector<Eigen::Vector3f>& source,
      const RegistrationOutput& best, const LidarFrontendConfig& config, const RivalSearch& search);
  /// `rival_solution` of a prepared pair: the same result.
  static std::optional<RegistrationOutput> rival_solution(const PreparedClouds& clouds,
                                                          const RegistrationOutput& best,
                                                          const LidarFrontendConfig& config,
                                                          const RivalSearch& search);

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace strataslam
