#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace strataslam {

enum class Platform { Handheld, Ground, Aerial };
enum class FeatureType { Orb, Xfeat };
enum class DeskewMode { Auto, True, False };
enum class GravityPriors { Auto, True, False };
/// `3d`: a 3D LiDAR's point cloud. `2d`: a planar laser scanner's sweep (sensor_msgs/LaserScan),
/// registered in its own plane: x, y and heading only (ADR-0066).
enum class LidarType { ThreeD, Planar };
/// Whether the external odometry is the motion prior of the tracking (ADR-0043, ADR-0071).
enum class OdometryPrior { Auto, True, False };
enum class OdometryFrom { Auto, Camera, Lidar, External };
enum class LoopClosureFrom { Auto, Camera, Lidar, Both };

struct RobotConfig {
  Platform platform = Platform::Handheld;
  std::string base_frame = "base_link";
  std::string odom_frame = "odom";
  std::string map_frame = "map";
};

/// The topics of one more RGB-D camera (`sensors.camera.extra_cameras`).
struct CameraTopics {
  std::string rgb_topic, depth_topic, info_topic;
  bool operator==(const CameraTopics& o) const {
    return rgb_topic == o.rgb_topic && depth_topic == o.depth_topic && info_topic == o.info_topic;
  }
};

struct CameraConfig {
  bool enabled = false;
  std::string rgb_topic;
  std::string depth_topic;
  std::string info_topic;
  double depth_min = 0.3;  // m
  double depth_max = 6.0;  // m
  FeatureType features = FeatureType::Orb;
  int max_features = 1000;  // of each camera
  /// s added to the sensor's stamps: its clock against the others' (audit FUS-15, ADR-0126). A
  /// LiDAR stamped 50 ms late against its IMU takes -0.05.
  double time_offset = 0.0;
  /// More RGB-D cameras, each placed by its TF, with this one's depth range and features. All of
  /// them follow the motion, recognize places and colour the map (ADR-0242).
  std::vector<CameraTopics> extra_cameras{};
};

struct LidarConfig {
  bool enabled = false;
  std::string topic = "/points";
  LidarType type = LidarType::ThreeD;
  double min_range = 0.5;   // m
  double max_range = 50.0;  // m
  DeskewMode deskew = DeskewMode::Auto;
  /// s added to the sensor's stamps: its clock against the others' (audit FUS-15, ADR-0126). A
  /// LiDAR stamped 50 ms late against its IMU takes -0.05.
  double time_offset = 0.0;
  /// deg the registration's roll and pitch may stray from the IMU's gravity (ADR-0058); unset
  /// (`auto`): 1, 4 on an aerial platform, whose IMU's gravity is not held to the floors
  /// (ADR-0189).
  std::optional<double> max_tilt_deg;
  /// m, the cell each keyframe's cloud is kept at: the density of the LiDAR's map, and most of its
  /// memory (ADR-0203); unset (`auto`): 0.3, 0.05 with a planar scanner.
  std::optional<double> keyframe_voxel;
  /// What goes along with the robot (the traffic around a car, a group walking beside it) is left
  /// out of the odometry (ADR-0232). It takes time on every scan, more with a dense LiDAR indoors.
  bool drop_moving = false;
  /// More 3D LiDARs (sensor_msgs/PointCloud2), each placed by its TF: their sweeps join the
  /// primary's, and lead while the primary is silent (ADR-0195).
  std::vector<std::string> extra_topics;
};

/// Continuous-time IMU noise densities (SI units).
struct ImuNoise {
  double accel_noise_density = 2.0e-3;  // m/s^2/sqrt(Hz)
  double gyro_noise_density = 1.7e-4;   // rad/s/sqrt(Hz)
  double accel_random_walk = 3.0e-3;    // m/s^3/sqrt(Hz)
  double gyro_random_walk = 2.0e-5;     // rad/s^2/sqrt(Hz)
};

struct ImuConfig {
  bool enabled = false;
  std::string topic = "/imu";
  /// Its vertical acceleration detects floor changes the odometry cannot see (elevators) and rules
  /// out that a tracking loss hid one. Off: the IMU only gives gravity (the attitude), which is
  /// what a ground robot's vibrating base allows (ADR-0032).
  bool floor_changes = true;
  /// A second IMU (sensor_msgs/Imu), placed by its TF: its samples go in the primary's place,
  /// as the primary would have read them, while the primary is silent, frozen or at its
  /// accelerometer's full scale (ADR-0196). Empty: none.
  std::string backup_topic;
  /// m/s^2, in the IMU's own frame (that of its messages): subtracted from every accelerometer
  /// sample. An uncalibrated accelerometer's offset tilts the gravity it gives, and the LiDAR's
  /// attitude, bounded by it (ADR-0058), turns every metre walked into a climb: 0.3 m/s^2 is
  /// 1.7 degrees, 3 cm per metre (ADR-0072). The node estimates it against the floors the LiDAR
  /// sees and says so in the log (and applies it, see `accel_bias_auto`). Known (given or
  /// measured), the IMU's gravity also holds the roll and pitch of every keyframe in the graph,
  /// not only of those taken at rest (ADR-0073): an uncalibrated one would tilt every floor by its
  /// offset.
  std::optional<std::array<double, 3>> accel_bias;
  /// `accel_bias: auto` (the default, when no list is given): the offset the node measures against
  /// the floors is applied from then on, if it is no more than 3 deg (ADR-0074). `false`: only
  /// said.
  bool accel_bias_auto = true;
  /// Whether the IMU's gravity holds the roll and pitch of the keyframes in the graph (ADR-0073).
  /// `auto`: not on an aerial platform, whose accelerometer's offset cannot be measured against a
  /// floor out of the LiDAR's reach (ADR-0072): a body-fixed 1.3-1.8 deg between its gravity and
  /// the LiDAR tilted NTU VIRAL's flights (ADR-0189).
  GravityPriors gravity_priors = GravityPriors::Auto;
  ImuNoise noise;
  /// s added to the sensor's stamps: its clock against the others' (audit FUS-15, ADR-0126). A
  /// LiDAR stamped 50 ms late against its IMU takes -0.05.
  double time_offset = 0.0;
  /// Whether the gyroscope turns each point of a LiDAR sweep back to its start (ADR-0188), rather
  /// than the scans' velocity. `auto`: on an aerial platform, whose turns change within a sweep; on
  /// the recorded ground and hand-held data it did not help.
  DeskewMode gyro_deskew = DeskewMode::Auto;
};

struct BarometerConfig {
  bool enabled = false;
  std::string topic = "/pressure";
  std::string
      reference_topic;  ///< a fixed base station (sensor_msgs/FluidPressure): differential altitude
  double temperature_k = 288.15;
  double settle_time_s = 2.0;  ///< s for the low-pass filter to settle within 1 % after a step
  /// The rate gate (re-audit CIERRE-02, FUS-06, ADR-0155): a height change between two samples
  /// faster than this plus `jump_margin_m` is no motion. A spike is held; a jump that stays
  /// `step_confirm_s` is a step of the air pressure (a door, the ventilation), taken into the
  /// reference. 0 turns the gate off.
  double max_vertical_speed = 5.0;  ///< m/s, above any elevator a robot rides
  double jump_margin_m = 0.6;       ///< m, the sensor's noise between two samples
  double step_confirm_s = 0.5;      ///< s
  /// s added to the sensor's stamps: its clock against the others' (audit FUS-15, ADR-0126). A
  /// LiDAR stamped 50 ms late against its IMU takes -0.05.
  double time_offset = 0.0;
};

/// The robot's own odometry (wheels, typically): the motion prior of the tracking, which predicts
/// each frame or scan, carries the pose through tracking losses and vetoes motions it could not
/// have made. Read from TF (`frame` -> robot.base_frame, what most ROS robots publish) or from a
/// nav_msgs/Odometry `topic`.
struct ExternalOdometryConfig {
  bool enabled = false;
  std::string topic;
  std::string frame;
  /// auto: the camera tracking's prior, not the LiDAR's (which rarely loses the motion); true:
  /// the prior of either; false: not used.
  OdometryPrior prior = OdometryPrior::Auto;
  /// s added to the sensor's stamps: its clock against the others' (audit FUS-15, ADR-0126). A
  /// LiDAR stamped 50 ms late against its IMU takes -0.05.
  double time_offset = 0.0;
};

/// A GNSS receiver (sensor_msgs/NavSatFix): its fixes place the map on the Earth when it is saved
/// (`georef.yaml`, ADR-0191); the map itself stays the odometry's and loops'. The fix's frame
/// (header.frame_id) is the antenna's, looked up in TF against robot.base_frame.
struct GnssConfig {
  bool enabled = false;
  std::string topic = "/gps/fix";
  /// s added to the sensor's stamps: its clock against the others' (audit FUS-15, ADR-0126).
  double time_offset = 0.0;
  /// The fixes hold the map to the Earth as it is made (ADR-0230), as far as the receiver says they
  /// are good; false: they only place it there when it is saved (ADR-0191).
  bool correct_map = true;
};

struct SensorsConfig {
  CameraConfig camera;
  LidarConfig lidar;
  ImuConfig imu;
  BarometerConfig barometer;
  ExternalOdometryConfig external_odometry;
  GnssConfig gnss;
};

struct FusionConfig {
  OdometryFrom odometry_from = OdometryFrom::Auto;
  LoopClosureFrom loop_closure_from = LoopClosureFrom::Auto;
  bool colorize_cloud = true;
  bool colorize_cloud_explicit =
      false;  ///< the profile set it (the warning without a camera is only for that case)
  /// Colouring a LiDAR's points when the map is saved: the images of up to this many keyframes
  /// around are tried for the points a keyframe's own image did not see (0: its own image only).
  /// Time at save, never the trajectory (ADR-0069).
  int colorize_views = 8;
  /// Scale of the keyframes' images kept for that colouring: 1, 1/2 (a quarter of the memory),
  /// 1/3 or 1/4. A keyframe's own colours always come from its full image (ADR-0069).
  double colorize_image_scale = 1.0;
  /// Memory for those images, in MB: over it, an image whose view a newer one repeats goes first,
  /// then the oldest (ADR-0134). About 2.2 MB a keyframe at 640x480 and scale 1, 0.55 at 0.5.
  int colorize_memory_mb = 1024;
  /// Visual vocabulary for camera loop closures (`strataslam vocab train`). Empty: none, and no
  /// visual loop closure. A relative path is relative to the profile's folder when the profile is
  /// read from a file. `default`: the vocabulary shipped with strataslam_ros (trained on TUM RGB-D,
  /// indoor offices; ADR-0054).
  std::string vocabulary;
};

/// How the levels of the run are mapped.
enum class LevelMode {
  Floors,  ///< each level is a map of its own (floors), stacked by `strataslam fuse`
  Single,  ///< one map in 3D, heights kept (a level with slopes or ramps)
  Planar,  ///< one map on one plane: the base keeps its height and the floor's attitude (a flat
           ///< floor)
};

struct MultifloorConfig {
  LevelMode mode = LevelMode::Floors;
  bool enabled = true;  ///< mode == Floors (`enabled: false` in a profile is `mode: single`)
  std::optional<double> floor_height_prior = 3.0;  // m, nullopt if unknown
  bool split_on_tracking_loss = true;
  double tracking_loss_timeout = 2.0;  // s
  double min_vertical_change = 1.5;    // m
};

/// `output.traversability` (ADR-0219): when the map is saved, `strataslam traversability` is run on
/// it with this robot's limits, those of its command line.
struct TraversabilityOutput {
  bool enabled = false;
  double max_step = 0.08;       // m, the highest step the robot climbs
  double max_slope_deg = 15.0;  // the steepest slope it climbs
  double max_roughness =
      0.05;             // m, the roughest ground it crosses (spread about the ground's plane)
  double height = 0.5;  // m, the clearance it needs
  double width = 0.6;   // m, its own: what it stood on along its route is free
};

struct OutputConfig {
  std::string map_dir = "~/strataslam_maps/{date}_{time}";
  double voxel_size = 0.05;            // m
  double keyframe_translation = 0.25;  // m
  double keyframe_rotation_deg = 10.0;
  /// The node publishes the TF tree above the robot's odometry: map -> floor_<k> -> odom (REP-105).
  /// False when another node owns map -> odom (a localizer such as AMCL): only its own branch
  /// floor_<k> -> strataslam_odom, beside it.
  bool publish_tf = true;
  /// When the map is saved, the floors are also fused into one building in `<map>/fused/`, as
  /// `strataslam fuse <map>` with its defaults would; the saved map stays as the odometry left it
  /// (ADR-0064, ADR-0087). The live view shows the fused building as a layer of its own.
  bool fuse_on_save = false;
  /// When the map is saved (at the end and by ~/save_map, not by an autosave), each floor's
  /// occupancy grid is written beside it, `floor_<k>/occupancy.pgm` and `.yaml` for nav2's
  /// map_server, as `strataslam export --format grid` with its defaults (ADR-0193).
  bool grid = true;
  /// After the grids, each floor's traversability layers and the robot's costmap for nav2, in
  /// `<map>/traversability/` (ADR-0194, ADR-0219).
  TraversabilityOutput traversability;
  /// Live runs: every this many seconds the map as it stands is also saved, so that a crash loses
  /// at most that much of the run (audit ROB-08, ADR-0122). One folder per run, `map_dir` named
  /// when the first one is written; the map saved when the node stops goes there too. 0: never.
  /// It is made and written beside the processing (ADR-0202), which takes the map twice in memory.
  double autosave_period_s = 300.0;
  /// A saved map the run continues (ADR-0146): its folder, the run's first session placed on it by
  /// relocalization, and the map saved at the end holding both. Empty: a new map.
  std::string load_map;
  /// With `load_map`, the floor the run starts on (the operator knows it): placed on that floor
  /// only, or kept on it until a loop links it. -1: any floor, by relocalization.
  int start_floor = -1;
  /// With `load_map`, the run only localizes on it (ADR-0192): the map is frozen, nothing is saved,
  /// no floor is opened, and the robot is published in `map` once a relocalization placed it.
  bool localization_only = false;
};

struct RuntimeConfig {
  uint64_t seed = 42;
  int threads = 0;  // 0 = automatic
};

struct Config {
  int version = 1;
  RobotConfig robot;
  SensorsConfig sensors;
  FusionConfig fusion;
  MultifloorConfig multifloor;
  OutputConfig output;
  RuntimeConfig runtime;
};

enum class OdometrySource { Camera, Lidar, External };
enum class LoopSource { Camera, Lidar, Both };

/// Result of resolving the `auto` choices (docs: profile section 8.3).
struct ResolvedModes {
  OdometrySource odometry;
  LoopSource loop_closure;
  bool verify_loop_with_lidar;  ///< camera loop candidates verified with LiDAR registration
  bool odometry_prior;          ///< the external odometry is the tracking's motion prior
  bool gravity_priors;          ///< the IMU's gravity holds the keyframes' roll and pitch
  double lidar_max_tilt_deg;    ///< the LiDAR's roll and pitch bound around the IMU's gravity
  bool gyro_deskew;             ///< the gyroscope deskews the LiDAR's sweeps (ADR-0188)
  double lidar_keyframe_voxel;  ///< m, the cell of a LiDAR keyframe's cloud (ADR-0203)
};

/// Resolve `auto` modes for a validated config.
ResolvedModes resolve_modes(const Config& config);

}  // namespace strataslam
