#pragma once

#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "strataslam/sensors/measurements.hpp"
#include "strataslam_sim/building.hpp"
#include "strataslam_sim/trajectory.hpp"

namespace strataslam_sim {

struct SimConfig {
  bool camera = true, lidar = false, imu = true, baro = false, external_odom = false;
  double camera_hz = 10, lidar_hz = 10, imu_hz = 200, baro_hz = 20, odom_hz = 20;

  // Camera (feature level) + depth. The image is 320x240 by default; 640x480 is supported.
  int image_width = 320, image_height = 240;
  double hfov_deg = 70.0;
  int max_keypoints = 500;
  double pixel_sigma = 0.5;     ///< px
  double depth_coeff = 0.0015;  ///< depth noise sigma = coeff * z^2 (m)
  double depth_max = 10.0;      ///< m, sensor limit
  /// The first camera and the LiDAR really mounted turned from what the system is told by these
  /// roll, pitch and yaw (deg, the base's axes): a TF measured by hand (re-audit TEST-04).
  Eigen::Vector3d camera_mount_error_deg = Eigen::Vector3d::Zero();
  Eigen::Vector3d lidar_mount_error_deg = Eigen::Vector3d::Zero();
  /// s, the error of the first camera's clock, as `lidar_clock_offset_s`.
  double camera_clock_offset_s = 0.0;
  int desc_flip_bits = 6;       ///< descriptor bits flipped per observation
  double outlier_ratio = 0.05;  ///< spurious keypoints relative to real ones
  /// Time windows (s) in which the camera delivers empty frames (no keypoints, no depth).
  std::vector<std::pair<double, double>> camera_blackouts;
  /// More cameras like the first, each where it is mounted (ADR-0242).
  struct ExtraCamera {
    gtsam::Pose3 T_base_camera;
    double late_s = 0.0;  ///< it opens this long after the first one
    std::vector<std::pair<double, double>> blackouts;
    /// Really mounted turned from what the system is told by these roll, pitch and yaw (deg, the
    /// base's axes).
    Eigen::Vector3d mount_error_deg = Eigen::Vector3d::Zero();
  };
  std::vector<ExtraCamera> extra_cameras;

  // LiDAR.
  int lidar_beams = 16;  ///< 16 / 32 / 64
  int lidar_columns = 360;
  double lidar_fov_deg = 30.0;
  double lidar_range_sigma = 0.02;
  double lidar_min_range = 0.5, lidar_max_range = 60.0;
  /// Time windows (s) in which the LiDAR delivers empty scans.
  std::vector<std::pair<double, double>> lidar_blackouts;
  /// s, the error of the LiDAR's clock: its scans are stamped this much late (late in the stream
  /// too), their points measured at the true time (audit FUS-15).
  double lidar_clock_offset_s = 0.0;

  // IMU (continuous-time densities, SI) and bias walk.
  double accel_noise_density = 2.0e-3, gyro_noise_density = 1.7e-4;
  double accel_random_walk = 3.0e-3, gyro_random_walk = 2.0e-5;
  double accel_bias_init = 0.02, gyro_bias_init = 0.002;
  double gravity = 9.80665;
  // IMU faults (re-audit G0-4; all off by default, and a run with them off is bit-identical).
  /// Time windows (s) in which the IMU repeats the last sample before the window, newly stamped: a
  /// driver that freezes and keeps publishing.
  std::vector<std::pair<double, double>> imu_freezes;
  /// Windows of the trajectory, s, in which the IMU sends nothing: a driver gone quiet (re-audit
  /// G0-3, FUS-04).
  std::vector<std::pair<double, double>> imu_gaps;
  /// Windows of the trajectory, s, whose camera frames and LiDAR scans never reach the system: a
  /// node short of CPU dropped them, and the next frame comes seconds later (re-audit C13, V2-01).
  /// Unlike a blackout, nothing comes.
  std::vector<std::pair<double, double>> frame_drops;
  /// A gyroscope bias held all run (IMU frame, rad/s), on top of the drawn one (CIERRE-12).
  Eigen::Vector3d gyro_bias_extra = Eigen::Vector3d::Zero();
  /// The IMU really mounted turned from its TF by these roll, pitch and yaw (deg, about the base's
  /// axes): the samples are the turned IMU's, the system is given the TF (FUS-01).
  Eigen::Vector3d imu_mount_error_deg = Eigen::Vector3d::Zero();
  /// Clipping of each output axis: m/s^2 and rad/s; 0 = none (a consumer-grade range).
  double accel_saturation = 0.0, gyro_saturation = 0.0;
  /// A vibration on the accelerometer: a sinusoid of this amplitude (m/s^2) and frequency (Hz) on
  /// each axis, the axes a third of a period apart; 0 = none (a motor, a rough floor).
  double vibration_accel = 0.0, vibration_hz = 0.0;
  /// The vibration along the IMU's z axis only (a motor's, a cabin's), not along all three.
  bool vibration_z_only = false;

  // Barometer.
  double baro_sigma_pa = 1.0;
  double baro_drift_pa = 0.05;  ///< random-walk, Pa per sqrt(s)
  double temperature_k = 288.15;
  double base_pressure_pa = 101325.0;
  /// A pressure fault: `pa` added to every barometer sample in [t0, t1) s. A t1 of infinity is a
  /// step that stays (a door, the ventilation), a short window a spike (re-audit G0-4, FUS-06,
  /// CIERRE-02).
  struct BaroFault {
    double t0, t1, pa;
  };
  std::vector<BaroFault> baro_faults;

  // External (wheel) odometry: relative noise.
  double odom_scale_sigma = 0.01, odom_trans_sigma = 5e-4, odom_rot_sigma = 5e-4;

  strataslam::Extrinsics extrinsics;
  uint64_t seed = 42;
  int64_t start_stamp_ns = 1'000'000'000'000LL;

  /// The mountings as the system is told them, the extra cameras' included.
  strataslam::Extrinsics told_extrinsics() const {
    strataslam::Extrinsics e = extrinsics;
    for (const auto& c : extra_cameras) e.T_base_extra_cameras.push_back(c.T_base_camera);
    return e;
  }

  SimConfig() { extrinsics.T_base_camera = strataslam::Extrinsics::ForwardCamera(); }
};

struct SensorEvent {
  enum class Type { Imu, Baro, Odom, Rgbd, Lidar };
  int64_t stamp;
  Type type;
  size_t index;
  size_t camera = 0;  ///< Rgbd: whose (0 the first, i + 1 the i-th extra)
};

/// Generates sensor data with exact ground truth from a building and a trajectory. Frames are
/// produced lazily by index; all noise is a pure function of (seed, sensor, index).
class Simulator {
 public:
  Simulator(std::shared_ptr<const Building> building, std::shared_ptr<const Trajectory> trajectory,
            const SimConfig& config);

  const SimConfig& config() const { return cfg_; }
  const Building& building() const { return *building_; }
  const Trajectory& trajectory() const { return *trajectory_; }
  strataslam::CameraIntrinsics intrinsics() const;

  /// All events sorted by time (ties: IMU, baro, odometry, then camera, then LiDAR).
  const std::vector<SensorEvent>& events() const { return events_; }

  strataslam::ImuSample imu(size_t i) const;
  strataslam::BaroSample baro(size_t i) const;
  strataslam::OdomMeasurement odom(size_t i) const;
  strataslam::RgbdFrame rgbd(size_t i, size_t camera = 0) const;
  strataslam::LidarScan lidar(size_t i) const;

  // Ground truth.
  int64_t stamp_at(double t) const {
    return cfg_.start_stamp_ns + static_cast<int64_t>(std::llround(t * 1e9));
  }
  double time_of(int64_t stamp) const { return (stamp - cfg_.start_stamp_ns) * 1e-9; }
  gtsam::Pose3 gt_pose(int64_t stamp) const { return trajectory_->pose_at(time_of(stamp)); }
  int true_floor(int64_t stamp) const { return trajectory_->state_at(time_of(stamp)).true_floor; }
  /// Barometric pressure for a given altitude (m).
  double pressure_at(double z) const;

  size_t count(SensorEvent::Type type) const { return counts_[static_cast<int>(type)]; }

 private:
  size_t n_imu() const { return counts_[0]; }
  std::shared_ptr<const Building> building_;
  std::shared_ptr<const Trajectory> trajectory_;
  SimConfig cfg_;
  std::vector<SensorEvent> events_;
  size_t counts_[5] = {0, 0, 0, 0, 0};
  std::vector<Eigen::Vector3d> accel_bias_, gyro_bias_;
  std::vector<double> baro_drift_;
  std::vector<gtsam::Pose3> odom_poses_;
};

}  // namespace strataslam_sim
