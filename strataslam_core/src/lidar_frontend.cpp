#include "strataslam/frontend/lidar_frontend.hpp"

#include <Eigen/Eigenvalues>
#include <algorithm>
#include <cmath>
#include <deque>
#include <limits>
#include <optional>
#include <vector>

#include "strataslam/frontend/moving_points.hpp"
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wunused-parameter"
#pragma GCC diagnostic ignored "-Wsign-compare"
#include <small_gicp/ann/kdtree.hpp>
#include <small_gicp/factors/gicp_factor.hpp>
#include <small_gicp/points/point_cloud.hpp>
#include <small_gicp/registration/registration.hpp>
#include <small_gicp/util/downsampling.hpp>
#include <small_gicp/util/normal_estimation_omp.hpp>
#pragma GCC diagnostic pop

#include "strataslam/geometry/gravity.hpp"
#include "strataslam/mapping/voxel_grid.hpp"

namespace strataslam {

namespace {

// ---- Registration whose result depends neither on the run nor on the number of threads (ADR-0048)
// ----
//
// small_gicp's OpenMP helpers hand out work dynamically (`schedule(guided)`): its reduction sums
// each thread's share in whatever order the threads took them, and its parallel downsampling orders
// the output points by which thread finished first. Floating-point sums in a different order give a
// different pose, and over a long run a different map (S11: 5 mm between two runs with 6 threads).
// Here the downsampling is sequential (as small_gicp's own one-thread path), the normals are
// computed per point (each one independent of the others), and the reduction splits the factors
// into a fixed number of contiguous chunks, summed in chunk order: the threads only decide who
// computes a chunk, never how the sums are grouped. One thread or twenty give the same bits.

constexpr int kReductionChunks = 16;

struct ChunkedReduction {
  int num_threads = 1;

  template <typename TargetPointCloud, typename SourcePointCloud, typename TargetTree,
            typename CorrespondenceRejector, typename Factor>
  std::tuple<Eigen::Matrix<double, 6, 6>, Eigen::Matrix<double, 6, 1>, double> linearize(
      const TargetPointCloud& target, const SourcePointCloud& source, const TargetTree& target_tree,
      const CorrespondenceRejector& rejector, const Eigen::Isometry3d& T,
      std::vector<Factor>& factors) const {
    std::vector<Eigen::Matrix<double, 6, 6>> Hs(kReductionChunks,
                                                Eigen::Matrix<double, 6, 6>::Zero());
    std::vector<Eigen::Matrix<double, 6, 1>> bs(kReductionChunks,
                                                Eigen::Matrix<double, 6, 1>::Zero());
    std::vector<double> es(kReductionChunks, 0.0);
    const std::int64_t n = static_cast<std::int64_t>(factors.size());
#pragma omp parallel for num_threads(num_threads) schedule(static, 1)
    for (int c = 0; c < kReductionChunks; ++c) {
      const std::int64_t begin = n * c / kReductionChunks, end = n * (c + 1) / kReductionChunks;
      for (std::int64_t i = begin; i < end; ++i) {
        Eigen::Matrix<double, 6, 6> H;
        Eigen::Matrix<double, 6, 1> b;
        double e;
        if (!factors[i].linearize(target, source, target_tree, T, i, rejector, &H, &b, &e))
          continue;
        Hs[c] += H;
        bs[c] += b;
        es[c] += e;
      }
    }
    for (int c = 1; c < kReductionChunks; ++c) {
      Hs[0] += Hs[c];
      bs[0] += bs[c];
      es[0] += es[c];
    }
    return {Hs[0], bs[0], es[0]};
  }

  template <typename TargetPointCloud, typename SourcePointCloud, typename Factor>
  double error(const TargetPointCloud& target, const SourcePointCloud& source,
               const Eigen::Isometry3d& T, std::vector<Factor>& factors) const {
    std::vector<double> es(kReductionChunks, 0.0);
    const std::int64_t n = static_cast<std::int64_t>(factors.size());
#pragma omp parallel for num_threads(num_threads) schedule(static, 1)
    for (int c = 0; c < kReductionChunks; ++c) {
      const std::int64_t begin = n * c / kReductionChunks, end = n * (c + 1) / kReductionChunks;
      for (std::int64_t i = begin; i < end; ++i) es[c] += factors[i].error(target, source, T);
    }
    double sum = 0.0;
    for (double e : es) sum += e;
    return sum;
  }
};

using Cloud = small_gicp::PointCloud;
using Tree = small_gicp::KdTree<Cloud>;

/// Downsampled cloud with normals and covariances, and its kd-tree (deterministic, see above).
std::pair<std::shared_ptr<Cloud>, std::shared_ptr<Tree>> preprocess(const Cloud& raw, double leaf,
                                                                    int neighbors, int threads) {
  auto ds = small_gicp::voxelgrid_sampling(raw, leaf);
  auto tree = std::make_shared<Tree>(ds);
  small_gicp::estimate_normals_covariances_omp(*ds, *tree, neighbors, std::max(1, threads));
  return {ds, tree};
}

/// GICP with some degrees of freedom held at the initial guess (masks in small_gicp's order, in the
/// source's frame: rotation x y z, translation x y z; 1 = solved).
small_gicp::RegistrationResult align_gicp_masked(const Cloud& target, const Cloud& source,
                                                 const Tree& target_tree,
                                                 const Eigen::Isometry3d& init,
                                                 const Eigen::Array3d& rotation_mask,
                                                 const Eigen::Array3d& translation_mask,
                                                 double max_correspondence, int max_iterations,
                                                 int threads) {
  small_gicp::Registration<small_gicp::GICPFactor, ChunkedReduction, small_gicp::RestrictDoFFactor>
      registration;
  registration.general_factor.set_rotation_mask(rotation_mask);
  registration.general_factor.set_translation_mask(translation_mask);
  registration.reduction.num_threads = std::max(1, threads);
  registration.rejector.max_dist_sq = max_correspondence * max_correspondence;
  registration.criteria.translation_eps = 1e-4;
  registration.criteria.rotation_eps = 0.01 * M_PI / 180.0;
  registration.optimizer.max_iterations = max_iterations;
  return registration.align(target, source, target_tree, init);
}

small_gicp::RegistrationResult align_gicp(const Cloud& target, const Cloud& source,
                                          const Tree& target_tree, const Eigen::Isometry3d& init,
                                          double max_correspondence, int max_iterations,
                                          int threads, bool planar = false) {
  // A planar scanner measures its x, y and heading (ADR-0066).
  if (planar)
    return align_gicp_masked(target, source, target_tree, init, Eigen::Array3d(0, 0, 1),
                             Eigen::Array3d(1, 1, 0), max_correspondence, max_iterations, threads);
  small_gicp::Registration<small_gicp::GICPFactor, ChunkedReduction> registration;
  registration.reduction.num_threads = std::max(1, threads);
  registration.rejector.max_dist_sq = max_correspondence * max_correspondence;
  registration.criteria.translation_eps = 1e-4;
  registration.criteria.rotation_eps = 0.01 * M_PI / 180.0;
  registration.optimizer.max_iterations = max_iterations;
  return registration.align(target, source, target_tree, init);
}

/// The same with the rotation held at the initial guess's: the translation only.
small_gicp::RegistrationResult align_gicp_translation(const Cloud& target, const Cloud& source,
                                                      const Tree& target_tree,
                                                      const Eigen::Isometry3d& init,
                                                      double max_correspondence, int max_iterations,
                                                      int threads, bool planar = false) {
  return align_gicp_masked(target, source, target_tree, init, Eigen::Array3d::Zero(),
                           planar ? Eigen::Array3d(1, 1, 0) : Eigen::Array3d::Ones(),
                           max_correspondence, max_iterations, threads);
}

/// Whether 95 % of the points lie within `range` of the sensor.
bool confined_scan(const std::vector<Eigen::Vector3f>& pts, double range) {
  if (range <= 0 || pts.size() < 100) return false;
  std::vector<float> r(pts.size());
  for (size_t i = 0; i < pts.size(); ++i) r[i] = pts[i].norm();
  const auto k = r.begin() + static_cast<std::ptrdiff_t>(0.95 * static_cast<double>(r.size()));
  std::nth_element(r.begin(), k, r.end());
  return *k < range;
}

std::vector<Eigen::Vector4d> to_homogeneous(const std::vector<Eigen::Vector3f>& pts) {
  std::vector<Eigen::Vector4d> out(pts.size());
  for (size_t i = 0; i < pts.size(); ++i)
    out[i] = Eigen::Vector4d(pts[i].x(), pts[i].y(), pts[i].z(), 1.0);
  return out;
}

/// The points to register: as they are, or a planar sweep stacked along the sensor's z (see
/// `LidarFrontendConfig::planar_scan`). `up` is the sensor's z in the cloud's frame (a map in the
/// odometry frame has it turned by the sensor's attitude, level for a ground robot).
std::vector<Eigen::Vector4d> registration_points(
    const std::vector<Eigen::Vector3f>& pts, const LidarFrontendConfig& cfg,
    const Eigen::Vector3d& up = Eigen::Vector3d::UnitZ()) {
  if (!cfg.planar_scan || cfg.planar_layers <= 1) return to_homogeneous(pts);
  std::vector<Eigen::Vector4d> out;
  out.reserve(pts.size() * static_cast<size_t>(cfg.planar_layers));
  const double mid = 0.5 * (cfg.planar_layers - 1);
  for (int k = 0; k < cfg.planar_layers; ++k) {
    const Eigen::Vector3d off = (k - mid) * cfg.planar_layer_spacing * up;
    for (const auto& p : pts)
      out.emplace_back(p.x() + off.x(), p.y() + off.y(), p.z() + off.z(), 1.0);
  }
  return out;
}

Eigen::Isometry3d to_iso(const gtsam::Pose3& p) {
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.linear() = p.rotation().matrix();
  T.translation() = p.translation();
  return T;
}

gtsam::Pose3 from_iso(const Eigen::Isometry3d& T) {
  return gtsam::Pose3(gtsam::Rot3(T.rotation()), Eigen::Vector3d(T.translation()));
}

/// Normalized translation-Hessian spectrum: eigenvalues divided by the number of correspondences,
/// reported as (min eigenvalue / max eigenvalue). A well-constrained room is ~1e-1, a corridor
/// ~1e-3.
void spectrum(const Eigen::Matrix<double, 6, 6>& H, double* min_over_max, double* cond,
              bool planar = false) {
  // small_gicp ordering: [rot, trans]. A planar registration holds the sensor's z at the guess (its
  // Hessian there is the restraint's, not a measurement): its spectrum is that of x and y.
  double lo = 0.0, hi = 1e-12;
  if (planar) {
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> es(H.block<2, 2>(3, 3));
    lo = std::max(0.0, es.eigenvalues()(0));
    hi = std::max(1e-12, es.eigenvalues()(1));
  } else {
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(H.block<3, 3>(3, 3));
    lo = std::max(0.0, es.eigenvalues()(0));
    hi = std::max(1e-12, es.eigenvalues()(2));
  }
  *min_over_max = lo / hi;
  *cond = lo > 0 ? hi / lo : 1e12;
}

/// What the points of a scan observe of its motion (point-to-plane, from their normals): the
/// directions of the translation and of the rotation, each with the other marginalized out (Schur
/// complements of sum J J^T, J = [p x n; n]; the rotation's against its reach, sum |a x p|^2),
/// least observed first, and how many points face each (see TrackingQuality).
struct Observability {
  Eigen::Matrix3d translation_axes = Eigen::Matrix3d::Identity(),
                  rotation_axes = Eigen::Matrix3d::Identity();
  Eigen::Vector3d translation_facing = Eigen::Vector3d::Constant(1e9),
                  rotation_facing = Eigen::Vector3d::Constant(1e9);
};

Observability observability(const Cloud& cloud) {
  Observability o;
  Eigen::Matrix<double, 6, 6> I = Eigen::Matrix<double, 6, 6>::Zero();
  Eigen::Matrix3d reach = Eigen::Matrix3d::Zero();  // sum |a x p|^2 = a^T (|p|^2 - p p^T) a
  double n_points = 0;
  for (size_t i = 0; i < cloud.size(); ++i) {
    const Eigen::Vector3d p = cloud.point(i).head<3>(), n = cloud.normal(i).head<3>();
    if (!p.allFinite() || !n.allFinite() || n.squaredNorm() < 0.5) continue;
    Eigen::Matrix<double, 6, 1> J;
    J << p.cross(n), n;
    I += J * J.transpose();
    reach += p.squaredNorm() * Eigen::Matrix3d::Identity() - p * p.transpose();
    n_points += 1;
  }
  if (n_points < 10) return o;
  const Eigen::Matrix3d Irr = I.block<3, 3>(0, 0), Itt = I.block<3, 3>(3, 3),
                        Irt = I.block<3, 3>(0, 3);
  const Eigen::LDLT<Eigen::Matrix3d> rr(Irr), tt(Itt);
  Eigen::Matrix3d T = Itt - Irt.transpose() * rr.solve(Irt);
  Eigen::Matrix3d R = Irr - Irt * tt.solve(Irt.transpose());
  T = 0.5 * (T + T.transpose());
  R = 0.5 * (R + R.transpose());
  const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> et(T);
  const Eigen::GeneralizedSelfAdjointEigenSolver<Eigen::Matrix3d> er(R, reach);
  if (et.info() != Eigen::Success || er.info() != Eigen::Success) return o;
  o.translation_axes = et.eigenvectors();
  // Generalized eigenvectors are reach-orthonormal: as unit axes.
  for (int k = 0; k < 3; ++k) o.rotation_axes.col(k) = er.eigenvectors().col(k).normalized();
  // The points facing each direction within 60 deg. The information alone does not tell a direction
  // seen by a few surfaces facing it from one seen by none: the noise of every normal, a few
  // degrees, adds (n . d)^2 ~ 0.007 a point, as much as a wall 15 m away over a corridor's walls.
  o.translation_facing.setZero();
  o.rotation_facing.setZero();
  for (size_t i = 0; i < cloud.size(); ++i) {
    const Eigen::Vector3d p = cloud.point(i).head<3>(), n = cloud.normal(i).head<3>();
    if (!p.allFinite() || !n.allFinite() || n.squaredNorm() < 0.5) continue;
    for (int k = 0; k < 3; ++k) {
      if (std::abs(n.dot(o.translation_axes.col(k))) > 0.5) o.translation_facing(k) += 1;
      const Eigen::Vector3d m = o.rotation_axes.col(k).cross(p);
      if (m.norm() > 1e-6 && std::abs(n.dot(m)) > 0.5 * m.norm()) o.rotation_facing(k) += 1;
    }
  }
  return o;
}

/// What a registered scan observes of its translation against the map's surfaces: the
/// point-to-plane information with the map's normal at each point's correspondence, the rotation
/// marginalized out, and how many correspondences face each of its directions (in the scan's
/// frame). A scan's own normals along one ring are no surface's: in a featureless corridor the
/// floor-wall corners, two rings in a plane across the corridor, faced its axis by the dozen. The
/// map, built from scans taken along the way, has the floor's and the walls' (ADR-0175).
std::optional<Observability> translation_against(const Cloud& map, const Tree& tree,
                                                 const Cloud& scan,
                                                 const Eigen::Isometry3d& T_map_scan,
                                                 double max_corr) {
  Observability o;
  Eigen::Matrix<double, 6, 6> I = Eigen::Matrix<double, 6, 6>::Zero();
  const Eigen::Matrix3d R = T_map_scan.rotation();
  std::vector<Eigen::Vector3d> normals;
  normals.reserve(scan.size());
  for (size_t i = 0; i < scan.size(); ++i) {
    const Eigen::Vector3d p = scan.point(i).head<3>();
    if (!p.allFinite()) continue;
    Eigen::Vector4d q;
    q << T_map_scan * p, 1.0;
    size_t k = 0;
    double d2 = 0;
    if (tree.nearest_neighbor_search(q, &k, &d2) != 1 || d2 > max_corr * max_corr) continue;
    const Eigen::Vector3d nm = map.normal(k).head<3>();
    if (!nm.allFinite() || nm.squaredNorm() < 0.5) continue;
    const Eigen::Vector3d n = R.transpose() * nm;
    Eigen::Matrix<double, 6, 1> J;
    J << p.cross(n), n;
    I += J * J.transpose();
    normals.push_back(n);
  }
  if (normals.size() < 10) return std::nullopt;
  const Eigen::Matrix3d Irr = I.block<3, 3>(0, 0), Itt = I.block<3, 3>(3, 3),
                        Irt = I.block<3, 3>(0, 3);
  Eigen::Matrix3d T = Itt - Irt.transpose() * Eigen::LDLT<Eigen::Matrix3d>(Irr).solve(Irt);
  T = 0.5 * (T + T.transpose());
  const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> et(T);
  if (et.info() != Eigen::Success) return std::nullopt;
  o.translation_axes = et.eigenvectors();
  o.translation_facing.setZero();
  for (const auto& n : normals)
    for (int k = 0; k < 3; ++k)
      if (std::abs(n.dot(o.translation_axes.col(k))) > 0.5) o.translation_facing(k) += 1;
  return o;
}

constexpr double kNearM = 0.4;      // m, the reach of a scan registered again where it was due
constexpr double kOnSurface = 0.1;  // m, a scan's point this near a surface of the map lies on it

/// How many of the scan's points lie on the map's surfaces at a pose: near the plane of the nearest
/// map point, itself within `reach` (ADR-0206).
int points_on_map(const Cloud& map, const Tree& tree, const Cloud& scan,
                  const Eigen::Isometry3d& T_map_scan, double reach) {
  int n = 0;
  for (size_t i = 0; i < scan.size(); ++i) {
    const Eigen::Vector3d p = scan.point(i).head<3>();
    if (!p.allFinite()) continue;
    Eigen::Vector4d q;
    q << T_map_scan * p, 1.0;
    size_t k = 0;
    double d2 = 0;
    if (tree.nearest_neighbor_search(q, &k, &d2) != 1 || d2 > reach * reach) continue;
    const Eigen::Vector3d nm = map.normal(k).head<3>();
    if (nm.allFinite() && std::abs(nm.dot((q - map.point(k)).head<3>())) < kOnSurface) ++n;
  }
  return n;
}

}  // namespace

struct LidarFrontend::Impl {
  LidarFrontendConfig cfg;
  gtsam::Pose3 T_base_lidar;
  struct Keyframe {
    gtsam::Pose3 T_odom_lidar;
    std::vector<Eigen::Vector3f> cloud;  // lidar frame, downsampled
  };
  std::deque<Keyframe> keyframes;
  small_gicp::PointCloud::Ptr map_cloud;
  std::shared_ptr<small_gicp::KdTree<small_gicp::PointCloud>> map_tree;
  gtsam::Pose3 T_odom_base;         // last pose
  gtsam::Pose3 last_keyframe_pose;  // T_odom_lidar of the last keyframe
  gtsam::Pose3 velocity;            // body-frame delta over `velocity_dt` (constant velocity model)
  double velocity_dt = 0.0;         // s that delta took (0: a scan's, unknown)
  struct Stamped {
    Timestamp t;  // 0: not known (a pose the frontend was reset to before any scan)
    gtsam::Pose3 pose;
  };
  std::deque<Stamped> recent;  // last base poses, to estimate the velocity over a longer baseline
  Timestamp last_stamp = 0;
  Timestamp pose_stamp = 0;  // when the base was at T_odom_base (0: not known)

  /// The constant velocity's motion over `dt` s (ADR-0182): a delta per second, not per scan. With
  /// scans dropped (a merge that lost 0.8 s of them, 10 % of the time) a delta per scan predicted
  /// an eighth of a turn and the registration fell in a wrong minimum, 80 deg off in three turns.
  /// Carried no further than `kMaxCarryS` past the last pose.
  gtsam::Pose3 motion_over(double dt) const {
    constexpr double kMaxCarryS = 1.0;
    if (velocity_dt <= 0.0 || dt <= 0.0) return velocity;
    return gtsam::Pose3::Expmap(gtsam::Pose3::Logmap(velocity) *
                                (std::min(dt, kMaxCarryS) / velocity_dt));
  }
  TrackingQuality last_quality;
  std::vector<Eigen::Vector3f> last_kf_cloud;
  // Intensities (ADR-0193), each empty when the sensor gives none: the current scan's, one per
  // point it keeps; those of the keyframe cloud made last; and those of `last_kf_cloud`.
  std::vector<float> scan_intensity;
  std::vector<float> kf_intensity;
  std::vector<float> last_kf_intensity;
  Timestamp unobserved_since = 0;  // first scan of an unobserved direction carried by nothing else
  int lost_count = 0;
  bool initialized = false;
  bool force_kf = false;
  bool confined = false;  // the last scan saw a confined space (kept across restarts)
  // Whether each scan of the last sweep saw only what is near.
  std::deque<std::pair<Timestamp, bool>> near;
  MovingPoints moving;  // what earlier scans saw through (ADR-0232)
  // When and where (in plan) the scans last came out of a confined space; 0 once the base is away.
  Timestamp left_confined = 0;
  Eigen::Vector2d left_confined_at = Eigen::Vector2d::Zero();
  // How far the scans' heading has gone from the gyroscope's about the vertical (rad, from an
  // arbitrary start), and its value at the scans of the last seconds in which the body hardly
  // turned (ADR-0222).
  double heading_off = 0.0;
  std::deque<std::pair<Timestamp, double>> settled_off;
  /// The same at each scan of the last seconds, with what the gyroscope had turned by then
  /// (ADR-0238).
  struct HeadingAt {
    Timestamp t;
    double off, turned;
  };
  double gyro_turned = 0.0;
  std::deque<HeadingAt> heading_past;
  /// What the last scan's heading is off the one the scans had settled at, by the gyroscope since.
  std::optional<double> heading_swing(Timestamp now) const {
    constexpr Timestamp kWindow = 5'000'000'000;  // ns
    constexpr size_t kMinScans = 5;
    std::vector<double> v;
    for (const auto& [t, off] : settled_off)
      if (now - t <= kWindow) v.push_back(off);
    if (v.size() < kMinScans) return std::nullopt;
    std::nth_element(v.begin(), v.begin() + static_cast<std::ptrdiff_t>(v.size() / 2), v.end());
    return heading_off - v[v.size() / 2];
  }
  void note_heading(Timestamp now, const gtsam::Rot3& by_gyro, const gtsam::Rot3& R, double turn,
                    double dt) {
    constexpr Timestamp kKeep = 5'000'000'000;            // ns
    constexpr double kHardlyTurning = 10.0 * M_PI / 180;  // rad/s
    heading_off += gtsam::Rot3::Logmap(R * by_gyro.inverse()).z();
    gyro_turned += turn;
    constexpr Timestamp kSlip = 2'000'000'000;  // ns
    heading_past.push_back({now, heading_off, gyro_turned});
    while (now - heading_past.front().t > kSlip) heading_past.pop_front();
    if (dt > 0.0 && std::abs(turn) < kHardlyTurning * dt)
      settled_off.emplace_back(now, heading_off);
    while (!settled_off.empty() && now - settled_off.front().first > kKeep) settled_off.pop_front();
  }
  std::optional<OdomMeasurement> last_ext;  // the robot's odometry at the previous scan
  std::deque<OdomMeasurement> ext_recent;   // and over the last second
  std::optional<Timestamp> still_since;     // the wheels and the gyroscope still since (ADR-0206)
  // The scans saw it move all the same: where they put it since, and since when it is there.
  std::optional<std::pair<Timestamp, gtsam::Pose3>> still_refused;
  double kept_off =
      0;  // m, how far the scans have moved off the wheels' pose by steps a body takes
  std::optional<Timestamp> still_seen;  // when the map took its last keyframe while held so
  // The IMU's vertical (ADR-0132): the accelerometer's integral and double integral along up (from
  // an arbitrary start), its mean along up out of confined spaces (its offset: over minutes a
  // body's vertical acceleration averages out), the stamp they were carried to (0: not carried),
  // and the scans of the last second that observed the vertical: height and double integral.
  double imu_v = 0.0, imu_p = 0.0, az_offset = 0.0;
  Timestamp imu_stamp = 0;
  struct VerticalSample {
    Timestamp t;
    double z, p;
  };
  std::deque<VerticalSample> vwin;

  /// The window spans enough of the last second, and its last scan is recent enough.
  bool vertical_fit_ok(Timestamp t) const {
    constexpr Timestamp kMinSpan = 300'000'000;
    return vwin.size() >= 3 && vwin.back().t - vwin.front().t >= kMinSpan &&
           (t - vwin.back().t) * 1e-9 <= cfg.imu_vertical_carry_s;
  }

  /// The height at `t` from the window's fit of z - P(t) = c + v (t - t0), P carried to `t`; in
  /// `scatter` how far the window's heights lie from that fit (RMS, m).
  double vertical_fit(Timestamp t, double* scatter = nullptr) const {
    const Timestamp t0 = vwin.front().t;
    double n = 0, sx = 0, sy = 0, sxx = 0, sxy = 0;
    for (const auto& w : vwin) {
      const double x = (w.t - t0) * 1e-9, y = w.z - w.p;
      n += 1;
      sx += x;
      sy += y;
      sxx += x * x;
      sxy += x * y;
    }
    const double den = n * sxx - sx * sx;
    const double v = den > 0 ? (n * sxy - sx * sy) / den : 0.0;
    const double c = (sy - v * sx) / n;
    if (scatter) {
      double sq = 0;
      for (const auto& w : vwin) sq += std::pow(w.z - w.p - c - v * (w.t - t0) * 1e-9, 2);
      *scatter = std::sqrt(sq / n);
    }
    return c + v * (t - t0) * 1e-9 + imu_p;
  }

  /// The keyframe cloud of `pts`, the current scan's points, and in `kf_intensity` their mean
  /// intensities.
  std::vector<Eigen::Vector3f> keyframe_cloud(const std::vector<Eigen::Vector3f>& pts) {
    return voxel_downsample(pts, cfg.keyframe_cloud_voxel, scan_intensity, kf_intensity);
  }

  /// `cloud` (in the LiDAR's frame) without what goes along with it.
  std::vector<Eigen::Vector3f> standing(const std::vector<Eigen::Vector3f>& cloud) const {
    return cfg.drop_moving && !cfg.planar_scan ? moving.standing(cloud) : cloud;
  }

  /// The registration lost the scan, or slid where the robot's odometry says it could not have
  /// gone: the pose follows the odometry (degraded, so the backend weighs it less) and no tracking
  /// loss reaches the pipeline (ADR-0071). After a loss (`restart_pts`) the local map, which no
  /// longer matches, starts again from this scan; a keyframe is made once the robot has moved.
  FrontendResult& bridge(const gtsam::Pose3& new_base, Timestamp stamp, FrontendResult& res,
                         const std::vector<Eigen::Vector3f>* restart_pts) {
    res.delta = T_odom_base.between(new_base);
    res.T_odom_base = new_base;
    res.valid = true;
    res.quality.state = TrackingState::Degraded;
    last_quality = res.quality;
    velocity = res.delta;
    velocity_dt = pose_stamp > 0 && stamp > pose_stamp ? (stamp - pose_stamp) * 1e-9 : 0.0;
    recent.clear();
    recent.push_back({stamp, new_base});
    T_odom_base = new_base;
    last_stamp = stamp;
    pose_stamp = stamp;
    lost_count = 0;
    vwin.clear();  // a pose the registration did not give
    settled_off.clear();
    heading_past.clear();
    if (restart_pts) {
      const gtsam::Pose3 T_ol = new_base * T_base_lidar;
      const gtsam::Pose3 rel = last_keyframe_pose.between(T_ol);
      Keyframe kf{T_ol, keyframe_cloud(*restart_pts)};
      keyframes.clear();
      still_seen.reset();
      keyframes.push_back(kf);
      rebuild_map(T_ol);
      if (rel.translation().norm() > cfg.keyframe_translation ||
          gtsam::Rot3::Logmap(rel.rotation()).norm() * 180.0 / M_PI > cfg.keyframe_rotation_deg) {
        last_keyframe_pose = T_ol;
        last_kf_cloud = kf.cloud;
        last_kf_intensity = kf_intensity;
        res.is_keyframe = true;
      }
    }
    return res;
  }

  void rebuild_map(const gtsam::Pose3& T_odom_lidar_now) {
    std::vector<Eigen::Vector3f> pts;
    for (const auto& kf : keyframes) {
      if ((kf.T_odom_lidar.translation() - T_odom_lidar_now.translation()).norm() > cfg.map_radius)
        continue;
      const auto w = transform_points(kf.cloud, kf.T_odom_lidar.matrix());
      pts.insert(pts.end(), w.begin(), w.end());
    }
    const auto ds = voxel_downsample(pts, cfg.map_voxel);
    const auto h = registration_points(
        ds, cfg, T_odom_lidar_now.rotation().matrix() * Eigen::Vector3d::UnitZ());
    small_gicp::PointCloud raw(h);
    auto res = preprocess(raw, cfg.map_voxel * 0.5, cfg.num_neighbors, cfg.threads);
    map_cloud = res.first;
    map_tree = res.second;
  }
};

LidarFrontend::LidarFrontend(const LidarFrontendConfig& config, const gtsam::Pose3& T_base_lidar)
    : impl_(std::make_unique<Impl>()) {
  impl_->cfg = config;
  MovingPointsConfig moving = config.moving;
  moving.threads = std::max(1, config.threads);
  impl_->moving = MovingPoints(moving);
  impl_->T_base_lidar = T_base_lidar;
}
LidarFrontend::~LidarFrontend() = default;

TrackingQuality LidarFrontend::quality() const { return impl_->last_quality; }
const std::vector<Eigen::Vector3f>& LidarFrontend::last_keyframe_cloud() const {
  return impl_->last_kf_cloud;
}
const std::vector<float>& LidarFrontend::last_keyframe_intensity() const {
  return impl_->last_kf_intensity;
}

void LidarFrontend::request_keyframe() { impl_->force_kf = true; }

void LidarFrontend::moved(const gtsam::Pose3& M) {
  auto& s = *impl_;
  for (auto& kf : s.keyframes) kf.T_odom_lidar = M * kf.T_odom_lidar;
  for (auto& r : s.recent) r.pose = M * r.pose;
  if (s.still_refused) s.still_refused->second = M * s.still_refused->second;
  s.T_odom_base = M * s.T_odom_base;
  s.last_keyframe_pose = M * s.last_keyframe_pose;
  s.moving.moved(M);
  s.vwin.clear();  // heights along another vertical
  s.imu_stamp = 0;
  if (s.map_cloud) s.rebuild_map(s.T_odom_base * s.T_base_lidar);
}

void LidarFrontend::reset(const gtsam::Pose3& T_init) {
  auto& s = *impl_;
  s.keyframes.clear();
  s.moving.clear();
  s.still_seen.reset();
  s.map_cloud.reset();
  s.map_tree.reset();
  s.initialized = false;
  s.T_odom_base = T_init;
  s.velocity = gtsam::Pose3();
  s.velocity_dt = 0.0;
  s.recent.clear();
  // A restart puts the base where it was at the last scan the pipeline placed.
  s.recent.push_back({s.last_stamp, T_init});
  s.pose_stamp = s.last_stamp;
  s.lost_count = 0;
  s.vwin.clear();
  s.imu_stamp = 0;
  s.last_quality = TrackingQuality();
  s.last_kf_cloud.clear();
  s.last_kf_intensity.clear();
}

namespace {

/// The two clouds of a registration, downsampled, with normals and the target's kd-tree.
struct PreparedPair {
  std::pair<std::shared_ptr<Cloud>, std::shared_ptr<Tree>> target, source;
};

PreparedPair prepare(const std::vector<Eigen::Vector3f>& target,
                     const std::vector<Eigen::Vector3f>& source, const LidarFrontendConfig& cfg) {
  // Both clouds are in sensor frames whose z is the sensor's (a planar scanner's plane, level).
  const auto t_h = registration_points(voxel_downsample(target, cfg.scan_voxel), cfg);
  const auto s_h = registration_points(voxel_downsample(source, cfg.scan_voxel), cfg);
  small_gicp::PointCloud t_raw(t_h), s_raw(s_h);
  return {preprocess(t_raw, cfg.scan_voxel * 0.5, cfg.num_neighbors, cfg.threads),
          preprocess(s_raw, cfg.scan_voxel * 0.5, cfg.num_neighbors, cfg.threads)};
}

LidarFrontend::RegistrationOutput register_prepared(const PreparedPair& c, const gtsam::Pose3& init,
                                                    const LidarFrontendConfig& cfg) {
  LidarFrontend::RegistrationOutput out;
  const auto& tp = c.target;
  const auto& sp = c.source;
  const auto r = align_gicp(*tp.first, *sp.first, *tp.second, to_iso(init), cfg.max_correspondence,
                            cfg.max_iterations, cfg.threads, cfg.planar_scan);
  out.T_target_source = from_iso(r.T_target_source);
  out.converged = r.converged;
  out.hessian = r.H;
  const double n_src = static_cast<double>(sp.first->size());
  out.quality.inliers = static_cast<int>(r.num_inliers);
  out.quality.fitness = n_src > 0 ? r.num_inliers / n_src : 0.0;
  out.mean_error = r.num_inliers ? r.error / r.num_inliers : 0.0;
  Eigen::Matrix<double, 6, 6> Hn = r.H / std::max<double>(1.0, r.num_inliers);
  spectrum(Hn, &out.quality.min_eigenvalue, &out.quality.hessian_condition, cfg.planar_scan);
  out.quality.state = out.quality.fitness < cfg.min_fitness ? TrackingState::Lost
                      : out.quality.min_eigenvalue < cfg.degeneracy_threshold
                          ? TrackingState::Degraded
                          : TrackingState::Good;
  return out;
}

}  // namespace

struct LidarFrontend::PreparedClouds {
  bool too_small = false;  ///< fewer than 50 points on either side: not registered
  PreparedPair pair;
};

std::shared_ptr<const LidarFrontend::PreparedClouds> LidarFrontend::prepare_clouds(
    const std::vector<Eigen::Vector3f>& target, const std::vector<Eigen::Vector3f>& source,
    const LidarFrontendConfig& cfg) {
  auto out = std::make_shared<PreparedClouds>();
  out->too_small = target.size() < 50 || source.size() < 50;
  if (!out->too_small) out->pair = prepare(target, source, cfg);
  return out;
}

LidarFrontend::RegistrationOutput LidarFrontend::register_clouds(
    const std::vector<Eigen::Vector3f>& target, const std::vector<Eigen::Vector3f>& source,
    const gtsam::Pose3& init, const LidarFrontendConfig& cfg) {
  return register_clouds(*prepare_clouds(target, source, cfg), init, cfg);
}

LidarFrontend::RegistrationOutput LidarFrontend::register_clouds(const PreparedClouds& clouds,
                                                                 const gtsam::Pose3& init,
                                                                 const LidarFrontendConfig& cfg) {
  if (clouds.too_small) {
    RegistrationOutput out;
    out.T_target_source = init;
    out.quality.state = TrackingState::Lost;
    return out;
  }
  return register_prepared(clouds.pair, init, cfg);
}

std::optional<LidarFrontend::RegistrationOutput> LidarFrontend::rival_solution(
    const std::vector<Eigen::Vector3f>& target, const std::vector<Eigen::Vector3f>& source,
    const RegistrationOutput& best, const LidarFrontendConfig& cfg, const RivalSearch& search) {
  if (search.steps <= 0) return std::nullopt;
  return rival_solution(*prepare_clouds(target, source, cfg), best, cfg, search);
}

std::optional<LidarFrontend::RegistrationOutput> LidarFrontend::rival_solution(
    const PreparedClouds& clouds, const RegistrationOutput& best, const LidarFrontendConfig& cfg,
    const RivalSearch& search) {
  if (search.steps <= 0 || clouds.too_small) return std::nullopt;
  const PreparedPair& c = clouds.pair;
  // The target's horizontal axes: the longer first (a corridor's).
  Eigen::Vector2d mean = Eigen::Vector2d::Zero();
  const auto& tpts = c.target.first->points;
  for (const auto& p : tpts) mean += p.head<2>();
  mean /= std::max<double>(1.0, static_cast<double>(tpts.size()));
  Eigen::Matrix2d cov = Eigen::Matrix2d::Zero();
  for (const auto& p : tpts) {
    const Eigen::Vector2d d = p.head<2>() - mean;
    cov += d * d.transpose();
  }
  const Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> es(cov);
  const Eigen::Vector2d major = es.eigenvectors().col(1), minor = es.eigenvectors().col(0);
  std::vector<gtsam::Pose3> seeds;
  const auto shifted = [&](const Eigen::Vector2d& axis, double d) {
    return gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(d * axis.x(), d * axis.y(), 0.0)) *
           best.T_target_source;
  };
  for (int k = 1; k <= search.steps; ++k)
    for (const double sign : {1.0, -1.0}) seeds.push_back(shifted(major, sign * k * search.step));
  for (int k = 1; k <= std::max(1, search.steps / 2); ++k)
    for (const double sign : {1.0, -1.0}) seeds.push_back(shifted(minor, sign * k * search.step));
  for (const double turn : {0.5 * M_PI, M_PI, 1.5 * M_PI})
    seeds.push_back(best.T_target_source *
                    gtsam::Pose3(gtsam::Rot3::Yaw(turn), gtsam::Point3(0, 0, 0)));
  // Each solution is judged by what the target saw from its origin: a range image of its points
  // (the nearest per bin). A source point in a bin where the target has a return about as far
  // agrees with it; one nearer than the target's return, in space the target saw through,
  // contradicts it; one farther (behind what the target saw) or in an empty bin (past its range,
  // between a LiDAR's rings) says nothing. A scan shifted to a repeated place agrees where the
  // two overlap and is silent past the candidate's range; one slid along a room's walls has the
  // room's end, or its furniture, where the target saw through.
  const double az_res = search.bin_deg * M_PI / 180.0, el_res = az_res;
  const int n_az = static_cast<int>(std::ceil(2.0 * M_PI / az_res));
  const int n_el = static_cast<int>(std::ceil(M_PI / el_res));
  // Built the first time a candidate needs it: per bin, the range its centre ray meets the
  // target's surface at and the target point (its plane) that surface is.
  std::vector<float> image;
  std::vector<int> owner;
  const auto bin = [&](const Eigen::Vector3d& p, double* range) -> long {
    *range = p.norm();
    if (*range < 1e-6) return -1;
    const int ia =
        std::clamp(static_cast<int>((std::atan2(p.y(), p.x()) + M_PI) / az_res), 0, n_az - 1);
    const int ie = std::clamp(
        static_cast<int>((std::asin(std::clamp(p.z() / *range, -1.0, 1.0)) + 0.5 * M_PI) / el_res),
        0, n_el - 1);
    return static_cast<long>(ie) * n_az + ia;
  };
  // Each point stands for the surface around it: a disc a voxel across on its plane (its normal),
  // drawn into the bins it covers at the range where their rays meet it, nearest kept. A disc,
  // not the point alone (a voxel's points are far apart at short range), and on its plane (a
  // floor seen at a grazing angle does not stretch past the LiDAR's lowest ring).
  const auto draw = [&] {
    image.assign(static_cast<size_t>(n_az) * static_cast<size_t>(n_el),
                 std::numeric_limits<float>::infinity());
    owner.assign(image.size(), -1);
    std::vector<double> ca(static_cast<size_t>(n_az)), sa(ca.size()), ce(static_cast<size_t>(n_el)),
        se(ce.size());
    for (long a = 0; a < n_az; ++a) {
      ca[static_cast<size_t>(a)] = std::cos((a + 0.5) * az_res - M_PI);
      sa[static_cast<size_t>(a)] = std::sin((a + 0.5) * az_res - M_PI);
    }
    for (long e = 0; e < n_el; ++e) {
      ce[static_cast<size_t>(e)] = std::cos((e + 0.5) * el_res - 0.5 * M_PI);
      se[static_cast<size_t>(e)] = std::sin((e + 0.5) * el_res - 0.5 * M_PI);
    }
    const auto& tcl = *c.target.first;
    const auto& tree = *c.target.second;
    const double radius = cfg.scan_voxel;
    const int k_nb = std::max(5, cfg.num_neighbors);
    std::vector<size_t> nb(static_cast<size_t>(k_nb));
    std::vector<double> nb_d2(nb.size());
    const double min_spread2 = search.min_spread * search.min_spread;
    const double reach2 = 4.0 * cfg.scan_voxel * cfg.scan_voxel;
    for (size_t i = 0; i < tcl.size(); ++i) {
      const Eigen::Vector3d p = tcl.points[i].head<3>();
      const Eigen::Vector3d n = tcl.normals[i].head<3>();
      // Only a point the target saw as a patch, its neighbours spread across the view in both
      // directions, has a plane: those of one ring (a far floor, a wall far along a corridor) lie
      // on a line of the view, tilted or not, their normal any direction across it, and its disc
      // would stand across the space the target saw through.
      // The neighbours within two voxels: farther ones are other surfaces (at the end of a
      // corridor the nearest ones of a point of its floor are its walls and its ceiling).
      const size_t found = tree.knn_search(tcl.points[i], k_nb, nb.data(), nb_d2.data());
      const double az0 = std::atan2(p.y(), p.x());
      const double el0 = std::atan2(p.z(), p.head<2>().norm());
      Eigen::Vector2d mean = Eigen::Vector2d::Zero();
      std::vector<Eigen::Vector2d> view;
      for (size_t j = 0; j < found; ++j) {
        if (nb_d2[j] > reach2) continue;
        const Eigen::Vector3d v = tcl.points[nb[j]].head<3>();
        view.emplace_back(std::remainder(std::atan2(v.y(), v.x()) - az0, 2.0 * M_PI),
                          std::atan2(v.z(), v.head<2>().norm()) - el0);
        mean += view.back();
      }
      if (view.size() < 5) continue;
      mean /= static_cast<double>(view.size());
      Eigen::Matrix2d cov = Eigen::Matrix2d::Zero();
      for (const auto& v : view) cov += (v - mean) * (v - mean).transpose();
      const Eigen::Vector2d ev = Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d>(cov).eigenvalues();
      if (!(ev(0) >= min_spread2 * ev(1))) continue;
      double r = 0;
      const long k = bin(p, &r);
      if (k < 0) continue;
      const long ia = k % n_az, ie = k / n_az;
      const double half = std::min(0.25, std::atan2(radius, r));
      const long de = static_cast<long>(std::ceil(half / el_res));
      const long da = std::min<long>(
          n_az / 2, static_cast<long>(
                        std::ceil(half / (az_res * std::max(0.05, ce[static_cast<size_t>(ie)])))));
      const double np = n.dot(p);
      for (long e = std::max(0L, ie - de); e <= std::min<long>(n_el - 1, ie + de); ++e) {
        const double cee = ce[static_cast<size_t>(e)], see = se[static_cast<size_t>(e)];
        for (long a = ia - da; a <= ia + da; ++a) {
          const size_t aw = static_cast<size_t>((a + n_az) % n_az);
          const Eigen::Vector3d u(cee * ca[aw], cee * sa[aw], see);
          const double nu = n.dot(u);
          if (std::abs(nu) < 1e-3) continue;
          const double t = np / nu;
          if (t <= 0 || (t * u - p).norm() > radius) continue;
          const size_t at = static_cast<size_t>(e * n_az) + aw;
          if (t < image[at]) {
            image[at] = static_cast<float>(t);
            owner[at] = static_cast<int>(i);
          }
        }
      }
    }
  };
  // The share of the source's points the target contradicts, of those it agrees with or
  // contradicts (the rest it says nothing of). A point is judged against the plane of the surface
  // its bin sees, not the range of the bin's centre ray: across a bin a wall seen at a grazing
  // angle spans metres of range, and a scan from another viewpoint samples it elsewhere in the
  // bin than the target did.
  const auto& spts = c.source.first->points;
  const auto contradicted = [&](const gtsam::Pose3& T_ts) {
    if (image.empty()) draw();
    const Eigen::Matrix4d T = T_ts.matrix();
    const auto& tcl = *c.target.first;
    double agree = 0, contradict = 0;
    for (const auto& p : spts) {
      double r = 0;
      const Eigen::Vector3d q = (T * Eigen::Vector4d(p.x(), p.y(), p.z(), 1.0)).head<3>();
      const long k = bin(q, &r);
      if (k < 0) continue;
      const int i = owner[static_cast<size_t>(k)];
      if (i < 0) continue;
      const Eigen::Vector3d pt = tcl.points[static_cast<size_t>(i)].head<3>();
      Eigen::Vector3d n = tcl.normals[static_cast<size_t>(i)].head<3>();
      if (n.dot(pt) > 0) n = -n;       // towards the target's origin
      const double d = n.dot(q - pt);  // > 0: on the target's side of its surface
      if (std::abs(d) <= search.range_tolerance)
        agree += 1;
      else if (d > 0)
        contradict += 1;
    }
    return agree + contradict > 0 ? contradict / (agree + contradict) : 1.0;
  };
  // And on the points that overlap: within `tight_correspondence` of the target. With the
  // registration's own reach the points of a shifted scan past the candidate's find a partner
  // too, a metre off, and their residual hides how well the rest fits.
  LidarFrontendConfig tight = cfg;
  tight.max_correspondence = search.tight_correspondence;
  tight.max_iterations = 5;
  tight.min_fitness = 0.0;
  const auto b = register_prepared(c, best.T_target_source, tight);
  std::optional<double> b_contradicted;
  const double max_error =
      std::max(search.error_ratio * b.mean_error, b.mean_error + search.error_margin);
  const double min_turn = search.min_turn_deg * M_PI / 180.0;
  std::vector<gtsam::Pose3> judged{b.T_target_source};
  const auto known = [&](const gtsam::Pose3& T) {
    for (const auto& J : judged) {
      const gtsam::Pose3 d = J.between(T);
      if (d.translation().norm() < search.min_offset &&
          gtsam::Rot3::Logmap(d.rotation()).norm() < min_turn)
        return true;
    }
    return false;
  };
  // From a seed a solution is reached in a few iterations (a step is within the registration's
  // reach); one still far after `seed_iterations` is no rival. Reached with a share of the source's
  // points (`seed_stride`), judged with all: the search cost a loop's verification several times
  // over (a hand-held rig's run three times as long).
  LidarFrontendConfig from_seed = cfg;
  from_seed.max_iterations = search.seed_iterations;
  PreparedPair coarse = c;
  if (search.seed_stride > 1) {
    const Cloud& all = *c.source.first;
    const size_t stride = static_cast<size_t>(search.seed_stride);
    auto some = std::make_shared<Cloud>();
    some->resize((all.size() + stride - 1) / stride);
    for (size_t i = 0, j = 0; i < all.size(); i += stride, ++j) {
      some->points[j] = all.points[i];
      if (!all.normals.empty()) some->normals[j] = all.normals[i];
      if (!all.covs.empty()) some->covs[j] = all.covs[i];
    }
    coarse.source.first = some;
  }
  for (const auto& seed : seeds) {
    const auto wide = register_prepared(coarse, seed, from_seed);
    if (wide.quality.state == TrackingState::Lost) continue;
    if (known(wide.T_target_source)) continue;  // back to the best, or a solution already judged
    auto r = register_prepared(c, wide.T_target_source, tight);
    if (known(r.T_target_source)) continue;  // the best again, or a solution already judged
    judged.push_back(r.T_target_source);
    if (r.quality.fitness < search.min_fitness || r.mean_error > max_error) continue;
    if (!b_contradicted) b_contradicted = contradicted(b.T_target_source);
    if (contradicted(r.T_target_source) <= *b_contradicted + search.contradiction_margin) return r;
  }
  return std::nullopt;
}

namespace {

/// The sensor pose with the base's roll and pitch bounded by gravity (`up_base`, from the IMU):
/// within `max_tilt_error_deg` they are the registration's own, beyond it the smallest rotation
/// brings them back to the bound; heading and sensor position (what the registration measures)
/// kept.
gtsam::Pose3 level_lidar(const gtsam::Pose3& T_ol, const gtsam::Pose3& T_base_lidar,
                         const Eigen::Vector3d& up_base, double max_tilt_error_deg,
                         bool tilt_only) {
  const gtsam::Rot3 R_base = T_ol.rotation() * T_base_lidar.rotation().inverse();
  const Eigen::Vector3d up_now = R_base.matrix().transpose() * Eigen::Vector3d::UnitZ();
  const Eigen::Vector3d up_imu = up_base.normalized();
  const double bound = max_tilt_error_deg * M_PI / 180.0;
  if (tilt_only) {
    // The size of the tilt only: the registration's, up to the IMU's plus the bound, in the
    // direction the registration has it.
    const double tilt_now = std::acos(std::clamp(up_now.z(), -1.0, 1.0));
    const double tilt_max = std::acos(std::clamp(up_imu.z(), -1.0, 1.0)) + bound;
    const Eigen::Vector2d h = up_now.head<2>();
    if (tilt_now <= tilt_max || h.norm() < 1e-9) return T_ol;
    const Eigen::Vector2d d = h.normalized();
    const Eigen::Vector3d up_target(std::sin(tilt_max) * d.x(), std::sin(tilt_max) * d.y(),
                                    std::cos(tilt_max));
    return gtsam::Pose3(level_to(R_base, up_target) * T_base_lidar.rotation(), T_ol.translation());
  }
  const double angle = std::acos(std::clamp(up_now.dot(up_imu), -1.0, 1.0));
  if (angle <= bound) return T_ol;
  const Eigen::Vector3d axis = up_imu.cross(up_now).normalized();
  const Eigen::Vector3d up_target = Eigen::AngleAxisd(bound, axis) * up_imu;
  return gtsam::Pose3(level_to(R_base, up_target) * T_base_lidar.rotation(), T_ol.translation());
}

constexpr Timestamp kClimbNs = 1'000'000'000;  // the robot's odometry over a second (ADR-0265)

/// The robot's odometry climbs or goes down as on stairs over `recent` (its last second), the base
/// tilted as on them. Wheels measured in the plane never climb.
bool on_stairs(const std::deque<OdomMeasurement>& recent, const gtsam::Rot3& R_odom_base) {
  constexpr double kMinS = 0.5, kRate = 0.1, kSlope = 0.2;  // s, m/s, m per m in plan
  constexpr double kTilt = 10.0 * M_PI / 180.0;             // a ramp of a building is under it
  if (recent.size() < 3) return false;
  const double dt = (recent.back().stamp - recent.front().stamp) * 1e-9;
  const Eigen::Vector3d d = recent.back().pose.translation() - recent.front().pose.translation();
  return dt > kMinS && std::abs(d.z()) >= kRate * dt &&
         std::abs(d.z()) > kSlope * d.head<2>().norm() &&
         R_odom_base.matrix()(2, 2) < std::cos(kTilt);
}

}  // namespace

FrontendResult LidarFrontend::process(const SensorFrame& frame) {
  auto& s = *impl_;
  FrontendResult res;
  if (!frame.lidar) return res;
  const LidarScan& scan = *frame.lidar;
  // The robot's own odometry (ADR-0071): its motion since the previous scan, when it has both.
  std::optional<gtsam::Pose3> ext_delta;
  double ext_dt = 0;
  if (frame.odom && s.last_ext) {
    ext_delta = s.last_ext->pose.between(frame.odom->pose);
    ext_dt = (frame.odom->stamp - s.last_ext->stamp) * 1e-9;
  }
  if (!ext_delta) s.ext_recent.clear();
  if (frame.odom) s.ext_recent.push_back(*frame.odom);
  while (!s.ext_recent.empty() && s.ext_recent.back().stamp - s.ext_recent.front().stamp > kClimbNs)
    s.ext_recent.pop_front();
  s.last_ext = frame.odom ? std::optional<OdomMeasurement>(*frame.odom) : std::nullopt;
  // A ground robot standing still by its wheels and its gyroscope, for `still_for_s` (ADR-0206).
  bool still = false;
  if (s.cfg.ground_contact && s.cfg.still_for_s >= 0.0 && ext_delta && ext_dt > 1e-3) {
    const auto turn = [](const gtsam::Rot3& R) { return gtsam::Rot3::Logmap(R).norm(); };
    still = ext_delta->translation().norm() <= s.cfg.still_speed * ext_dt &&
            turn(ext_delta->rotation()) <= s.cfg.still_turn * ext_dt &&
            (!frame.gyro_delta || turn(*frame.gyro_delta) <= s.cfg.still_gyro_turn * ext_dt);
  }
  if (!still) {
    s.still_since.reset();
    s.still_refused.reset();
  } else if (!s.still_since) {
    s.still_since = frame.stamp;
  }
  still = still && (frame.stamp - *s.still_since) * 1e-9 >= s.cfg.still_for_s;

  // Range filter (+ deskew to the scan-start frame: by the robot's odometry when there is one,
  // else at constant velocity; its turn by the gyroscope when it covers the sweep, ADR-0188).
  const bool can_deskew = s.cfg.deskew && !scan.time_offsets_s.empty() && s.last_stamp > 0;
  const double dt_scan = s.last_stamp > 0 ? (frame.stamp - s.last_stamp) * 1e-9 : 0.1;
  gtsam::Vector6 twist = gtsam::Vector6::Zero();  // per-second body twist in the lidar frame
  if (can_deskew && ext_delta && ext_dt > 1e-3) {
    twist = gtsam::Pose3::Logmap(s.T_base_lidar.inverse() * *ext_delta * s.T_base_lidar) / ext_dt;
  } else if (can_deskew && dt_scan > 1e-3) {
    // The velocity's own time, not the time since the last scan: after a gap that is many scans'.
    const gtsam::Pose3 vel_lidar = s.T_base_lidar.inverse() * s.velocity * s.T_base_lidar;
    twist = gtsam::Pose3::Logmap(vel_lidar) / (s.velocity_dt > 0.0 ? s.velocity_dt : dt_scan);
  }
  // The gyroscope's turn over the sweep: between its samples, at the turn's rate there.
  const auto& turns = frame.sweep_turn;
  const bool gyro_deskew = can_deskew && turns.size() >= 2 && frame.sweep_turn_step > 0.0;
  std::vector<gtsam::Vector3> turn_steps;
  if (gyro_deskew)
    for (size_t k = 0; k + 1 < turns.size(); ++k)
      turn_steps.push_back(gtsam::Rot3::Logmap(turns[k].between(turns[k + 1])));
  const auto base_turn = [&](double t) {
    const double at =
        std::clamp(t / frame.sweep_turn_step, 0.0, static_cast<double>(turns.size() - 1));
    const size_t k = std::min(static_cast<size_t>(at), turns.size() - 2);
    return turns[k] * gtsam::Rot3::Expmap((at - static_cast<double>(k)) * turn_steps[k]);
  };
  const gtsam::Pose3 T_lidar_base_dsk = s.T_base_lidar.inverse();
  std::vector<Eigen::Vector3f> pts;
  pts.reserve(scan.points.size());
  const bool lit = scan.intensities.size() == scan.points.size();
  s.scan_intensity.clear();
  for (size_t i = 0; i < scan.points.size(); ++i) {
    const float r = scan.points[i].norm();
    // A null point is a ray without return, whatever `min_range` (audit PIPE-13: with it at 0 they
    // piled up in the sensor's place).
    if (r < s.cfg.min_range || r > s.cfg.max_range || !(r > 0.0f)) continue;
    if (lit) s.scan_intensity.push_back(scan.intensities[i]);
    if (can_deskew && i < scan.time_offsets_s.size()) {
      // The point was measured in the sensor frame at t_i; express it in the frame at scan start.
      const double t = scan.time_offsets_s[i];
      gtsam::Pose3 T_start_i = gtsam::Pose3::Expmap(twist * t);
      if (gyro_deskew) {  // the base's turn by the gyroscope, its translation by the velocity
        const gtsam::Pose3 T_base_i = s.T_base_lidar * T_start_i * T_lidar_base_dsk;
        T_start_i =
            T_lidar_base_dsk * gtsam::Pose3(base_turn(t), T_base_i.translation()) * s.T_base_lidar;
      }
      const Eigen::Vector3d pv = scan.points[i].cast<double>();
      pts.push_back(T_start_i.transformFrom(pv).cast<float>());
    } else {
      pts.push_back(scan.points[i]);
    }
  }
  // A confined space (with hysteresis: in once the scan is within the range, out once it sees twice
  // as far, since the door of a cabin, half open, still shows mostly the cabin and the registration
  // turns wrong there) is sampled twice as finely: a cabin of 1.5 m is about a hundred cells of
  // 0.4 m, and below that the scan is not tracked at all.
  // In once every scan of a sweep is: a LiDAR that sweeps at 10 Hz and sends 20 scans a second sees
  // the floor by it in one and the room in the next (a Go2's Mid-360, in an open hall).
  constexpr Timestamp kSweep = 90'000'000;  // ns: at 10 Hz, the scan alone
  s.near.emplace_back(frame.stamp, confined_scan(pts, s.cfg.confined_range));
  while (frame.stamp - s.near.front().first > kSweep) s.near.pop_front();
  res.confined = s.confined ? confined_scan(pts, 2.0 * s.cfg.confined_range)
                            : std::all_of(s.near.begin(), s.near.end(),
                                          [](const auto& scan) { return scan.second; });
  if (s.confined && !res.confined) {
    s.left_confined = frame.stamp;
    s.left_confined_at = s.T_odom_base.translation().head<2>();
  }
  const bool entering = !s.confined && res.confined;
  s.confined = res.confined;
  const bool gyro_led = res.confined && frame.gyro_delta;
  // The turn since the last scan by the gyroscope. Into a confined space, from the heading the
  // scans had settled at, not from the last one's: in a manoeuvre a registration's swings a degree
  // or two and comes back, and in there nothing would bring it back (ADR-0222).
  gtsam::Rot3 gyro_turn = frame.gyro_delta.value_or(gtsam::Rot3());
  const auto swing = frame.gyro_delta ? s.heading_swing(frame.stamp) : std::nullopt;
  const auto turn_from_settled = [&] {
    if (!swing) return;
    const gtsam::Rot3& R = s.T_odom_base.rotation();
    gyro_turn =
        gtsam::Rot3::ClosestTo((R.inverse() * gtsam::Rot3::Yaw(-*swing) * R * gyro_turn).matrix());
  };
  if (entering && gyro_led) turn_from_settled();
  const auto cloud = voxel_downsample(pts, gyro_led ? 0.5 * s.cfg.scan_voxel : s.cfg.scan_voxel);
  const gtsam::Pose3 T_lidar_base = s.T_base_lidar.inverse();
  // Where the robot's odometry puts the base, its attitude bounded by the IMU's gravity when there
  // is one: the pose of a scan the registration cannot place.
  const auto odometry_pose = [&] {
    gtsam::Pose3 T_ol = s.T_odom_base * *ext_delta * s.T_base_lidar;
    if (frame.up_base)
      T_ol = level_lidar(T_ol, s.T_base_lidar, *frame.up_base, s.cfg.max_tilt_error_deg,
                         frame.up_tilt_only);
    return T_ol * T_lidar_base;
  };
  if (static_cast<int>(cloud.size()) < s.cfg.min_points) {
    // Also before a local map (restarted in an elevator cabin, the LiDAR's minimum range leaving
    // too little of it): the first scan that has enough starts the map where the wheels are.
    if (ext_delta) {
      res.quality.state = TrackingState::Lost;
      return s.bridge(odometry_pose(), frame.stamp, res, nullptr);
    }
    s.last_quality.state = TrackingState::Lost;
    res.quality = s.last_quality;
    return res;
  }

  if (!s.initialized && s.unobserved_since != 0 && !ext_delta && !s.cfg.planar_scan) {
    // Lost to a direction no scan observed (the restart keeps that): a map started here would be
    // lost again a second later. It starts once the scan sees every direction.
    auto sp0 = preprocess(small_gicp::PointCloud(registration_points(cloud, s.cfg)),
                          s.cfg.scan_voxel * 0.5, s.cfg.num_neighbors, s.cfg.threads);
    const Observability o = observability(*sp0.first);
    if (o.translation_facing.minCoeff() < s.cfg.min_facing_points ||
        (o.rotation_facing.minCoeff() < s.cfg.min_facing_points && !frame.gyro_delta)) {
      s.last_quality.state = TrackingState::Lost;
      s.last_quality.translation_facing = o.translation_facing.minCoeff();
      s.last_quality.rotation_facing = o.rotation_facing.minCoeff();
      res.quality = s.last_quality;
      return res;
    }
    s.unobserved_since = 0;
  }
  if (!s.initialized) {
    // Started some scans after the restart (they were not tracked): moved by the wheels since, or
    // turned by the gyroscope.
    if (ext_delta)
      s.T_odom_base = odometry_pose();
    else if (gyro_led)
      s.T_odom_base = s.T_odom_base * gtsam::Pose3(gyro_turn, gtsam::Point3(0, 0, 0));
    const gtsam::Pose3 T_ol = s.T_odom_base * s.T_base_lidar;
    Impl::Keyframe kf{T_ol, s.keyframe_cloud(pts)};
    s.keyframes.push_back(kf);
    s.rebuild_map(T_ol);
    s.initialized = true;
    s.last_keyframe_pose = T_ol;
    s.last_stamp = frame.stamp;
    s.pose_stamp = frame.stamp;
    // The velocity starts from this scan: the motion since the restart is not a scan's.
    s.recent.clear();
    s.recent.push_back({frame.stamp, s.T_odom_base});
    s.last_kf_cloud = kf.cloud;
    s.last_kf_intensity = s.kf_intensity;
    s.last_quality = TrackingQuality();
    res.valid = true;
    res.is_keyframe = true;
    res.T_odom_base = s.T_odom_base;
    res.quality = s.last_quality;
    return res;
  }

  // Predict with the robot's odometry when there is one, else at constant velocity over the time
  // since the last pose (ADR-0182), then register against the local map. In a confined space the
  // rotation is the gyroscope's and only the translation is registered. Out of one the gyroscope
  // does not predict: on hand-held recordings its turn made the registration's start worse (16
  // Elevator-VIGS rides: their height errors summed 6.5 -> 7.6 m, one level more).
  const double since_pose = s.pose_stamp > 0 && frame.stamp > s.pose_stamp
                                ? (frame.stamp - s.pose_stamp) * 1e-9
                                : dt_scan;
  const gtsam::Pose3 motion = ext_delta ? *ext_delta : s.motion_over(since_pose);
  const auto gyro_pred = [&] {
    return s.T_odom_base * gtsam::Pose3(gyro_turn, motion.translation()) * s.T_base_lidar;
  };
  const gtsam::Pose3 pred_lidar = gyro_led ? gyro_pred() : s.T_odom_base * motion * s.T_base_lidar;
  const auto h = registration_points(s.standing(cloud), s.cfg);
  small_gicp::PointCloud raw(h);
  auto sp = preprocess(raw, s.cfg.scan_voxel * 0.5, s.cfg.num_neighbors, s.cfg.threads);
  const bool planar = s.cfg.planar_scan;
  auto r = gyro_led
               ? align_gicp_translation(*s.map_cloud, *sp.first, *s.map_tree, to_iso(pred_lidar),
                                        s.cfg.max_correspondence, s.cfg.max_iterations,
                                        s.cfg.threads, planar)
               : align_gicp(*s.map_cloud, *sp.first, *s.map_tree, to_iso(pred_lidar),
                            s.cfg.max_correspondence, s.cfg.max_iterations, s.cfg.threads, planar);
  // Further from the prediction than a body can move in a scan: the scan came into sight of what it
  // had not seen (a landing's upper flight), and matched up to `max_correspondence` away the points
  // that have nothing to match. Registered again to what is near, it is there if more of its points
  // lie on the map (ADR-0250). Only with a gyroscope: without one the turn is a guess, and the
  // simulator's stairs tilted the map.
  // So too where its height leaves the IMU's: on a landing it slipped 0.22 m in a scan, which a
  // body can do, and the IMU had not felt (ADR-0259). The IMU's height is the last second's scans'
  // carried on: where those jump about, it tells nothing.
  const auto off_the_imu = [&] {
    constexpr double kOff = 0.15;      // m: over a scan the two differ by a few centimetres
    constexpr double kScatter = 0.03;  // m, a fifth of it
    if (!frame.vertical_accel || s.imu_stamp <= 0 || frame.stamp <= s.imu_stamp || res.confined ||
        !s.vertical_fit_ok(frame.stamp))
      return false;
    const double dt = (frame.stamp - s.imu_stamp) * 1e-9;
    const double a = *frame.vertical_accel - s.az_offset;
    double scatter = 0.0;
    const double z = s.vertical_fit(frame.stamp, &scatter) + s.imu_v * dt + 0.5 * a * dt * dt;
    const gtsam::Pose3 base = from_iso(r.T_target_source) * s.T_base_lidar.inverse();
    return scatter < kScatter && std::abs(base.z() - z) > kOff;
  };
  if (s.cfg.max_acceleration > 0 && frame.gyro_delta &&
      (from_iso(r.T_target_source).range(pred_lidar) >
           s.cfg.max_acceleration * since_pose * since_pose ||
       off_the_imu())) {
    const double near = std::min(kNearM, s.cfg.max_correspondence);
    // Turned as the gyroscope measured, its position only: the near points turned it too, by
    // degrees in a scan.
    const auto again =
        align_gicp_translation(*s.map_cloud, *sp.first, *s.map_tree, to_iso(gyro_pred()), near,
                               s.cfg.max_iterations, s.cfg.threads, planar);
    const auto on_map = [&](const Eigen::Isometry3d& T) {
      return points_on_map(*s.map_cloud, *s.map_tree, *sp.first, T, s.cfg.scan_voxel);
    };
    // Counts of points: a difference under twice their square root is chance.
    const double far = on_map(r.T_target_source);
    if (on_map(again.T_target_source) > far + 2.0 * std::sqrt(far)) r = again;
  }
  // The scan's turn about the vertical against the gyroscope's, which errs by hundredths of a
  // degree in a scan. A registration that turns by many degrees the gyroscope did not see snapped
  // to a wrong match: a ground robot backing into an elevator cabin turned 21 deg in one scan,
  // which turned the floor reached by as much. The scan takes the gyroscope's rotation and
  // registers the translation only. Smaller differences are mostly the registration correcting
  // itself against its local map, and stand, except just out of a confined space, where that map is
  // still mostly the cabin (a robot leaving one turned 3-4 deg a scan at the door): there the bound
  // is tight, and the whole rotation is checked too (10 deg and half the turn: its tilt).
  bool rotation_held = gyro_led;
  constexpr Timestamp kAfterConfined = 10'000'000'000;  // ns
  if (!gyro_led && frame.gyro_delta) {
    // By the door the local map stays the cabin's however long the base waits there: a robot that
    // waited 14 s turned 7.6 deg in one scan. Once away, for good: that map is the floor's.
    if (frame.stamp - s.left_confined >= kAfterConfined &&
        (s.T_odom_base.translation().head<2>() - s.left_confined_at).norm() > s.cfg.gyro_gate_m)
      s.left_confined = 0;
    const bool after_confined = s.left_confined > 0;
    const gtsam::Rot3 turn = s.T_odom_base.rotation().between(
        (from_iso(r.T_target_source) * s.T_base_lidar.inverse()).rotation());
    res.turns = {since_pose, gtsam::Rot3::Logmap(*frame.gyro_delta), gtsam::Rot3::Logmap(turn)};
    const double gyro_yaw = frame.gyro_delta->yaw();
    const double yaw_off = std::abs(std::remainder(turn.yaw() - gyro_yaw, 2.0 * M_PI));
    const double bound_deg = after_confined ? s.cfg.gyro_gate_deg : s.cfg.gyro_snap_deg;
    const double fraction = after_confined ? s.cfg.gyro_gate_fraction : s.cfg.gyro_snap_fraction;
    bool off =
        bound_deg > 0.0 && yaw_off > bound_deg * M_PI / 180.0 + fraction * std::abs(gyro_yaw);
    if (!off && after_confined)
      off = gtsam::Rot3::Logmap(frame.gyro_delta->between(turn)).norm() >
            10.0 * M_PI / 180.0 + 0.5 * gtsam::Rot3::Logmap(*frame.gyro_delta).norm();
    // And what the scans' turns add up to, from where they had settled (ADR-0222).
    if (!off && after_confined && swing && s.cfg.gyro_settled_deg > 0.0) {
      const gtsam::Rot3& R = s.T_odom_base.rotation();
      const double step = gtsam::Rot3::Logmap(R * turn * (R * *frame.gyro_delta).inverse()).z();
      off = std::abs(*swing + step) >
            s.cfg.gyro_settled_deg * M_PI / 180.0 + fraction * std::abs(gyro_yaw);
    }
    if (off && after_confined) turn_from_settled();
    // A slip of a few degrees a scan adds up under that bound: a ground robot's scans turned 32 deg
    // in 2 s where the gyroscope and the wheels turned 16 (ADR-0238).
    if (!off && !s.heading_past.empty() && s.cfg.gyro_slip_deg > 0.0) {
      const auto& past = s.heading_past.front();
      const gtsam::Rot3& R = s.T_odom_base.rotation();
      const double step = gtsam::Rot3::Logmap(R * turn * (R * *frame.gyro_delta).inverse()).z();
      const double slip = s.heading_off - past.off, turned = s.gyro_turned + gyro_yaw - past.turned;
      if (std::abs(slip + step) >
          s.cfg.gyro_slip_deg * M_PI / 180.0 + s.cfg.gyro_slip_fraction * std::abs(turned)) {
        off = true;
        gyro_turn = gtsam::Rot3::ClosestTo(
            (R.inverse() * gtsam::Rot3::Yaw(-slip) * R * gyro_turn).matrix());
      }
    }
    if (off) {
      r = align_gicp_translation(*s.map_cloud, *sp.first, *s.map_tree, to_iso(gyro_pred()),
                                 s.cfg.max_correspondence, s.cfg.max_iterations, s.cfg.threads,
                                 planar);
      rotation_held = true;
    }
  }
  // Nor does a ground robot lean by tens of degrees in a scan, whether a gyroscope tells it or not
  // (one whose heading is not learned measures the turn about the vertical only, and in its first
  // second none): a Summit XL replayed from the move rolled 44 deg in one scan, with nothing yet to
  // hold it, and opened a staircase on one floor (ADR-0273). The scan keeps the attitude of the
  // prediction where it fits the map about as well there; a robot that did fall over does not.
  constexpr double kLeanDeg = 10.0, kLeanDegS = 100.0;
  if (!rotation_held && s.cfg.ground_contact && !planar) {
    const gtsam::Pose3 pred = frame.gyro_delta ? gyro_pred() : pred_lidar;
    const auto up_in_base = [&](const gtsam::Pose3& T_ol) {
      return Eigen::Vector3d((T_ol * T_lidar_base).rotation().matrix().row(2).transpose());
    };
    const double lean = std::acos(
        std::clamp(up_in_base(pred).dot(up_in_base(from_iso(r.T_target_source))), -1.0, 1.0));
    if (lean > std::max(kLeanDeg, kLeanDegS * since_pose) * M_PI / 180.0) {
      const auto level =
          align_gicp_translation(*s.map_cloud, *sp.first, *s.map_tree, to_iso(pred),
                                 s.cfg.max_correspondence, s.cfg.max_iterations, s.cfg.threads);
      const auto on_map = [&](const Eigen::Isometry3d& T) {
        return points_on_map(*s.map_cloud, *s.map_tree, *sp.first, T, s.cfg.scan_voxel);
      };
      const double leaning = on_map(r.T_target_source);
      if (on_map(level.T_target_source) > leaning - 2.0 * std::sqrt(leaning)) {
        r = level;
        rotation_held = true;
      }
    }
  }

  TrackingQuality q;
  const double n_src = static_cast<double>(sp.first->size());
  q.inliers = static_cast<int>(r.num_inliers);
  q.fitness = n_src > 0 ? r.num_inliers / n_src : 0.0;
  Eigen::Matrix<double, 6, 6> Hn = r.H / std::max<double>(1.0, r.num_inliers);
  spectrum(Hn, &q.min_eigenvalue, &q.hessian_condition, planar);
  const Observability obs = planar ? Observability() : observability(*sp.first);
  // With the robot's odometry to carry it, a translation is weighed against the map's surfaces
  // (translation_against): the scan's own normals faced a featureless corridor's axis by the
  // dozen, and the registration held the robot still while its wheels drove on 40 m (re-audit C1,
  // ADR-0175). Too few correspondences (the first scans): the scan's own.
  std::optional<Observability> against;
  if (ext_delta && !planar)
    against = translation_against(*s.map_cloud, *s.map_tree, *sp.first, r.T_target_source,
                                  s.cfg.max_correspondence);
  const Observability& obs_t = against ? *against : obs;
  q.translation_facing = obs_t.translation_facing.minCoeff();
  q.rotation_facing = obs.rotation_facing.minCoeff();
  if (!planar) {
    // The base's z axis in the LiDAR frame: the points facing it hold a ground robot's height.
    const Eigen::Vector3d up_l = s.T_base_lidar.rotation().matrix().row(2).transpose();
    q.up_facing = 0;
    for (size_t i = 0; i < sp.first->size(); ++i) {
      const Eigen::Vector3d n = sp.first->normal(i).head<3>();
      if (n.allFinite() && std::abs(n.dot(up_l)) > 0.5) q.up_facing += 1;
    }
  }
  q.state = q.fitness < s.cfg.min_fitness                   ? TrackingState::Lost
            : q.min_eigenvalue < s.cfg.degeneracy_threshold ? TrackingState::Degraded
                                                            : TrackingState::Good;
  s.last_quality = q;
  res.quality = q;
  s.last_stamp = frame.stamp;

  if (q.state == TrackingState::Lost) {
    if (ext_delta) return s.bridge(odometry_pose(), frame.stamp, res, &pts);
    ++s.lost_count;
    return res;  // no pose: the caller decides (floor manager / session reset)
  }
  gtsam::Pose3 T_ol = from_iso(r.T_target_source);
  // Directions the scan does not observe (a featureless corridor's axis, a round room's turn): the
  // registration's motion along them is a false minimum, the edges of what the sensor sees moving
  // with it (audit MAT-01: frozen while the robot drove on 40 m). They take the prediction's: the
  // robot's odometry, the gyroscope for a turn, else the constant velocity, for a bounded time.
  std::vector<int> weak_t, weak_r;
  for (int k = 0; k < 3; ++k) {
    if (obs_t.translation_facing(k) < s.cfg.min_facing_points) weak_t.push_back(k);
    if (obs.rotation_facing(k) < s.cfg.min_facing_points) weak_r.push_back(k);
  }
  if (!rotation_held && (!weak_t.empty() || !weak_r.empty())) {
    // The prediction in the scan's frame: the wheels' or the constant velocity's motion, its turn
    // the gyroscope's when there is one.
    const gtsam::Pose3 ref = frame.gyro_delta ? gyro_pred() : pred_lidar;
    gtsam::Vector6 d = gtsam::Pose3::Logmap(ref.between(T_ol));  // [rotation, translation]
    for (int k : weak_r) {
      const Eigen::Vector3d a = obs.rotation_axes.col(k);
      d.head<3>() -= a * a.dot(d.head<3>());
    }
    for (int k : weak_t) {
      const Eigen::Vector3d a = obs_t.translation_axes.col(k);
      d.tail<3>() -= a * a.dot(d.tail<3>());
    }
    T_ol = ref * gtsam::Pose3::Expmap(d);
    if (q.state == TrackingState::Good) q.state = TrackingState::Degraded;
    const bool carried =
        (!weak_t.empty() && !ext_delta) || (!weak_r.empty() && !ext_delta && !frame.gyro_delta);
    if (carried) {
      if (s.unobserved_since == 0) s.unobserved_since = frame.stamp;
      if ((frame.stamp - s.unobserved_since) * 1e-9 > s.cfg.unobserved_carry_s) {
        q.state = TrackingState::Lost;
        s.last_quality = q;
        res.quality = q;
        ++s.lost_count;
        return res;  // no pose: the caller restarts the session where it was
      }
    } else {
      s.unobserved_since = 0;
    }
    s.last_quality = q;
    res.quality = q;
  } else {
    s.unobserved_since = 0;
  }
  s.lost_count = 0;
  if (q.state == TrackingState::Degraded && ext_delta) {
    // A degraded registration can slide along its weak direction or turn where the scan has
    // little to hold on to: the robot's odometry vetoes a motion it could not have made.
    const gtsam::Pose3 reg_delta = s.T_odom_base.between(T_ol * T_lidar_base);
    const double trans_err = (reg_delta.translation() - ext_delta->translation()).norm();
    const double turn_deg = gtsam::Rot3::Logmap(ext_delta->rotation()).norm() * 180.0 / M_PI;
    const double rot_err_deg =
        gtsam::Rot3::Logmap(reg_delta.rotation().between(ext_delta->rotation())).norm() * 180.0 /
        M_PI;
    if (trans_err > s.cfg.odom_veto_m + s.cfg.odom_veto_ratio * ext_delta->translation().norm() ||
        rot_err_deg > s.cfg.odom_veto_deg + s.cfg.odom_veto_ratio * turn_deg)
      return s.bridge(odometry_pose(), frame.stamp, res, nullptr);
  }
  if (rotation_held)  // the rotation was held: keep it a rotation to the last digit
    T_ol = gtsam::Pose3(gtsam::Rot3::ClosestTo(T_ol.rotation().matrix()), T_ol.translation());
  if (q.state == TrackingState::Degraded && s.cfg.pin_degenerate) {
    // Along weak directions registration is noise: keep the prediction in those directions.
    const Eigen::Matrix3d Ht = Hn.block<3, 3>(3, 3);
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(Ht);
    const Eigen::Vector3d dt_world = T_ol.translation() - pred_lidar.translation();
    // Weak direction in the lidar frame -> world.
    const Eigen::Vector3d weak = pred_lidar.rotation().matrix() * es.eigenvectors().col(0);
    const Eigen::Vector3d fixed = dt_world - weak * weak.dot(dt_world);
    T_ol = gtsam::Pose3(T_ol.rotation(), Eigen::Vector3d(pred_lidar.translation() + fixed));
  } else if (q.state == TrackingState::Degraded && s.cfg.max_acceleration > 0 && since_pose > 0 &&
             s.recent.size() >= 2) {
    // A degraded registration may slide to a repeated structure (the next flight of a stairwell)
    // or take a wrong minimum where it holds on to little (a flight 20 m up, its ground far): it
    // leaves the prediction by no more than a physical acceleration allows, in any direction
    // (ADR-0182; along the weak one only, a drone 20 m up took +8 m/s upwards in one scan, and the
    // velocity model carried it 30 m up and upside down in 12 s). Once the velocity is measured:
    // right after a (re)start the prediction is a standstill.
    const Eigen::Vector3d d = T_ol.translation() - pred_lidar.translation();
    const double bound = s.cfg.max_acceleration * since_pose * since_pose;
    if (d.norm() > bound)
      T_ol = gtsam::Pose3(T_ol.rotation(),
                          Eigen::Vector3d(pred_lidar.translation() + d * (bound / d.norm())));
  }
  bool held = false, refresh = false;
  // By its wheels, a ground robot standing still stays where it is, and one in a confined space (an
  // elevator's cabin or its door) moves as they say: what the scan sees there moves, or slides past
  // it unseen, the doors above all. Elsewhere they only refuse a jump (ADR-0206).
  const bool by_wheels =
      still || (s.cfg.ground_contact && s.cfg.still_for_s >= 0.0 && ext_delta && ext_dt > 1e-3);
  const bool wheels_lead = still || res.confined;
  if (by_wheels) {
    const gtsam::Pose3 reg = T_ol * T_lidar_base;
    const gtsam::Pose3 kept =
        (still ? s.T_odom_base
               : gtsam::Pose3(reg.rotation(),
                              s.T_odom_base.transformFrom(ext_delta->translation()))) *
        s.T_base_lidar;
    const auto on_map = [&](const gtsam::Pose3& T) {
      return points_on_map(*s.map_cloud, *s.map_tree, *sp.first, to_iso(T), s.cfg.scan_voxel);
    };
    const double off = kept.range(T_ol);
    // Off by more than a body can move in a scan, the scan fell on something alike: that is no
    // motion the wheels missed, however far (one scan put a Summit XL crawling at a door 1.0 m
    // aside, on as many points).
    const double step = s.cfg.max_acceleration > 0
                            ? s.cfg.max_acceleration * since_pose * since_pose
                            : s.cfg.still_max_m;
    const bool jump = off > s.kept_off + step;
    if (!jump) s.kept_off = off;
    const bool compare = wheels_lead || jump;
    const double by_kept = compare ? on_map(kept) : 0, by_scan = compare ? on_map(T_ol) : 0;
    // Counts of points: a difference under twice their square root is chance, a cabin seen with a
    // hundred of them above all.
    const double chance = 2.0 * std::sqrt(by_scan);
    const double fewer = std::max((1.0 - s.cfg.still_min_fit) * by_scan, chance);
    // Refused (wheels stuck at a reading, a push), only a pose clearly better is kept until the
    // scans have it standing again; but no jump is a motion then either.
    const bool sure = by_kept > by_scan + chance;
    const bool near = off <= s.cfg.still_max_m && !(still && s.still_refused);
    held = compare && (near || jump ? by_kept >= by_scan - fewer : sure);
    if (still && !held && !s.still_refused) s.still_refused.emplace(frame.stamp, s.T_odom_base);
    // Surely still, not the start of a motion the wheels miss, whose pose the map must not take.
    refresh = still && held && !s.still_refused && (off < 0.02 || by_kept > 1.02 * by_scan);
    if (held) T_ol = kept;
  }
  if (!held) s.kept_off = 0;
  if (frame.up_base)
    T_ol = level_lidar(T_ol, s.T_base_lidar, *frame.up_base, s.cfg.max_tilt_error_deg,
                       frame.up_tilt_only);
  {
    // What the backend's odometry step is uncertain along (ADR-0103).
    Eigen::Matrix<double, 6, 6> W = Eigen::Matrix<double, 6, 6>::Zero();
    const Eigen::Matrix3d R_bl = s.T_base_lidar.rotation().matrix();
    const auto add = [&](int block, const Eigen::Vector3d& a_lidar) {
      const Eigen::Vector3d a = R_bl * a_lidar;
      W.block<3, 3>(block, block) += a * a.transpose();
    };
    for (int k : weak_r) add(0, obs.rotation_axes.col(k));
    for (int k : weak_t) add(3, obs_t.translation_axes.col(k));
    res.unobserved = W;
  }
  gtsam::Pose3 new_base = T_ol * T_lidar_base;
  if (q.state == TrackingState::Good && since_pose > 0 && s.cfg.good_turn_rate > 0) {
    const gtsam::Rot3 turn = s.T_odom_base.rotation().between(new_base.rotation());
    const auto angle = [](const gtsam::Rot3& R) { return gtsam::Rot3::Logmap(R).norm(); };
    const double rate =
        std::max(angle(turn), frame.gyro_delta ? angle(*frame.gyro_delta) : 0.0) / since_pose;
    // The wheels measured the same turn: it is right however fast.
    const bool agreed = ext_delta && angle(turn.between(ext_delta->rotation())) <
                                         2.0 * M_PI / 180.0 + 0.05 * angle(turn);
    if (rate > s.cfg.good_turn_rate && !agreed) {
      q.state = TrackingState::Degraded;
      s.last_quality = q;
      res.quality = q;
    }
  }
  if (s.cfg.ground_contact && q.up_facing < s.cfg.vertical_facing) {
    // A ground robot's wheels do not move its base along the base's own z axis (ADR-0131): with
    // its floor and ceiling barely seen, that part of the registration's motion is taken out,
    // along the axis halfway between the poses (on a ramp the base is tilted, and the climb is its
    // forward motion).
    const Eigen::Vector3d axis =
        (s.T_odom_base.rotation().matrix().col(2) + new_base.rotation().matrix().col(2))
            .normalized();
    const Eigen::Vector3d d = new_base.translation() - s.T_odom_base.translation();
    new_base = gtsam::Pose3(new_base.rotation(),
                            Eigen::Vector3d(s.T_odom_base.translation() + d - axis * axis.dot(d)));
    T_ol = new_base * s.T_base_lidar;
  }
  if (frame.vertical_accel && s.imu_stamp > 0 && frame.stamp > s.imu_stamp && !res.confined) {
    // The IMU's vertical (ADR-0132). The accelerometer's double integral P(t) is carried from scan
    // to scan; over the last second of scans that observe the vertical, the registered heights fit
    // z = c + v (t - t0) + P(t). A scan that does not observe it (fewer than `vertical_facing`
    // points face the base's z axis: a stair landing, a flight whose steps are half seen) takes
    // that fit's height, for up to `imu_vertical_carry_s` after the last that did.
    constexpr double kOffsetS = 30.0;  // s: the accelerometer's offset, averaged over this long
    constexpr Timestamp kWindow = 1'000'000'000;
    const double dt = (frame.stamp - s.imu_stamp) * 1e-9;
    const double a = *frame.vertical_accel - s.az_offset;
    s.az_offset += (*frame.vertical_accel - s.az_offset) * std::min(1.0, dt / kOffsetS);
    s.imu_p += s.imu_v * dt + 0.5 * a * dt * dt;
    s.imu_v += a * dt;
    const bool observed = q.up_facing >= s.cfg.vertical_facing;
    if (!observed && s.vertical_fit_ok(frame.stamp)) {
      const double z_imu = s.vertical_fit(frame.stamp);
      new_base =
          gtsam::Pose3(new_base.rotation(), Eigen::Vector3d(new_base.x(), new_base.y(), z_imu));
      T_ol = new_base * s.T_base_lidar;
      res.quality.height_from_imu = true;
    }
    if (observed) {
      s.vwin.push_back({frame.stamp, new_base.z(), s.imu_p});
      while (frame.stamp - s.vwin.front().t > kWindow) s.vwin.pop_front();
    }
  } else {
    s.vwin.clear();  // no IMU, a cabin (the IMU feels the ride), or a gap: start again
  }
  if (ext_delta && on_stairs(s.ext_recent, new_base.rotation())) {
    // On stairs the climb is the odometry's of the robot (ADR-0265): its legs measure it step by
    // step, and the scans, few points of them on the vertical, by up to a quarter short.
    const double climbed =
        s.ext_recent.back().pose.z() - std::prev(s.ext_recent.end(), 2)->pose.z();
    new_base = gtsam::Pose3(new_base.rotation(), Eigen::Vector3d(new_base.x(), new_base.y(),
                                                                 s.T_odom_base.z() + climbed));
    T_ol = new_base * s.T_base_lidar;
  }
  if (s.cfg.confined_holds_height && res.confined && !s.cfg.ground_contact &&
      q.up_facing < s.cfg.vertical_facing) {
    // A cabin that does not observe the vertical: it moves with the base (ADR-0132; a ground
    // robot's base is held along its own axis above).
    new_base = gtsam::Pose3(new_base.rotation(),
                            Eigen::Vector3d(new_base.x(), new_base.y(), s.T_odom_base.z()));
    T_ol = new_base * s.T_base_lidar;
  }
  if (s.still_refused) {
    constexpr double kStands = 0.05;  // m in kStandsS seconds: the scans have it standing
    constexpr double kStandsS = 1.0;
    auto& [since, where] = *s.still_refused;
    if (where.range(new_base) > kStands) {
      where = new_base;
      since = frame.stamp;
    } else if ((frame.stamp - since) * 1e-9 >= kStandsS) {
      s.still_refused.reset();
    }
  }
  s.imu_stamp = frame.vertical_accel ? frame.stamp : 0;
  if (!frame.gyro_delta) {
    s.settled_off.clear();
    s.heading_past.clear();
  } else {
    s.note_heading(frame.stamp, s.T_odom_base.rotation() * *frame.gyro_delta, new_base.rotation(),
                   frame.gyro_delta->yaw(), since_pose);
  }
  res.delta = s.T_odom_base.between(new_base);
  s.recent.push_back({frame.stamp, new_base});
  if (s.recent.size() > 4) s.recent.pop_front();
  // Velocity over up to 3 scans: registration jitter is not extrapolated into the next prediction.
  // Its delta is the mean scan's, over the mean time between them (a scan's when not known).
  const size_t n_base = s.recent.size() - 1;
  const Timestamp t_front = s.recent.front().t;
  s.velocity = n_base == 0
                   ? res.delta
                   : gtsam::Pose3::Expmap(
                         gtsam::Pose3::Logmap(s.recent.front().pose.between(s.recent.back().pose)) /
                         static_cast<double>(n_base));
  s.velocity_dt = n_base > 0 && t_front > 0 && frame.stamp > t_front
                      ? (frame.stamp - t_front) * 1e-9 / static_cast<double>(n_base)
                      : 0.0;
  s.pose_stamp = frame.stamp;
  s.T_odom_base = new_base;
  res.T_odom_base = new_base;
  res.valid = true;

  const gtsam::Pose3 rel = s.last_keyframe_pose.between(T_ol);
  const double rot = gtsam::Rot3::Logmap(rel.rotation()).norm() * 180.0 / M_PI;
  const bool keyframe = rel.translation().norm() > s.cfg.keyframe_translation ||
                        rot > s.cfg.keyframe_rotation_deg || s.force_kf;
  if (s.cfg.drop_moving && !s.cfg.planar_scan) s.moving.add(frame.stamp, T_ol, pts);
  if (keyframe) {
    s.force_kf = false;
    Impl::Keyframe kf{T_ol, s.keyframe_cloud(pts)};
    s.keyframes.push_back({T_ol, s.standing(kf.cloud)});
    while (static_cast<int>(s.keyframes.size()) > s.cfg.map_max_keyframes) s.keyframes.pop_front();
    s.rebuild_map(T_ol);
    s.last_keyframe_pose = T_ol;
    s.last_kf_cloud = kf.cloud;
    s.last_kf_intensity = s.kf_intensity;
    res.is_keyframe = true;
    s.still_seen.reset();
  } else if (!still || !held) {
    s.still_seen.reset();
  } else if (refresh &&
             (!s.still_seen || (frame.stamp - *s.still_seen) * 1e-9 >= s.cfg.still_refresh_s)) {
    // The local map takes what is seen now from the pose held, in place of what it took a moment
    // ago: against a map with the doors closed, the first scan in motion slid as far as those of
    // the opening would have.
    if (s.still_seen) s.keyframes.pop_back();
    s.keyframes.push_back({T_ol, s.keyframe_cloud(pts)});
    while (static_cast<int>(s.keyframes.size()) > s.cfg.map_max_keyframes) s.keyframes.pop_front();
    s.rebuild_map(T_ol);
    s.still_seen = frame.stamp;
  }
  return res;
}

}  // namespace strataslam
