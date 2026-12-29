#pragma once

#include <gtsam/geometry/Pose3.h>

#include <Eigen/Core>
#include <deque>
#include <optional>
#include <vector>

#include "strataslam/common/types.hpp"

namespace strataslam {

struct MovingPointsConfig {
  double view_step = 1.0;    ///< m the sensor moves between two views kept
  double reach = 15.0;       ///< m back: the views kept
  double max_range = 100.0;  ///< m: a point farther is not judged
  double bin_deg = 1.0;      ///< of a view's directions
  double margin = 0.5;       ///< m the view saw past the point, and `margin_ratio` of its range
  double margin_ratio = 0.05;
  /// More of a scan's points than this moved: it is the pose that is wrong, none is taken out.
  double max_share = 0.4;
  /// m: what stands where, as seen from the sensor, a moving point stood one view ago still moves
  /// (it goes along with the sensor, and those in front hide it from the earlier views); 0: off.
  double along = 0.3;
  /// s without moving `still_m`: what is around the sensor by then stands (an elevator's doors,
  /// once closed), and only this scan is kept as a view.
  double still_s = 3.0;
  double still_m = 0.3;
  int threads = 1;  ///< the result is the same with any
};

/// Tells the points of a scan on what goes along with the sensor (the cars around it, the people
/// beside it): to the registration that is the world standing still (ADR-0232). Each registered
/// scan is judged: what stands where earlier scans, from a few metres back, saw past moves. The
/// points of the next one at the same place, as seen from the sensor, are left out: no predicted
/// pose has a say in it.
class MovingPoints {
 public:
  explicit MovingPoints(const MovingPointsConfig& config = {}) : cfg_(config) {}

  /// A registered scan: it is judged, and kept as a view when the sensor has moved.
  void add(Timestamp stamp, const gtsam::Pose3& T_odom_lidar,
           const std::vector<Eigen::Vector3f>& points);
  /// The points (in the sensor's frame) but those on what moved in the last scan judged.
  std::vector<Eigen::Vector3f> standing(const std::vector<Eigen::Vector3f>& points) const;
  /// Whether what moved in the last scan judged stood where `p` is, as seen from the sensor.
  bool went_along(const Eigen::Vector3f& p) const;
  /// The odometry's frame moved: what stood at `p` stands at `M * p`.
  void moved(const gtsam::Pose3& M) {
    for (auto& v : views_) v.pose = M * v.pose;
    stopped_at_ = M * stopped_at_;
  }
  void clear() {
    views_.clear();
    judged_.clear();
    any_ = false;
    stopped_.reset();
  }

 private:
  struct View {
    gtsam::Pose3 pose;
    std::vector<float> nearest;  ///< `judged_` of its scan
  };
  int columns() const;
  int rows() const;
  void judge(const gtsam::Pose3& T_odom_lidar, const std::vector<Eigen::Vector3f>& nearest);
  /// 1: the view saw past the point's place; -1: something stood there; 0: not seen.
  int seen(const View& view, const Eigen::Vector3f& p) const;

  MovingPointsConfig cfg_;
  std::deque<View> views_;
  gtsam::Pose3 stopped_at_;
  std::optional<Timestamp> stopped_;  ///< when the sensor was first there
  /// Per direction, the range of the last scan's nearest point, negative if it moved; 0: none.
  std::vector<float> judged_;
  bool any_ = false;  ///< of them moved
};

}  // namespace strataslam
