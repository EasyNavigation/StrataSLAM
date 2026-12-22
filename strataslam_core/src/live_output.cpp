#include "strataslam/pipeline/live_output.hpp"

#include <algorithm>
#include <cmath>
#include <sstream>

namespace strataslam {

void LiveFloorPlacement::update(int floor, const gtsam::Pose3& floor_from_odom,
                                const std::function<std::optional<gtsam::Pose3>()>& anchor) {
  if (map_from_floor_.empty()) {
    map_from_floor_[floor] = gtsam::Pose3();
    root_floor_ = floor;
  } else if (!map_from_floor_.count(floor) && map_from_floor_.count(placed_floor_) &&
             corrected_floor_odom_.count(placed_floor_)) {
    if (const auto a = anchor())
      map_from_floor_[floor] = map_from_floor_.at(placed_floor_) *
                               corrected_floor_odom_.at(placed_floor_) * a->inverse();
  }
  if (map_from_floor_.count(floor)) placed_floor_ = floor;
  corrected_floor_odom_[floor] = floor_from_odom;
}

void LiveFloorPlacement::set_fused(const std::map<int, gtsam::Pose3>& map_from_floor) {
  // The fusion's `map` is floor 0; this one is the first floor the robot stood on, which stays it.
  const auto root = map_from_floor.find(root_floor_);
  if (map_from_floor_.empty() || root == map_from_floor.end()) return;
  const gtsam::Pose3 to_root = root->second.inverse();
  for (const auto& [floor, T] : map_from_floor) map_from_floor_[floor] = to_root * T;
}

void LiveFloorPlacement::set_loaded(const std::map<int, gtsam::Pose3>& map_from_floor) {
  if (!map_from_floor.count(0)) return;
  map_from_floor_ = map_from_floor;
  root_floor_ = 0;
}

std::optional<gtsam::Pose3> LiveFloorPlacement::map_from_odom(int floor) const {
  const auto m = map_from_floor_.find(floor);
  const auto c = corrected_floor_odom_.find(floor);
  if (m == map_from_floor_.end() || c == corrected_floor_odom_.end()) return std::nullopt;
  return m->second * c->second;
}

double OutputContinuity::Jump::size_m() const { return std::hypot(horizontal_m, vertical_m); }

void OutputContinuity::add(Timestamp stamp, int floor,
                           const std::optional<gtsam::Pose3>& map_from_odom,
                           const gtsam::Pose3& odom_base, size_t odometry_restarts) {
  if (!map_from_odom) return;
  if (last_) {
    // Across a restart of the odometry the previous output's robot: the body moved one frame's
    // worth since, the published robot no more.
    const gtsam::Pose3 before =
        *last_ * (odometry_restarts != last_restarts_ ? last_odom_ : odom_base);
    const gtsam::Pose3 after = *map_from_odom * odom_base;
    const Eigen::Vector3d d = after.translation() - before.translation();
    Jump j;
    j.stamp = stamp;
    j.from_floor = last_floor_;
    j.to_floor = floor;
    j.horizontal_m = d.head<2>().norm();
    j.vertical_m = std::abs(d.z());
    j.yaw_deg =
        std::abs(std::remainder(after.rotation().yaw() - before.rotation().yaw(), 2.0 * M_PI)) *
        180.0 / M_PI;
    if (floor != last_floor_) {
      ++floor_changes_;
      change_max_ = std::max(change_max_, j.size_m());
      change_max_vertical_ = std::max(change_max_vertical_, j.vertical_m);
    } else {
      same_floor_.push_back(j.size_m());
      max_yaw_ = std::max(max_yaw_, j.yaw_deg);
    }
    if (j.size_m() >= record_m_ || j.yaw_deg >= record_deg_) jumps_.push_back(j);
  }
  last_ = map_from_odom;
  last_odom_ = odom_base;
  last_restarts_ = odometry_restarts;
  last_floor_ = floor;
}

OutputContinuity::Stats OutputContinuity::stats() const {
  Stats s;
  s.outputs = same_floor_.size() + floor_changes_;
  s.floor_changes = floor_changes_;
  s.floor_change_max_m = change_max_;
  s.floor_change_max_vertical_m = change_max_vertical_;
  s.max_yaw_deg = max_yaw_;
  if (!same_floor_.empty()) {
    std::vector<double> v = same_floor_;
    std::sort(v.begin(), v.end());
    s.max_m = v.back();
    const size_t k = static_cast<size_t>(std::ceil(0.99 * static_cast<double>(v.size()))) - 1;
    s.p99_m = v[k];
  }
  return s;
}

std::string OutputContinuity::csv() const {
  std::ostringstream o;
  o.setf(std::ios::fixed);
  o.precision(4);
  o << "stamp_ns,from_floor,to_floor,horizontal_m,vertical_m,yaw_deg\n";
  for (const Jump& j : jumps_)
    o << j.stamp << ',' << j.from_floor << ',' << j.to_floor << ',' << j.horizontal_m << ','
      << j.vertical_m << ',' << j.yaw_deg << '\n';
  return o.str();
}

}  // namespace strataslam
