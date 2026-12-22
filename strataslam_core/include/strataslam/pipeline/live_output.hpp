#pragma once

#include <gtsam/geometry/Pose3.h>

#include <cstddef>
#include <functional>
#include <map>
#include <optional>
#include <string>
#include <vector>

#include "strataslam/common/types.hpp"

namespace strataslam {

/// Where the live map puts each floor (`map -> floor_<k>`, ADR-0075): the first floor the robot
/// stands on is `map`, and any other is placed once, when it appears, where the floor the robot
/// came from has the robot then (that floor's correction at the departure and the odometry across
/// the transition). A floor reached again keeps its placement. What the node publishes and what the
/// simulator measures (ADR-0137).
class LiveFloorPlacement {
 public:
  /// One output on `floor`, whose correction is `floor_from_odom` (T_floor_odom,
  /// SlamSystem::floor_from_odom()). `anchor` gives the floor's anchor
  /// (SlamSystem::floor_anchor_from_odom()); it is asked only when the floor needs a placement.
  void update(int floor, const gtsam::Pose3& floor_from_odom,
              const std::function<std::optional<gtsam::Pose3>()>& anchor);
  /// The placements the map's fusion found online (SlamSystem::online_placement, audit C-13): they
  /// replace those fixed when each floor appeared, and place a floor the robot has not stood on
  /// yet. A floor they lack keeps its own. Nothing changes before the first update() or when they
  /// lack the first floor the robot stood on, which stays `map`.
  void set_fused(const std::map<int, gtsam::Pose3>& map_from_floor);
  /// Before the first update(): the floors of a loaded map where it placed them
  /// (SlamSystem::loaded_placement), its floor 0 `map` whichever floor the robot first stands on.
  /// Without it a run started on floor 1 of a loaded map published floor 1's frame as `map`.
  void set_loaded(const std::map<int, gtsam::Pose3>& map_from_floor);
  /// T_map_floor of every floor placed so far.
  const std::map<int, gtsam::Pose3>& map_from_floor() const { return map_from_floor_; }
  /// T_map_odom on `floor` with its latest correction: nullopt until the floor is placed.
  std::optional<gtsam::Pose3> map_from_odom(int floor) const;

 private:
  std::map<int, gtsam::Pose3> map_from_floor_;        ///< fixed when the floor appears
  std::map<int, gtsam::Pose3> corrected_floor_odom_;  ///< latest T_floor_odom of each floor
  int placed_floor_ = 0;  ///< the latest floor with a placement: where a new floor is placed from
  int root_floor_ = 0;    ///< the first floor the robot stood on: `map`
};

/// How far the published robot moves in `map` without moving (ADR-0137): at each output, the
/// robot's odometry pose carried into `map` by this output's `map -> odom` against the previous
/// one's. A loop closure, a route anchored again or a floor reached again changes the correction,
/// and a planner that works in `map` sees the robot jump by it; `odom` itself does not jump. Jumps
/// where the floor changed are kept apart from the others: a floor reached again keeps its
/// placement, and the drift its loops correct shows there at once.
class OutputContinuity {
 public:
  struct Jump {
    Timestamp stamp = 0;
    int from_floor = 0, to_floor = 0;  ///< equal: a jump on one floor
    double horizontal_m = 0, vertical_m = 0, yaw_deg = 0;
    double size_m() const;  ///< the 3D distance
  };
  struct Stats {
    size_t outputs = 0;  ///< outputs with a placed floor after the first
    double max_m = 0;    ///< the largest jump on one floor
    double p99_m = 0;    ///< of the jumps on one floor, every output counted
    double max_yaw_deg = 0;
    size_t floor_changes = 0;       ///< outputs where the floor changed
    double floor_change_max_m = 0;  ///< the largest jump where the floor changed
    double floor_change_max_vertical_m = 0;
  };

  /// `record_m`, `record_deg`: the jumps kept in jumps(), either bound reached.
  explicit OutputContinuity(double record_m = 0.05, double record_deg = 1.0)
      : record_m_(record_m), record_deg_(record_deg) {}
  /// One output on `floor`: `map_from_odom` is T_map_odom (nullopt: the floor is not placed yet,
  /// nothing is measured), `odom_base` the odometry's pose. `odometry_restarts`: how many times
  /// the odometry was restarted so far (SlamSystem::odometry_restarts). A restart moves `odom`
  /// itself, at the pose the graph corrected, and the correction with it: across one the robot
  /// published is compared with the previous output's instead (ADR-0180).
  void add(Timestamp stamp, int floor, const std::optional<gtsam::Pose3>& map_from_odom,
           const gtsam::Pose3& odom_base, size_t odometry_restarts = 0);
  Stats stats() const;
  /// The jumps of `record_m` or `record_deg` and more, in time order.
  const std::vector<Jump>& jumps() const { return jumps_; }
  /// "stamp_ns,from_floor,to_floor,horizontal_m,vertical_m,yaw_deg" and a row per jump.
  std::string csv() const;

 private:
  double record_m_, record_deg_;
  std::optional<gtsam::Pose3> last_;  ///< the previous output's T_map_odom
  gtsam::Pose3 last_odom_;            ///< and its odometry pose
  size_t last_restarts_ = 0;
  int last_floor_ = 0;
  std::vector<double> same_floor_;  ///< every jump on one floor (m)
  size_t floor_changes_ = 0;
  double change_max_ = 0, change_max_vertical_ = 0, max_yaw_ = 0;
  std::vector<Jump> jumps_;
};

}  // namespace strataslam
