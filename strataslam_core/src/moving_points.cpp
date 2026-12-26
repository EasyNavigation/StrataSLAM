#include "strataslam/frontend/moving_points.hpp"

#include <algorithm>
#include <cmath>

namespace strataslam {

int MovingPoints::columns() const { return static_cast<int>(std::lround(360.0 / cfg_.bin_deg)); }
int MovingPoints::rows() const { return static_cast<int>(std::lround(180.0 / cfg_.bin_deg)); }

namespace {

struct Direction {
  int row, column;
};

/// atan2 to some 0.3 deg, monotonic: the bins need no more, only the same one for a view and for
/// what is looked up in it.
float atan2_near(float y, float x) {
  const float ax = std::abs(x), ay = std::abs(y);
  const float q = std::min(ax, ay) / std::max(std::max(ax, ay), 1e-9F);
  float a = q * (0.9724F - 0.1919F * q * q);
  if (ay > ax) a = static_cast<float>(M_PI_2) - a;
  if (x < 0) a = static_cast<float>(M_PI) - a;
  return y < 0 ? -a : a;
}

Direction direction(const Eigen::Vector3f& p, int rows, int columns) {
  constexpr float kPi = static_cast<float>(M_PI);
  const float azimuth = atan2_near(p.y(), p.x()) + kPi;                     // 0 .. 2 pi
  const float elevation = atan2_near(p.z(), p.head<2>().norm()) + kPi / 2;  // 0 .. pi
  return {std::clamp(static_cast<int>(elevation / kPi * static_cast<float>(rows)), 0, rows - 1),
          std::clamp(static_cast<int>(azimuth / (2 * kPi) * static_cast<float>(columns)), 0,
                     columns - 1)};
}

}  // namespace

void MovingPoints::add(Timestamp stamp, const gtsam::Pose3& T_odom_lidar,
                       const std::vector<Eigen::Vector3f>& points) {
  if (!stopped_ || stopped_at_.range(T_odom_lidar) > cfg_.still_m) {
    stopped_ = stamp;
    stopped_at_ = T_odom_lidar;
  } else if (static_cast<double>(stamp - *stopped_) * 1e-9 >= cfg_.still_s) {
    clear();
  }
  // The nearest point in each direction, as a view keeps it: what is judged is no more than that.
  const size_t bins = static_cast<size_t>(rows()) * columns();
  std::vector<float> range(bins, 0.0F);
  std::vector<int> of(bins, -1);
  for (size_t i = 0; i < points.size(); ++i) {
    const float r = points[i].norm();
    if (!(r > 1e-3F)) continue;
    const Direction d = direction(points[i], rows(), columns());
    const size_t b = static_cast<size_t>(d.row) * columns() + d.column;
    if (of[b] >= 0 && r >= range[b]) continue;
    range[b] = r;
    of[b] = static_cast<int>(i);
  }
  std::vector<Eigen::Vector3f> nearest;
  for (const int i : of)
    if (i >= 0) nearest.push_back(points[i]);
  judge(T_odom_lidar, nearest);
  if (!views_.empty() && views_.back().pose.range(T_odom_lidar) < cfg_.view_step) return;
  views_.push_back({T_odom_lidar, judged_});
  while (views_.size() > 1 && views_.front().pose.range(T_odom_lidar) > cfg_.reach)
    views_.pop_front();
}

int MovingPoints::seen(const View& view, const Eigen::Vector3f& p) const {
  const float range = p.norm();
  if (range < 1e-3F) return 0;
  const Direction d = direction(p, rows(), columns());
  const float margin = static_cast<float>(cfg_.margin + cfg_.margin_ratio * range);
  int past = 0;
  bool hidden = false;
  // Past it in its own column, in at least two of the rows around (the rings leave empty ones), and
  // nothing at its range in the columns beside either. What stands nearer in those does not count
  // against it: a narrow gap between two people is all that is seen past them.
  for (int r = std::max(0, d.row - 1); r <= std::min(rows() - 1, d.row + 1); ++r)
    for (int c = d.column - 1; c <= d.column + 1; ++c) {
      const float told =
          view.nearest[static_cast<size_t>(r) * columns() + (c + columns()) % columns()];
      if (told == 0.0F) continue;
      const float n = std::abs(told);
      if (std::abs(n - range) <= margin) {
        if (told > 0.0F) return -1;
        hidden = true;  // by something else that moved: it says nothing of what stands there
        continue;
      }
      if (c != d.column) continue;
      if (n < range)
        hidden = true;
      else
        ++past;
    }
  return !hidden && past >= 2 ? 1 : 0;
}

bool MovingPoints::went_along(const Eigen::Vector3f& p) const {
  const float range = p.norm();
  if (!any_ || range < 1e-3F) return false;
  const Direction d = direction(p, rows(), columns());
  int votes = 0;
  for (int r = std::max(0, d.row - 1); r <= std::min(rows() - 1, d.row + 1); ++r)
    for (int c = d.column - 1; c <= d.column + 1; ++c) {
      const float n = judged_[static_cast<size_t>(r) * columns() + (c + columns()) % columns()];
      if (n != 0.0F && std::abs(std::abs(n) - range) < cfg_.along) votes += n < 0.0F ? 1 : -1;
    }
  return votes > 0;
}

std::vector<Eigen::Vector3f> MovingPoints::standing(
    const std::vector<Eigen::Vector3f>& points) const {
  if (!any_) return points;
  std::vector<Eigen::Vector3f> out;
  out.reserve(points.size());
  for (const auto& p : points)
    if (!went_along(p)) out.push_back(p);
  return out;
}

void MovingPoints::judge(const gtsam::Pose3& T_odom_lidar,
                         const std::vector<Eigen::Vector3f>& nearest) {
  struct From {
    const View* view;
    Eigen::Matrix3f R;
    Eigen::Vector3f t;
  };
  std::vector<From> from;
  for (const View& v : views_) {
    if (v.pose.range(T_odom_lidar) < cfg_.view_step) continue;
    const gtsam::Pose3 rel = v.pose.between(T_odom_lidar);
    from.push_back({&v, rel.rotation().matrix().cast<float>(), rel.translation().cast<float>()});
  }
  std::vector<int> score(nearest.size(), 0);
  // What moved in the last scan judged and is at the same place still goes along. The views tell
  // what stands where they saw past. A railing or a pane is seen past from afar, and in its place
  // from near: more views must have seen past a point than something in its place.
#pragma omp parallel for num_threads(cfg_.threads) schedule(static)
  for (size_t i = 0; i < nearest.size(); ++i) {
    int votes = went_along(nearest[i]) ? 1 : 0;
    int left = nearest[i].squaredNorm() <= cfg_.max_range * cfg_.max_range
                   ? static_cast<int>(from.size())
                   : 0;
    // Until those left cannot change what the ones so far say.
    for (size_t k = 0; left > 0 && votes <= left && votes > -left; ++k, --left)
      votes += seen(*from[k].view, from[k].R * nearest[i] + from[k].t);
    score[i] = votes;
  }
  const auto n = std::count_if(score.begin(), score.end(), [](int s) { return s > 0; });
  any_ = n > 0 && static_cast<double>(n) <= cfg_.max_share * static_cast<double>(nearest.size());
  judged_.assign(static_cast<size_t>(rows()) * columns(), 0.0F);
  for (size_t i = 0; i < nearest.size(); ++i) {
    const Direction d = direction(nearest[i], rows(), columns());
    const float range = nearest[i].norm();
    judged_[static_cast<size_t>(d.row) * columns() + d.column] =
        any_ && score[i] > 0 ? -range : range;
  }
}

}  // namespace strataslam
