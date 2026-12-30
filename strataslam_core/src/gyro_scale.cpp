#include "strataslam/sensors/gyro_scale.hpp"

#include <algorithm>
#include <cmath>

namespace strataslam {

namespace {
double median(std::vector<double> v) {
  const auto mid = v.begin() + static_cast<std::ptrdiff_t>(v.size() / 2);
  std::nth_element(v.begin(), mid, v.end());
  return v.size() % 2 ? *mid : 0.5 * (*mid + *std::max_element(v.begin(), mid));
}
}  // namespace

double GyroScale::read_of(const Stretch& s) const {
  // Known to be wrong, by how much: along its own turn, for its noise is the small one.
  if (wrong_) return s.high;
  return s.high < 1.0 ? s.high : std::max(s.low, 1.0);
}

std::optional<double> GyroScale::add(double dt, const Eigen::Vector3d& gyro,
                                     const Eigen::Vector3d& lidar) {
  const auto start_again = [&] {
    gyro_.setZero();
    lidar_.setZero();
    seconds_ = 0;
  };
  if (dt <= 0 || dt > kGapS) {
    start_again();
    return std::nullopt;
  }
  gyro_ += gyro;
  lidar_ += lidar;
  seconds_ += dt;
  constexpr double kTurn = kTurnDeg * M_PI / 180.0;
  constexpr double kShortest = 1.0;  // s: a small time offset between the two does not matter
  const double by_gyro = gyro_.norm(), by_lidar = lidar_.norm();
  if (seconds_ < kStretchS && (by_gyro < kTurn || seconds_ < kShortest)) return std::nullopt;
  // Either's turn is enough: only the gyroscope's would drop the ones it reads shortest.
  const bool turned = std::max(by_gyro, by_lidar) >= kTurn;
  const double along = std::max(gyro_.dot(lidar_), 1e-6);
  const Stretch s{along / std::max(lidar_.squaredNorm(), 1e-6), gyro_.squaredNorm() / along};
  start_again();
  if (!turned) return std::nullopt;
  if (s.low < kApart || s.high > 1.0 / kApart) {
    ++apart_;
    return std::nullopt;
  }
  stretches_.push_back(s);
  if (stretches_.size() < std::max(kStretches, apart_)) return std::nullopt;
  std::vector<double> all(stretches_.size());
  std::transform(stretches_.begin(), stretches_.end(), all.begin(),
                 [&](const Stretch& x) { return read_of(x); });
  const double reads = median(all);
  for (double& r : all) r = std::abs(r - reads);
  // Of a median, 1.2533 times a mean's; the spread by the median deviation (1.4826: a normal's).
  const double error =
      1.2533 * 1.4826 * median(all) / std::sqrt(static_cast<double>(stretches_.size()));
  if (std::abs(reads - 1.0) <= (wrong_ ? kStep : kOff + 3.0 * error)) return std::nullopt;
  wrong_ = true;
  return reads;
}

void GyroScale::rescale(double k) {
  gyro_ *= k;
  for (Stretch& s : stretches_) {
    s.low *= k;
    s.high *= k;
  }
}

}  // namespace strataslam
