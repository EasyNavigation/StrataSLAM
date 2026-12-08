// Builders of the outputs any ROS viewer draws without code of its own (RViz2, Foxglove,
// PlotJuggler): the whole building as one cloud, the transitions and every floor's path as markers,
// the camera view as plain images. Messages only: no SLAM logic.
#pragma once

#include <gtsam/geometry/Pose3.h>

#include <Eigen/Core>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <geometry_msgs/msg/point.hpp>
#include <map>
#include <optional>
#include <rclcpp/time.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/color_rgba.hpp>
#include <string>
#include <tuple>
#include <utility>
#include <vector>
#include <visualization_msgs/msg/marker_array.hpp>

#include "strataslam/common/types.hpp"
#include "strataslam/io/point_cloud.hpp"
#include "strataslam_msgs/msg/camera_view.hpp"

namespace strataslam_ros::views {

using Colour = std::array<uint8_t, 3>;

// The colours of the live view (strataslam_tools.live_view): a floor's, a transition's, a
// keypoint's by its use.
inline constexpr std::array<Colour, 10> kFloorColours{{{31, 119, 180},
                                                       {255, 127, 14},
                                                       {44, 160, 44},
                                                       {214, 39, 40},
                                                       {148, 103, 189},
                                                       {140, 86, 75},
                                                       {227, 119, 194},
                                                       {188, 189, 34},
                                                       {23, 190, 207},
                                                       {127, 127, 127}}};
inline constexpr Colour kTransitColour{0, 220, 255};
inline constexpr Colour kPathColour{245, 245, 245};
/// The path as a band (namespace `path_band`): white, `kPathBandHalfM` to each side, between two
/// near-black borders `kPathBorderM` wide; its keyframes at least `kPathBandStepM` apart.
inline constexpr Colour kPathBorderColour{20, 20, 20};
inline constexpr double kPathBandHalfM = 0.08;
inline constexpr double kPathBorderM = 0.08;
inline constexpr double kPathBandStepM = 0.25;
inline constexpr Colour kUncolouredPoint{128, 128, 128};
/// Indexed by strataslam_msgs/CameraView `use`.
inline constexpr std::array<Colour, 4> kKeypointColours{
    {{230, 40, 40}, {255, 140, 0}, {40, 220, 40}, {0, 200, 255}}};

inline Colour floor_colour(int floor) {
  const int n = static_cast<int>(kFloorColours.size());
  return kFloorColours[static_cast<size_t>(((floor % n) + n) % n)];
}

/// A floor's view cloud, in the floor's own frame, and the keyframes it was built from.
struct FloorView {
  strataslam::PointCloud cloud;
  size_t keyframes = 0;
};

/// Every floor's cloud as one, in the frame the floors are placed in: x y z, `floor` (FLOAT32
/// holding the floor's number: one type for the fields a reader takes together) and `rgb` (PCL's
/// packing). `rgb` is the camera's colour when any floor has colours (grey on a floor without
/// them), and otherwise the floor's colour, the live view's: a viewer that draws `rgb` shows each
/// floor in its colour with nothing to set. At most `max_points`: beyond it every floor is thinned
/// evenly. A floor without a placement is left out.
inline sensor_msgs::msg::PointCloud2 map_cloud(const std::map<int, FloorView>& floors,
                                               const std::map<int, gtsam::Pose3>& map_from_floor,
                                               size_t max_points, const std::string& frame,
                                               const rclcpp::Time& stamp) {
  size_t total = 0;
  bool camera_colours = false;
  for (const auto& [k, view] : floors) {
    if (!map_from_floor.count(k)) continue;
    total += view.cloud.points.size();
    camera_colours |=
        !view.cloud.points.empty() && view.cloud.colors.size() == view.cloud.points.size();
  }
  const size_t step = max_points ? std::max<size_t>(1, (total + max_points - 1) / max_points) : 1;
  sensor_msgs::msg::PointCloud2 c;
  c.header.stamp = stamp;
  c.header.frame_id = frame;
  c.height = 1;
  c.is_bigendian = false;
  c.is_dense = true;
  for (const char* name : {"x", "y", "z", "floor", "rgb"}) {
    sensor_msgs::msg::PointField f;
    f.name = name;
    f.offset = static_cast<uint32_t>(c.fields.size() * 4);
    f.datatype = sensor_msgs::msg::PointField::FLOAT32;
    f.count = 1;
    c.fields.push_back(f);
  }
  c.point_step = static_cast<uint32_t>(c.fields.size() * 4);
  c.data.reserve((total / step + floors.size()) * c.point_step);
  const auto packed = [](const Colour& col) {
    return (uint32_t{col[0]} << 16) | (uint32_t{col[1]} << 8) | uint32_t{col[2]};
  };
  for (const auto& [k, view] : floors) {
    const auto placed = map_from_floor.find(k);
    if (placed == map_from_floor.end()) continue;
    const Eigen::Matrix3f R = placed->second.rotation().matrix().cast<float>();
    const Eigen::Vector3f t = placed->second.translation().cast<float>();
    const bool own_colours = view.cloud.colors.size() == view.cloud.points.size();
    const float floor = static_cast<float>(k);
    const uint32_t flat = packed(camera_colours ? kUncolouredPoint : floor_colour(k));
    for (size_t i = 0; i < view.cloud.points.size(); i += step) {
      const Eigen::Vector3f p = R * view.cloud.points[i] + t;
      const uint32_t rgb = camera_colours && own_colours ? packed(view.cloud.colors[i]) : flat;
      const size_t at = c.data.size();
      c.data.resize(at + c.point_step);
      std::memcpy(&c.data[at], p.data(), 12);
      std::memcpy(&c.data[at + 12], &floor, 4);
      std::memcpy(&c.data[at + 16], &rgb, 4);
    }
  }
  c.width = static_cast<uint32_t>(c.data.size() / c.point_step);
  c.row_step = c.point_step * c.width;
  return c;
}

/// A transition as the markers draw it: its two ends in the frame the floors are placed in.
struct TransitionMark {
  std::string type;
  int from = 0, to = 0;
  std::optional<double> delta_z;
  Eigen::Vector3d departure = Eigen::Vector3d::Zero(), arrival = Eigen::Vector3d::Zero();
};

/// "elevator 0->1 +3.89 m" (no height when it was not measured).
inline std::string transition_label(const TransitionMark& t) {
  std::string s = t.type + " " + std::to_string(t.from) + "->" + std::to_string(t.to);
  if (t.delta_z) {
    char dz[32];
    std::snprintf(dz, sizeof dz, " %+.2f m", *t.delta_z);
    s += dz;
  }
  return s;
}

/// A floor's optimized keyframes (stamp, position), in the frame the floors are placed in.
using PathPoints = std::vector<std::pair<strataslam::Timestamp, Eigen::Vector3d>>;

/// Where a transition's arrow ends. The map records the first keyframe on the floor reached; in a
/// ride the odometry did not see, that keyframe can be one taken in the cabin, still at the height
/// it left. Then the arrow ends at the first keyframe after it on that floor (`floor_path`) that is
/// at least half the measured height away from the departure; without one, or without a measured
/// height, at the recorded keyframe.
inline Eigen::Vector3d drawn_arrival(const Eigen::Vector3d& departure,
                                     const Eigen::Vector3d& arrival,
                                     strataslam::Timestamp arrival_stamp,
                                     std::optional<double> delta_z, const PathPoints& floor_path) {
  if (!delta_z) return arrival;
  const double enough = 0.5 * std::abs(*delta_z);
  if (std::abs(arrival.z() - departure.z()) >= enough) return arrival;
  for (const auto& [stamp, p] : floor_path)
    if (stamp >= arrival_stamp && std::abs(p.z() - departure.z()) >= enough) return p;
  return arrival;
}

/// The building as markers. Every floor's path twice, for a viewer to draw the one that suits it
/// (id = the floor; keyframes more than `path_gap_s` apart are another visit and are not joined):
/// as a white line, the live view's colour for it, which shows on the floor's cloud (namespace
/// `path`), and as a flat white band between two black borders (`path_band`), for a viewer with a
/// light background or one that draws every line one pixel wide, as PlotJuggler does. Every
/// transition as an arrow from its departure to its arrival (`transition`) with its label
/// (`transition_label`). The first marker deletes the ones sent before, so that the array always
/// replaces the previous one.
inline visualization_msgs::msg::MarkerArray building_markers(
    const std::vector<TransitionMark>& transitions, const std::map<int, PathPoints>& paths,
    const std::string& frame, const rclcpp::Time& stamp, double path_gap_s = 5.0) {
  using visualization_msgs::msg::Marker;
  const auto base = [&](const std::string& ns, int id, int type, const Colour& colour) {
    Marker m;
    m.header.stamp = stamp;
    m.header.frame_id = frame;
    m.ns = ns;
    m.id = id;
    m.type = type;
    m.action = Marker::ADD;
    m.pose.orientation.w = 1.0;
    m.color.r = colour[0] / 255.f;
    m.color.g = colour[1] / 255.f;
    m.color.b = colour[2] / 255.f;
    m.color.a = 1.f;
    return m;
  };
  const auto point = [](const Eigen::Vector3d& p) {
    geometry_msgs::msg::Point q;
    q.x = p.x();
    q.y = p.y();
    q.z = p.z();
    return q;
  };
  const auto rgba = [](const Colour& colour) {
    std_msgs::msg::ColorRGBA c;
    c.r = colour[0] / 255.f;
    c.g = colour[1] / 255.f;
    c.b = colour[2] / 255.f;
    c.a = 1.f;
    return c;
  };
  visualization_msgs::msg::MarkerArray out;
  Marker clear;
  clear.header.stamp = stamp;
  clear.header.frame_id = frame;
  clear.action = Marker::DELETEALL;
  out.markers.push_back(clear);
  for (const auto& [floor, path] : paths) {
    Marker line = base("path", floor, Marker::LINE_LIST, kPathColour);
    line.scale.x = 0.1;  // m: a line a viewer still draws with the whole building in view
    Marker band = base("path_band", floor, Marker::TRIANGLE_LIST, kPathColour);
    band.scale.x = band.scale.y = band.scale.z = 1.0;
    // One visit of the floor (a run of keyframes): the band's three strips, side by side in the
    // path's plane, between keyframes that are a step apart (a robot turning on the spot adds
    // none).
    const auto add_band = [&](const std::vector<Eigen::Vector3d>& visit) {
      std::vector<Eigen::Vector3d> kept{visit.front()};
      for (size_t i = 1; i < visit.size(); ++i)
        if ((visit[i] - kept.back()).norm() >= kPathBandStepM) kept.push_back(visit[i]);
      if (kept.size() < 2) return;
      // Across the path at each keyframe, horizontal: from its neighbours, or the one before's
      // where the path does not advance horizontally.
      std::vector<Eigen::Vector3d> across(kept.size(), Eigen::Vector3d::UnitY());
      for (size_t i = 0; i < kept.size(); ++i) {
        const Eigen::Vector3d along =
            kept[std::min(i + 1, kept.size() - 1)] - kept[i > 0 ? i - 1 : 0];
        const double horizontal = std::hypot(along.x(), along.y());
        if (horizontal > 1e-6)
          across[i] = {-along.y() / horizontal, along.x() / horizontal, 0.0};
        else if (i > 0)
          across[i] = across[i - 1];
      }
      const double inner = kPathBandHalfM, outer = kPathBandHalfM + kPathBorderM;
      const std::array<std::tuple<double, double, Colour>, 3> strips{
          {{-outer, -inner, kPathBorderColour},
           {-inner, inner, kPathColour},
           {inner, outer, kPathBorderColour}}};
      for (size_t i = 1; i < kept.size(); ++i)
        for (const auto& [from, to, colour] : strips) {
          const Eigen::Vector3d a0 = kept[i - 1] + from * across[i - 1];
          const Eigen::Vector3d a1 = kept[i - 1] + to * across[i - 1];
          const Eigen::Vector3d b0 = kept[i] + from * across[i];
          const Eigen::Vector3d b1 = kept[i] + to * across[i];
          for (const Eigen::Vector3d& v : {a0, a1, b0, b0, a1, b1}) band.points.push_back(point(v));
          band.colors.insert(band.colors.end(), 6, rgba(colour));
        }
    };
    std::vector<Eigen::Vector3d> visit;
    for (size_t i = 0; i < path.size(); ++i) {
      const bool joined =
          i > 0 && static_cast<double>(path[i].first - path[i - 1].first) * 1e-9 <= path_gap_s;
      if (!joined && !visit.empty()) {
        add_band(visit);
        visit.clear();
      }
      if (joined) {
        line.points.push_back(point(path[i - 1].second));
        line.points.push_back(point(path[i].second));
      }
      visit.push_back(path[i].second);
    }
    if (!visit.empty()) add_band(visit);
    if (!line.points.empty()) out.markers.push_back(line);
    if (!band.points.empty()) out.markers.push_back(band);
  }
  for (size_t i = 0; i < transitions.size(); ++i) {
    const TransitionMark& t = transitions[i];
    Marker arrow = base("transition", static_cast<int>(i), Marker::ARROW, kTransitColour);
    arrow.scale.x = 0.12;  // shaft and head diameters, head length (m)
    arrow.scale.y = 0.3;
    arrow.scale.z = 0.4;
    arrow.points = {point(t.departure), point(t.arrival)};
    out.markers.push_back(arrow);
    // In the arrow's colour: white would not show on a viewer with a light background.
    Marker label =
        base("transition_label", static_cast<int>(i), Marker::TEXT_VIEW_FACING, kTransitColour);
    label.pose.position = point(0.5 * (t.departure + t.arrival) + Eigen::Vector3d(0, 0, 0.5));
    label.scale.z = 0.4;
    label.text = transition_label(t);
    out.markers.push_back(label);
  }
  return out;
}

/// The camera view's image with its keypoints painted by their use (3 x 3 pixels each), as rgb8:
/// any image viewer shows what the tracking did with them. Without an image (feature-frame input)
/// the keypoints are painted on black, at the depth's size.
inline sensor_msgs::msg::Image keypoints_image(const strataslam_msgs::msg::CameraView& v) {
  sensor_msgs::msg::Image out;
  out.header = v.header;
  const bool has_image = v.image.width > 0 && v.image.height > 0;
  out.width = has_image ? v.image.width : v.depth.width;
  out.height = has_image ? v.image.height : v.depth.height;
  out.encoding = "rgb8";
  out.is_bigendian = false;
  out.step = out.width * 3;
  out.data.assign(static_cast<size_t>(out.step) * out.height, 0);
  if (has_image) {
    const bool mono = v.image.encoding == "mono8";
    for (uint32_t r = 0; r < out.height; ++r) {
      const uint8_t* src = &v.image.data[static_cast<size_t>(r) * v.image.step];
      uint8_t* dst = &out.data[static_cast<size_t>(r) * out.step];
      if (!mono) {
        std::memcpy(dst, src, out.step);
        continue;
      }
      for (uint32_t c = 0; c < out.width; ++c)
        dst[3 * c] = dst[3 * c + 1] = dst[3 * c + 2] = src[c];
    }
  }
  const int w = static_cast<int>(out.width), h = static_cast<int>(out.height);
  for (size_t i = 0; i < v.u.size() && i < v.v.size(); ++i) {
    const size_t use = i < v.use.size() ? v.use[i] : 0;
    const Colour& col = kKeypointColours[std::min(use, kKeypointColours.size() - 1)];
    const int cu = static_cast<int>(std::lround(v.u[i])),
              cv = static_cast<int>(std::lround(v.v[i]));
    for (int y = std::max(0, cv - 1); y <= std::min(h - 1, cv + 1); ++y)
      for (int x = std::max(0, cu - 1); x <= std::min(w - 1, cu + 1); ++x)
        std::memcpy(&out.data[static_cast<size_t>(y) * out.step + static_cast<size_t>(x) * 3],
                    col.data(), 3);
  }
  return out;
}

}  // namespace strataslam_ros::views
