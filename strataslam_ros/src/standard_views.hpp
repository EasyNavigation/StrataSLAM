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
#include <limits>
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
#include "strataslam_msgs/msg/level_line.hpp"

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
/// The robot, as the live view draws it: a ball where it is, a pole from it to above the building
/// and, on top of the pole, a flat arrowhead pointing where it faces, outlined in near-black. Seen
/// from above the arrowhead covers whatever is under it, so a top view always shows the robot.
inline constexpr Colour kRobotColour{255, 215, 0};
inline constexpr Colour kOutlineColour{40, 40, 40};
inline constexpr double kRobotBaseM = 0.3;  ///< radius of the ball
inline constexpr double kRobotMarkM = 1.5;  ///< least length of the arrowhead
/// The arrowhead's length as a share of the building's side (its larger horizontal extent), as in
/// the live view: it stays visible with the whole building in view.
inline constexpr double kRobotMarkShare = 0.04;

/// The arrowhead's length for a building `extent_m` across: kRobotMarkShare of it, and at least
/// kRobotMarkM.
inline double robot_mark_m(double extent_m) {
  return std::max(kRobotMarkM, kRobotMarkShare * extent_m);
}
inline constexpr double kPoleAboveM = 0.5;  ///< the arrowhead this far above the building's top
/// A transition whose two ends are closer in height than this is drawn as one arrow between them.
inline constexpr double kFlatTransitionM = 0.05;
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
/// packing): the floor's colour, the live view's, so that a viewer that draws `rgb` shows each
/// floor in its colour with nothing to set; with `camera`, the camera's colours instead (grey where
/// no image coloured a point), the live view's layer "colour". At most `max_points`: beyond it
/// every floor is thinned evenly. A floor without a placement is left out.
inline sensor_msgs::msg::PointCloud2 map_cloud(const std::map<int, FloorView>& floors,
                                               const std::map<int, gtsam::Pose3>& map_from_floor,
                                               size_t max_points, const std::string& frame,
                                               const rclcpp::Time& stamp, bool camera = false) {
  size_t total = 0;
  for (const auto& [k, view] : floors)
    if (map_from_floor.count(k)) total += view.cloud.points.size();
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
    const uint32_t flat = packed(camera ? kUncolouredPoint : floor_colour(k));
    for (size_t i = 0; i < view.cloud.points.size(); i += step) {
      const Eigen::Vector3f p = R * view.cloud.points[i] + t;
      const uint32_t rgb = camera && own_colours ? packed(view.cloud.colors[i]) : flat;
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
/// transition as a vertical arrow from its departure to the height it arrived at (`transition`),
/// a line from there to its arrival (`transition_across`), a ball at each end (`transition_ends`)
/// and its label (`transition_label`); a transition between two ends at one height, as one arrow
/// from end to end. The first marker deletes the ones sent before, so that the array always
/// replaces the previous one.
inline visualization_msgs::msg::MarkerArray building_markers(
    const std::vector<TransitionMark>& transitions, const std::map<int, PathPoints>& paths,
    const std::string& frame, const rclcpp::Time& stamp, double path_gap_s = 5.0,
    double transition_scale = 1.0) {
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
    const int id = static_cast<int>(i);
    // Up or down first, then across: a vertical arrow above (or below) where it left, to the height
    // it arrived at, then a line on to where it arrived. One arrow from end to end across a ride
    // looks, from above, like a move on the floor. Given by its two points, whose thickness every
    // viewer keeps (given by a pose and a length, PlotJuggler widens it with its length).
    const double rise = t.arrival.z() - t.departure.z();
    const Eigen::Vector3d turn(t.departure.x(), t.departure.y(), t.arrival.z());
    Marker arrow = base("transition", id, Marker::ARROW, kTransitColour);
    arrow.scale.x = 0.08 * transition_scale;  // shaft and head diameters, head length (m)
    arrow.scale.y = 0.24 * transition_scale;
    arrow.scale.z = 0.4 * transition_scale;
    arrow.points = {point(t.departure),
                    point(std::abs(rise) >= kFlatTransitionM ? turn : t.arrival)};
    out.markers.push_back(arrow);
    if (std::abs(rise) >= kFlatTransitionM &&
        std::hypot(t.arrival.x() - turn.x(), t.arrival.y() - turn.y()) >= kFlatTransitionM) {
      Marker across = base("transition_across", id, Marker::LINE_LIST, kTransitColour);
      across.scale.x = 0.06;
      across.points = {point(turn), point(t.arrival)};
      out.markers.push_back(across);
    }
    Marker ends = base("transition_ends", id, Marker::SPHERE_LIST, kTransitColour);
    ends.scale.x = ends.scale.y = ends.scale.z = 0.3 * transition_scale;
    ends.points = {point(t.departure), point(t.arrival)};
    out.markers.push_back(ends);
    // In the arrow's colour: white would not show on a viewer with a light background.
    Marker label = base("transition_label", id, Marker::TEXT_VIEW_FACING, kTransitColour);
    label.pose.position = point(Eigen::Vector3d(t.departure.x(), t.departure.y(),
                                                std::max(t.departure.z(), t.arrival.z()) + 0.5));
    label.scale.z = 0.4 * transition_scale;
    label.text = transition_label(t);
    out.markers.push_back(label);
  }
  return out;
}

/// The building's markers for a top view: the same paths and transitions, every point lifted to
/// `top_z` (above the building), so that no floor's cloud covers them when seen from above. The
/// transitions are flat there: an arrow from where each left to where it arrived, its ends and its
/// label, `transition_scale` times their size in the building's markers (a top view shows the
/// whole building at once).
inline visualization_msgs::msg::MarkerArray top_view_markers(
    std::vector<TransitionMark> transitions, std::map<int, PathPoints> paths, double top_z,
    const std::string& frame, const rclcpp::Time& stamp, double transition_scale = 1.0) {
  for (auto& t : transitions) t.departure.z() = t.arrival.z() = top_z;
  for (auto& [floor, path] : paths)
    for (auto& point : path) point.second.z() = top_z;
  return building_markers(transitions, paths, frame, stamp, 5.0, transition_scale);
}

/// A sample of the level line (strataslam_msgs/LevelLine): `height` in the series of `floor` (a
/// transition, or no floor: `transition`) and, when the robot has just left another series
/// (`previous_floor`, -1 for a transition), in that one too, so that its line reaches this sample;
/// NaN in every other series. One series per floor found so far (`floors_found`, and at least up to
/// the floors named). `barometer`: the barometric height in the robot's height reference.
inline strataslam_msgs::msg::LevelLine level_line(
    int floor, double height, std::optional<int> previous_floor, size_t floors_found,
    std::optional<double> barometer, const std::string& frame, const rclcpp::Time& stamp) {
  constexpr double kNone = std::numeric_limits<double>::quiet_NaN();
  strataslam_msgs::msg::LevelLine m;
  m.header.stamp = stamp;
  m.header.frame_id = frame;
  m.floor = floor;
  m.height = height;
  size_t n = floors_found;
  for (const int f : {floor, previous_floor.value_or(-1)})
    if (f >= 0) n = std::max(n, static_cast<size_t>(f) + 1);
  m.floors.assign(n, kNone);
  m.transition = kNone;
  const auto set = [&](int f) {
    if (f < 0)
      m.transition = height;
    else
      m.floors[static_cast<size_t>(f)] = height;
  };
  set(floor < 0 ? -1 : floor);
  if (previous_floor && std::max(*previous_floor, -1) != std::max(floor, -1))
    set(std::max(*previous_floor, -1));
  m.barometer = barometer.value_or(kNone);
  return m;
}

/// The robot at `position` (the frame the floors are placed in), facing `heading` (a horizontal
/// direction; none or zero, an octagon instead of the arrowhead): its ball (`robot_base`), its pole
/// (`robot_pole`) up to `kPoleAboveM` above `top_z` (the building's top) and there the arrowhead
/// (`robot_mark`) and its outline (`robot_outline`), `mark_m` long (see robot_mark_m).
inline visualization_msgs::msg::MarkerArray robot_markers(const Eigen::Vector3d& position,
                                                          std::optional<Eigen::Vector2d> heading,
                                                          double top_z, const std::string& frame,
                                                          const rclcpp::Time& stamp,
                                                          double mark_m = kRobotMarkM) {
  using visualization_msgs::msg::Marker;
  const auto base = [&](const std::string& ns, int type, const Colour& colour) {
    Marker m;
    m.header.stamp = stamp;
    m.header.frame_id = frame;
    m.ns = ns;
    m.id = 0;
    m.type = type;
    m.action = Marker::ADD;
    m.pose.orientation.w = 1.0;
    m.color.r = colour[0] / 255.f;
    m.color.g = colour[1] / 255.f;
    m.color.b = colour[2] / 255.f;
    m.color.a = 1.f;
    return m;
  };
  const auto point = [](double x, double y, double z) {
    geometry_msgs::msg::Point q;
    q.x = x;
    q.y = y;
    q.z = z;
    return q;
  };
  const double top = std::max(top_z, position.z()) + kPoleAboveM;
  visualization_msgs::msg::MarkerArray out;
  Marker ball = base("robot_base", Marker::SPHERE, kRobotColour);
  ball.pose.position = point(position.x(), position.y(), position.z());
  ball.scale.x = ball.scale.y = ball.scale.z = 2 * kRobotBaseM;
  out.markers.push_back(ball);
  Marker pole = base("robot_pole", Marker::LINE_LIST, kRobotColour);
  pole.scale.x = 0.08;
  pole.points = {point(position.x(), position.y(), position.z()),
                 point(position.x(), position.y(), top)};
  out.markers.push_back(pole);
  // The outline, in the robot's frame (x forward, y left) and in lengths of the mark: the
  // arrowhead (tip, back left, notch, back right), the live view's, or an octagon without a
  // heading.
  std::vector<Eigen::Vector2d> shape;
  Eigen::Vector2d forward(1, 0);
  const bool faces = heading && heading->norm() > 1e-6;
  if (faces) {
    forward = heading->normalized();
    shape = {{0.55, 0.0}, {-0.45, 0.375}, {-0.15, 0.0}, {-0.45, -0.375}};
  } else {
    for (int i = 0; i < 8; ++i)
      shape.emplace_back(0.4 * std::cos(i * M_PI / 4), 0.4 * std::sin(i * M_PI / 4));
  }
  const Eigen::Vector2d left(-forward.y(), forward.x());
  std::vector<geometry_msgs::msg::Point> corners;
  for (const auto& c : shape) {
    const Eigen::Vector2d p = position.head<2>() + mark_m * (c.x() * forward + c.y() * left);
    corners.push_back(point(p.x(), p.y(), top));
  }
  Marker mark = base("robot_mark", Marker::TRIANGLE_LIST, kRobotColour);
  mark.scale.x = mark.scale.y = mark.scale.z = 1.0;
  if (faces) {  // two triangles that meet along the axis, tip to notch
    mark.points = {corners[0], corners[1], corners[2], corners[0], corners[2], corners[3]};
  } else {  // a fan around the centre
    for (size_t i = 0; i < corners.size(); ++i)
      mark.points.insert(mark.points.end(), {point(position.x(), position.y(), top), corners[i],
                                             corners[(i + 1) % corners.size()]});
  }
  out.markers.push_back(mark);
  Marker outline = base("robot_outline", Marker::LINE_STRIP, kOutlineColour);
  outline.scale.x = 0.06;
  outline.points = corners;
  outline.points.push_back(corners.front());
  for (auto& p : outline.points) p.z += 0.01;  // over the arrowhead, not in it
  out.markers.push_back(outline);
  return out;
}

/// The height under which `share` of a cloud's points lie (its field `z`, FLOAT32): its top
/// without the few stray points above the roof (a reflection, a lamp post seen through a window).
/// None for an empty cloud or one without a FLOAT32 `z`.
inline std::optional<double> high_z(const sensor_msgs::msg::PointCloud2& cloud,
                                    double share = 0.99) {
  const auto field = std::find_if(cloud.fields.begin(), cloud.fields.end(), [](const auto& f) {
    return f.name == "z" && f.datatype == sensor_msgs::msg::PointField::FLOAT32;
  });
  const size_t n = static_cast<size_t>(cloud.width) * cloud.height;
  if (field == cloud.fields.end() || n == 0 || cloud.point_step < field->offset + 4 ||
      cloud.data.size() < n * cloud.point_step)
    return std::nullopt;
  std::vector<float> z(n);
  for (size_t i = 0; i < n; ++i)
    std::memcpy(&z[i], &cloud.data[i * cloud.point_step + field->offset], 4);
  const auto at = z.begin() + static_cast<std::ptrdiff_t>(std::min(
                                  n - 1, static_cast<size_t>(share * static_cast<double>(n))));
  std::nth_element(z.begin(), at, z.end());
  return *at;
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
