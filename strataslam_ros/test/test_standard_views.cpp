// The builders of the outputs for standard viewers (src/standard_views.hpp): the building's cloud,
// the markers of paths and transitions, the camera view as a plain image.
#include <gtest/gtest.h>

#include <cmath>
#include <cstring>
#include <map>
#include <string>
#include <vector>

#include "../src/standard_views.hpp"

namespace views = strataslam_ros::views;
using visualization_msgs::msg::Marker;

namespace {

const rclcpp::Time kStamp(1234, 500, RCL_ROS_TIME);

struct MapPoint {
  float x, y, z, floor;
  uint32_t rgb;
};

std::vector<MapPoint> points_of(const sensor_msgs::msg::PointCloud2& c) {
  std::vector<MapPoint> out(c.width);
  for (size_t i = 0; i < out.size(); ++i) std::memcpy(&out[i], &c.data[i * c.point_step], 20);
  return out;
}

uint32_t packed(const views::Colour& c) {
  return (uint32_t{c[0]} << 16) | (uint32_t{c[1]} << 8) | uint32_t{c[2]};
}

views::FloorView floor_view(size_t n, float x0) {
  views::FloorView v;
  for (size_t i = 0; i < n; ++i) v.cloud.points.emplace_back(x0 + static_cast<float>(i), 0.f, 0.f);
  return v;
}

gtsam::Pose3 raised(double z) { return gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(0, 0, z)); }

TEST(MapCloud, EveryPlacedFloorInTheMapFrameWithItsNumberAndColour) {
  std::map<int, views::FloorView> floors{
      {0, floor_view(3, 0)}, {1, floor_view(2, 10)}, {2, floor_view(4, 0)}};
  // Floor 1 three metres up and turned a quarter; floor 2 has no placement yet.
  const std::map<int, gtsam::Pose3> placed{
      {0, gtsam::Pose3()}, {1, gtsam::Pose3(gtsam::Rot3::Yaw(M_PI / 2), gtsam::Point3(0, 0, 3))}};
  const auto c = views::map_cloud(floors, placed, 0, "map", kStamp);
  EXPECT_EQ(c.header.frame_id, "map");
  EXPECT_EQ(rclcpp::Time(c.header.stamp, RCL_ROS_TIME), kStamp);
  ASSERT_EQ(c.fields.size(), 5u);
  const char* names[] = {"x", "y", "z", "floor", "rgb"};
  for (size_t i = 0; i < 5; ++i) {
    EXPECT_EQ(c.fields[i].name, names[i]);
    EXPECT_EQ(c.fields[i].offset, 4 * i);
    EXPECT_EQ(c.fields[i].datatype, sensor_msgs::msg::PointField::FLOAT32);
  }
  EXPECT_EQ(c.point_step, 20u);
  EXPECT_EQ(c.height, 1u);
  EXPECT_EQ(c.row_step, c.point_step * c.width);
  EXPECT_EQ(c.data.size(), size_t{c.row_step});
  const auto p = points_of(c);
  ASSERT_EQ(p.size(), 5u);  // floor 2 is left out
  for (size_t i = 0; i < 3; ++i) {
    EXPECT_FLOAT_EQ(p[i].x, static_cast<float>(i));
    EXPECT_FLOAT_EQ(p[i].z, 0.f);
    EXPECT_FLOAT_EQ(p[i].floor, 0.f);
    EXPECT_EQ(p[i].rgb, packed(views::kFloorColours[0]));  // no camera colours: the floor's
  }
  EXPECT_NEAR(p[3].x, 0.f, 1e-5);  // (10, 0, 0) turned a quarter and raised
  EXPECT_NEAR(p[3].y, 10.f, 1e-5);
  EXPECT_FLOAT_EQ(p[3].z, 3.f);
  EXPECT_FLOAT_EQ(p[4].floor, 1.f);
  EXPECT_EQ(p[4].rgb, packed(views::kFloorColours[1]));
}

TEST(MapCloud, TheCamerasColoursWhenAFloorHasThemAndGreyWhereItHasNot) {
  std::map<int, views::FloorView> floors{{0, floor_view(2, 0)}, {1, floor_view(2, 0)}};
  floors[0].cloud.colors = {{10, 20, 30}, {200, 100, 50}};
  const std::map<int, gtsam::Pose3> placed{{0, gtsam::Pose3()}, {1, raised(3)}};
  const auto p = points_of(views::map_cloud(floors, placed, 0, "map", kStamp));
  ASSERT_EQ(p.size(), 4u);
  EXPECT_EQ(p[0].rgb, packed({10, 20, 30}));
  EXPECT_EQ(p[1].rgb, packed({200, 100, 50}));
  EXPECT_EQ(p[2].rgb,
            packed(views::kUncolouredPoint));  // not its floor's colour among camera colours
  EXPECT_EQ(p[3].rgb, packed(views::kUncolouredPoint));
}

TEST(MapCloud, ThinnedEvenlyToTheBound) {
  std::map<int, views::FloorView> floors{{0, floor_view(1000, 0)}, {1, floor_view(500, 0)}};
  const std::map<int, gtsam::Pose3> placed{{0, gtsam::Pose3()}, {1, raised(3)}};
  const auto c = views::map_cloud(floors, placed, 300, "map", kStamp);
  const auto p = points_of(c);
  EXPECT_EQ(p.size(), 200u + 100u);  // every 5th of each
  EXPECT_FLOAT_EQ(p[1].x, 5.f);
  EXPECT_EQ(views::map_cloud(floors, placed, 1500, "map", kStamp).width, 1500u);  // within it: all
  EXPECT_EQ(views::map_cloud({}, placed, 100, "map", kStamp).width, 0u);
}

TEST(FloorColour, RepeatsAfterThePaletteAndTakesAnyNumber) {
  EXPECT_EQ(views::floor_colour(0), views::kFloorColours[0]);
  EXPECT_EQ(views::floor_colour(13), views::kFloorColours[3]);
  EXPECT_EQ(views::floor_colour(-1), views::kFloorColours[9]);
}

TEST(TransitionLabel, TypeFloorsAndTheHeightWhenMeasured) {
  views::TransitionMark t{"elevator", 0, 1, 3.894, {}, {}};
  EXPECT_EQ(views::transition_label(t), "elevator 0->1 +3.89 m");
  t = {"stairs", 2, 1, -3.5, {}, {}};
  EXPECT_EQ(views::transition_label(t), "stairs 2->1 -3.50 m");
  t.delta_z.reset();
  EXPECT_EQ(views::transition_label(t), "stairs 2->1");
}

TEST(DrawnArrival, TheRecordedKeyframeUnlessItIsStillAtTheHeightItLeft) {
  const Eigen::Vector3d departure(5, 0, 0), in_cabin(5, 0.2, 0.1), on_floor(5, 1, 2.9),
      later(9, 1, 3.0);
  const views::PathPoints path{
      {90, {0, 0, 2.95}},  // an earlier visit of the floor: before the arrival
      {100, in_cabin},
      {101, {5, 0.3, 0.2}},
      {110, on_floor},
      {120, later}};
  // A ride: the keyframe the map records was taken in the cabin; the first one at the floor's
  // height is drawn.
  EXPECT_EQ(views::drawn_arrival(departure, in_cabin, 100, 3.0, path), on_floor);
  EXPECT_EQ(views::drawn_arrival(departure, in_cabin, 100, -3.0, path),
            on_floor);  // the sign does not matter
  // Stairs: the recorded keyframe is already at the height.
  EXPECT_EQ(views::drawn_arrival(departure, on_floor, 110, 3.0, path), on_floor);
  // No height measured, or no keyframe at it yet: the recorded one.
  EXPECT_EQ(views::drawn_arrival(departure, in_cabin, 100, std::nullopt, path), in_cabin);
  EXPECT_EQ(views::drawn_arrival(departure, in_cabin, 100, 3.0, {{100, in_cabin}}), in_cabin);
}

TEST(BuildingMarkers, PathsByFloorAndAnArrowWithItsLabelPerTransition) {
  const double s = 1e9;
  std::map<int, views::PathPoints> paths;
  // Floor 0: four keyframes (one of them 0.1 m after another), then another visit 60 s later (not
  // joined to the first).
  paths[0] = {
      {static_cast<int64_t>(0 * s), {0, 0, 0}},     {static_cast<int64_t>(1 * s), {1, 0, 0}},
      {static_cast<int64_t>(1.5 * s), {1.1, 0, 0}}, {static_cast<int64_t>(2 * s), {2, 0, 0}},
      {static_cast<int64_t>(62 * s), {2, 5, 0}},    {static_cast<int64_t>(63 * s), {3, 5, 0}}};
  paths[1] = {{static_cast<int64_t>(10 * s), {2, 0, 3}}, {static_cast<int64_t>(11 * s), {3, 0, 3}}};
  paths[2] = {{static_cast<int64_t>(70 * s), {0, 0, 6}}};  // one keyframe: nothing to draw yet
  const std::vector<views::TransitionMark> transitions{
      {"elevator", 0, 1, 3.0, {2, 0, 0}, {2, 0, 3}}};
  const auto m = views::building_markers(transitions, paths, "map", kStamp).markers;
  ASSERT_EQ(m.size(), 7u);  // clear; a line and a band per floor with a path; arrow and label
  EXPECT_EQ(m[0].action, Marker::DELETEALL);
  for (const auto& marker : m) {
    EXPECT_EQ(marker.header.frame_id, "map");
    EXPECT_EQ(rclcpp::Time(marker.header.stamp, RCL_ROS_TIME), kStamp);
  }
  // The path as a white line, for a viewer that draws it wide on a dark background.
  const Marker& line = m[1];
  EXPECT_EQ(line.ns, "path");
  EXPECT_EQ(line.id, 0);
  EXPECT_EQ(line.type, Marker::LINE_LIST);
  ASSERT_EQ(line.points.size(), 8u);  // three segments, and 62-63: the 60 s gap is not drawn
  EXPECT_DOUBLE_EQ(line.points[5].x, 2.0);
  EXPECT_DOUBLE_EQ(line.points[6].y, 5.0);
  EXPECT_FLOAT_EQ(line.color.r, 245 / 255.f);
  EXPECT_FLOAT_EQ(line.color.b, 245 / 255.f);
  EXPECT_FLOAT_EQ(line.color.a, 1.f);
  EXPECT_TRUE(line.colors.empty());
  EXPECT_DOUBLE_EQ(line.scale.x, 0.1);
  // The same path as a band in its plane, white between two black borders: three strips of two
  // triangles per segment, a colour per vertex. The keyframe 0.1 m on is less than a step: no
  // segment of its own.
  const Marker& band = m[2];
  EXPECT_EQ(band.ns, "path_band");
  EXPECT_EQ(band.id, 0);
  EXPECT_EQ(band.type, Marker::TRIANGLE_LIST);
  ASSERT_EQ(band.points.size(), 54u);  // 2 segments and 1, 18 vertices each
  ASSERT_EQ(band.colors.size(), band.points.size());
  for (size_t i = 0; i < band.points.size(); ++i) {
    const bool white = (i / 6) % 3 == 1;
    EXPECT_FLOAT_EQ(band.colors[i].r, (white ? 245 : 20) / 255.f) << i;
    EXPECT_FLOAT_EQ(band.colors[i].g, band.colors[i].r) << i;
    EXPECT_FLOAT_EQ(band.colors[i].a, 1.f) << i;
    // Both visits run along x: the white 0.08 m to each side of the path, the borders to 0.16 m.
    const double side = std::abs(band.points[i].y - (i < 36 ? 0.0 : 5.0));
    if (white)
      EXPECT_NEAR(side, 0.08, 1e-9) << i;
    else
      EXPECT_TRUE(std::abs(side - 0.08) < 1e-9 || std::abs(side - 0.16) < 1e-9) << i << " " << side;
    EXPECT_DOUBLE_EQ(band.points[i].z, 0.0) << i;
  }
  EXPECT_DOUBLE_EQ(band.points[0].x, 0.0);
  EXPECT_DOUBLE_EQ(band.points[0].y, -0.16);
  EXPECT_DOUBLE_EQ(band.points[35].x, 2.0);  // the first visit ends where its last keyframe is
  EXPECT_EQ(m[3].ns, "path");
  EXPECT_EQ(m[3].id, 1);
  EXPECT_EQ(m[3].points.size(), 2u);
  EXPECT_EQ(m[3].color, line.color);
  EXPECT_EQ(m[4].ns, "path_band");
  EXPECT_EQ(m[4].id, 1);
  ASSERT_EQ(m[4].points.size(), 18u);
  EXPECT_DOUBLE_EQ(m[4].points[0].z, 3.0);
  EXPECT_FLOAT_EQ(m[5].color.r, 0.f);  // the transition, in its own colour
  EXPECT_EQ(m[5].ns, "transition");
  EXPECT_EQ(m[5].type, Marker::ARROW);
  ASSERT_EQ(m[5].points.size(), 2u);
  EXPECT_DOUBLE_EQ(m[5].points[0].z, 0.0);
  EXPECT_DOUBLE_EQ(m[5].points[1].z, 3.0);
  EXPECT_EQ(m[6].ns, "transition_label");
  EXPECT_EQ(m[6].type, Marker::TEXT_VIEW_FACING);
  EXPECT_EQ(m[6].text, "elevator 0->1 +3.00 m");
  EXPECT_EQ(m[6].color, m[5].color);            // in the arrow's colour: it shows on any background
  EXPECT_DOUBLE_EQ(m[6].pose.position.z, 2.0);  // above the middle of the arrow
  // Nothing mapped: the array still clears what was drawn.
  const auto empty = views::building_markers({}, {}, "map", kStamp).markers;
  ASSERT_EQ(empty.size(), 1u);
  EXPECT_EQ(empty[0].action, Marker::DELETEALL);
}

TEST(BuildingMarkers, ThePathBandKeepsItsSideWhereThePathOnlyClimbs) {
  // Along x, then straight up (no horizontal advance to take the band's side from), from the
  // first keyframe in the second path.
  std::map<int, views::PathPoints> paths;
  paths[0] = {{0, {0, 0, 0}}, {1, {1, 0, 0}}, {2, {1, 0, 1}}, {3, {1, 0, 2}}};
  paths[1] = {{0, {0, 0, 0}}, {1, {0, 0, 1}}};
  const auto m = views::building_markers({}, paths, "map", kStamp).markers;
  ASSERT_EQ(m.size(), 5u);
  for (const size_t k : {size_t{2}, size_t{4}}) {
    ASSERT_EQ(m[k].ns, "path_band");
    ASSERT_EQ(m[k].points.size(), k == 2 ? 54u : 18u);
    for (const auto& p : m[k].points) {
      EXPECT_TRUE(std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z));
      EXPECT_LE(std::abs(p.y), 0.16 + 1e-9);  // to the sides, along y, all the way up
      EXPECT_NEAR(p.x, std::round(p.x), 1e-9);
    }
  }
}

strataslam_msgs::msg::CameraView camera_view(const std::string& encoding, uint32_t w, uint32_t h) {
  strataslam_msgs::msg::CameraView v;
  v.header.frame_id = "camera";
  v.header.stamp = kStamp;
  v.depth.width = w;
  v.depth.height = h;
  if (encoding.empty()) return v;
  const uint32_t ch = encoding == "mono8" ? 1 : 3;
  v.image.width = w;
  v.image.height = h;
  v.image.encoding = encoding;
  v.image.step = w * ch;
  v.image.data.assign(static_cast<size_t>(w) * h * ch, 0);
  for (size_t i = 0; i < v.image.data.size(); ++i)
    v.image.data[i] = static_cast<uint8_t>(100 + i % 50);
  return v;
}

views::Colour pixel(const sensor_msgs::msg::Image& m, uint32_t x, uint32_t y) {
  const uint8_t* p = &m.data[static_cast<size_t>(y) * m.step + x * 3];
  return {p[0], p[1], p[2]};
}

TEST(KeypointsImage, TheImageWithEveryKeypointPaintedInTheColourOfItsUse) {
  auto v = camera_view("rgb8", 8, 6);
  v.u = {4.2f, 0.f, 7.4f};
  v.v = {3.f, 0.f, 5.f};
  v.use = {strataslam_msgs::msg::CameraView::INLIER, strataslam_msgs::msg::CameraView::UNMATCHED,
           strataslam_msgs::msg::CameraView::NOT_TRACKED};
  const auto out = views::keypoints_image(v);
  EXPECT_EQ(out.header.frame_id, "camera");
  EXPECT_EQ(out.encoding, "rgb8");
  EXPECT_EQ(out.width, 8u);
  EXPECT_EQ(out.height, 6u);
  EXPECT_EQ(out.step, 24u);
  ASSERT_EQ(out.data.size(), 8u * 6u * 3u);
  for (uint32_t y = 2; y <= 4; ++y)
    for (uint32_t x = 3; x <= 5; ++x) EXPECT_EQ(pixel(out, x, y), views::kKeypointColours[2]);
  EXPECT_EQ(pixel(out, 0, 0), views::kKeypointColours[0]);  // at a corner: cut at the image's edge
  EXPECT_EQ(pixel(out, 1, 1), views::kKeypointColours[0]);
  EXPECT_EQ(pixel(out, 7, 5), views::kKeypointColours[3]);
  // Away from the keypoints, the image as it came.
  const uint8_t* src = &v.image.data[1 * v.image.step + 6 * 3];
  EXPECT_EQ(pixel(out, 6, 1), (views::Colour{src[0], src[1], src[2]}));
}

TEST(KeypointsImage, AGreyImageInGreyAndNoImageInBlack) {
  auto mono = camera_view("mono8", 4, 3);
  const auto grey = views::keypoints_image(mono);
  EXPECT_EQ(grey.encoding, "rgb8");
  const uint8_t g = mono.image.data[2 * mono.image.step + 1];
  EXPECT_EQ(pixel(grey, 1, 2), (views::Colour{g, g, g}));
  // Feature-frame input: no image reaches the node; the keypoints go on black, at the depth's size.
  // A keypoint with a `use` this build does not know takes the last colour, and one without a `use`
  // the first.
  auto none = camera_view("", 5, 4);
  none.u = {2.f, 4.f};
  none.v = {2.f, 0.f};
  none.use = {200};
  const auto black = views::keypoints_image(none);
  EXPECT_EQ(black.width, 5u);
  EXPECT_EQ(black.height, 4u);
  EXPECT_EQ(pixel(black, 0, 0), (views::Colour{0, 0, 0}));
  EXPECT_EQ(pixel(black, 2, 2), views::kKeypointColours[3]);
  EXPECT_EQ(pixel(black, 4, 0), views::kKeypointColours[0]);
}

}  // namespace
