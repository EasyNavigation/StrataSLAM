// strataslam_node: hosts the ROS-free core pipeline (SlamSystem) behind the topics, services and TF
// of the plan (section 11). All SLAM logic lives in strataslam_core; this file only converts
// messages.
#include <pwd.h>
#include <unistd.h>

#include <algorithm>
#include <ament_index_cpp/get_package_prefix.hpp>
#include <ament_index_cpp/get_package_share_path.hpp>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <deque>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <filesystem>
#include <fstream>
#include <functional>
#include <future>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <initializer_list>
#include <iomanip>
#include <map>
#include <memory>
#include <message_filters/subscriber.hpp>
#include <message_filters/sync_policies/approximate_time.hpp>
#include <message_filters/synchronizer.hpp>
#include <mutex>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <numeric>
#include <optional>
#include <random>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/serialization.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <rosbag2_compression/sequential_compression_reader.hpp>
#include <rosbag2_cpp/reader.hpp>
#include <rosbag2_storage/metadata_io.hpp>
#include <rosbag2_storage/topic_metadata.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/fluid_pressure.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <set>
#include <sstream>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <string>
#include <tf2_msgs/msg/tf_message.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_broadcaster.hpp>
#include <tf2_ros/transform_listener.hpp>
#include <thread>
#include <type_traits>
#include <unordered_set>
#include <utility>
#include <visualization_msgs/msg/marker_array.hpp>

#include "load_policy.hpp"
#include "run_command.hpp"
#include "save_queue.hpp"
#include "standard_views.hpp"
#include "strataslam/common/logging.hpp"
#include "strataslam/config/config_loader.hpp"
#include "strataslam/frontend/depth_utils.hpp"
#include "strataslam/frontend/feature_extractor.hpp"
#include "strataslam/fusion/fusion.hpp"
#include "strataslam/io/map_io.hpp"
#include "strataslam/mapping/occupancy_grid.hpp"
#include "strataslam/pipeline/live_output.hpp"
#include "strataslam/pipeline/slam_system.hpp"
#include "strataslam/sensors/barometer.hpp"
#include "strataslam/sensors/imu_failover.hpp"
#include "strataslam/sensors/input_checks.hpp"
#include "strataslam/sensors/lidar_merger.hpp"
#include "strataslam_msgs/msg/camera_view.hpp"
#include "strataslam_msgs/msg/feature_frame.hpp"
#include "strataslam_msgs/msg/floor_state.hpp"
#include "strataslam_msgs/msg/instance.hpp"
#include "strataslam_msgs/msg/transition.hpp"
#include "strataslam_msgs/srv/mark_floor_change.hpp"
#include "sweep_hold.hpp"

namespace strataslam_ros {

using strataslam::Timestamp;
namespace sm = sensor_msgs::msg;

namespace {

/// Whether a message_filters subscriber takes an rclcpp::QoS (ROS 2 Lyrical) or only the rmw
/// profile (Jazzy).
template <typename Sub, typename = void>
struct TakesQos : std::false_type {};
template <typename Sub>
struct TakesQos<Sub, std::void_t<decltype(std::declval<Sub&>().subscribe(
                         std::declval<rclcpp::Node*>(), std::declval<const std::string&>(),
                         std::declval<const rclcpp::QoS&>()))>> : std::true_type {};

template <typename Sub>
void subscribe(Sub& sub, rclcpp::Node* node, const std::string& topic, const rclcpp::QoS& qos,
               const rclcpp::SubscriptionOptions& options) {
  if constexpr (TakesQos<Sub>::value)
    sub.subscribe(node, topic, qos, options);
  else
    sub.subscribe(node, topic, qos.get_rmw_qos_profile(), options);
}

/// Where the colour of a pixel is in an image of one of the colour encodings the camera takes:
/// bytes per pixel and the offsets of red, green and blue in them. A ZED publishes bgra8.
struct ColorLayout {
  int channels;
  int r, g, b;
};

std::optional<ColorLayout> color_layout(const std::string& encoding) {
  if (encoding == "mono8") return ColorLayout{1, 0, 0, 0};
  if (encoding == "rgb8") return ColorLayout{3, 0, 1, 2};
  if (encoding == "bgr8") return ColorLayout{3, 2, 1, 0};
  if (encoding == "rgba8") return ColorLayout{4, 0, 1, 2};
  if (encoding == "bgra8") return ColorLayout{4, 2, 1, 0};
  return std::nullopt;
}

/// Core logging interface wired to rclcpp.
class RclcppLogger final : public strataslam::Logger {
 public:
  explicit RclcppLogger(rclcpp::Logger l) : l_(l) {}
  void log(strataslam::LogLevel level, const std::string& m) override {
    switch (level) {
      case strataslam::LogLevel::Debug:
        RCLCPP_DEBUG(l_, "%s", m.c_str());
        break;
      case strataslam::LogLevel::Info:
        RCLCPP_INFO(l_, "%s", m.c_str());
        break;
      case strataslam::LogLevel::Warn:
        RCLCPP_WARN(l_, "%s", m.c_str());
        break;
      case strataslam::LogLevel::Error:
        RCLCPP_ERROR(l_, "%s", m.c_str());
        break;
    }
  }

 private:
  rclcpp::Logger l_;
};

Timestamp stamp_ns(const builtin_interfaces::msg::Time& t) {
  return static_cast<Timestamp>(t.sec) * 1000000000LL + t.nanosec;
}

gtsam::Pose3 to_pose(const geometry_msgs::msg::Transform& t) {
  return strataslam::pose_from(t.rotation.w, t.rotation.x, t.rotation.y, t.rotation.z,
                               {t.translation.x, t.translation.y, t.translation.z});
}

gtsam::Pose3 from_transform(const geometry_msgs::msg::Transform& t) {
  return strataslam::pose_from(t.rotation.w, t.rotation.x, t.rotation.y, t.rotation.z,
                               {t.translation.x, t.translation.y, t.translation.z});
}

geometry_msgs::msg::Transform to_transform(const gtsam::Pose3& p) {
  geometry_msgs::msg::Transform t;
  const auto q = p.rotation().toQuaternion();
  t.translation.x = p.x();
  t.translation.y = p.y();
  t.translation.z = p.z();
  t.rotation.w = q.w();
  t.rotation.x = q.x();
  t.rotation.y = q.y();
  t.rotation.z = q.z();
  return t;
}

std::string expand_home(std::string dir);

std::string expand_map_dir(std::string dir) {
  const std::time_t now = std::time(nullptr);
  std::tm tm{};
  localtime_r(&now, &tm);
  char date[16], tim[16];
  std::strftime(date, sizeof date, "%Y%m%d", &tm);
  std::strftime(tim, sizeof tim, "%H%M%S", &tm);
  const auto replace = [&](const std::string& from, const std::string& to) {
    for (size_t p = dir.find(from); p != std::string::npos; p = dir.find(from, p + to.size()))
      dir.replace(p, from.size(), to);
  };
  replace("{date}", date);
  replace("{time}", tim);
  return expand_home(dir);
}

/// "~" and "~/..." are the user's home (HOME, else the password database); "~name/..." is that
/// user's home.
std::string expand_home(std::string dir) {
  // "~" and "~/..." are the user's home (HOME, else the password database); "~name/..." is that
  // user's home. Before, any leading "~" became HOME ("~root/maps" -> "/home/userroot/maps"; audit
  // A6-08).
  if (!dir.empty() && dir[0] == '~') {
    const size_t slash = dir.find('/');
    const std::string user =
        dir.substr(1, slash == std::string::npos ? std::string::npos : slash - 1);
    const std::string rest = slash == std::string::npos ? "" : dir.substr(slash);
    std::string home;
    if (user.empty()) {
      if (const char* h = std::getenv("HOME"); h && *h)
        home = h;
      else if (const passwd* pw = getpwuid(getuid()))
        home = pw->pw_dir;
    } else if (const passwd* pw = getpwnam(user.c_str())) {
      home = pw->pw_dir;
    }
    if (!home.empty()) dir = home + rest;
  }
  return dir;
}

/// Reads one scalar field of a PointCloud2 point as double.
/// Bytes a supported PointField occupies (0 = unsupported type).
size_t field_size(const sm::PointField& f) {
  switch (f.datatype) {
    case sm::PointField::FLOAT32:
    case sm::PointField::UINT32:
    case sm::PointField::INT32:
      return 4;
    case sm::PointField::FLOAT64:
      return 8;
    case sm::PointField::UINT16:
    case sm::PointField::INT16:
      return 2;
    case sm::PointField::UINT8:
    case sm::PointField::INT8:
      return 1;
    default:
      return 0;
  }
}

/// Why a PointCloud2 cannot be read safely, or an empty string. The layout comes from the message
/// itself (a driver, a bag), so it is checked before any byte is read: every field must lie inside
/// a point, and the buffer must hold width x height points of point_step bytes.
std::string cloud_layout_error(const sm::PointCloud2& m,
                               std::initializer_list<const sm::PointField*> fields) {
  for (const auto* f : fields) {
    if (!f) continue;
    const size_t size = field_size(*f);
    if (size == 0)
      return "field '" + f->name + "' has an unsupported datatype " + std::to_string(f->datatype);
    if (f->count != 1)
      return "field '" + f->name + "' has count " + std::to_string(f->count) + " (expected 1)";
    if (static_cast<size_t>(f->offset) + size > m.point_step)
      return "field '" + f->name + "' (offset " + std::to_string(f->offset) +
             ") does not fit in point_step " + std::to_string(m.point_step);
  }
  const uint64_t n = static_cast<uint64_t>(m.width) * m.height;
  if (n > 0 && m.point_step == 0) return "point_step is 0";
  if (m.height > 1 && m.row_step < static_cast<uint64_t>(m.width) * m.point_step)
    return "row_step " + std::to_string(m.row_step) + " < width x point_step";
  const uint64_t row = m.height > 1 ? m.row_step : static_cast<uint64_t>(m.width) * m.point_step;
  const uint64_t needed =
      n == 0 ? 0 : (m.height - 1) * row + static_cast<uint64_t>(m.width) * m.point_step;
  if (m.data.size() < needed)
    return "data holds " + std::to_string(m.data.size()) +
           " bytes, width x height x point_step needs " + std::to_string(needed);
  return {};
}

double read_field(const uint8_t* p, const sm::PointField& f) {
  switch (f.datatype) {
    case sm::PointField::FLOAT32: {
      float v;
      std::memcpy(&v, p + f.offset, 4);
      return v;
    }
    case sm::PointField::FLOAT64: {
      double v;
      std::memcpy(&v, p + f.offset, 8);
      return v;
    }
    case sm::PointField::UINT32: {
      uint32_t v;
      std::memcpy(&v, p + f.offset, 4);
      return v;
    }
    case sm::PointField::INT32: {
      int32_t v;
      std::memcpy(&v, p + f.offset, 4);
      return v;
    }
    case sm::PointField::UINT16: {
      uint16_t v;
      std::memcpy(&v, p + f.offset, 2);
      return v;
    }
    case sm::PointField::INT16: {
      int16_t v;
      std::memcpy(&v, p + f.offset, 2);
      return v;
    }
    case sm::PointField::UINT8:
      return p[f.offset];
    case sm::PointField::INT8:
      return static_cast<int8_t>(p[f.offset]);
    default:
      return 0.0;
  }
}

}  // namespace

class StrataslamNode : public rclcpp::Node {
 public:
  explicit StrataslamNode(const rclcpp::NodeOptions& options)
      : rclcpp::Node("strataslam_node", options) {
    profile_path_ = declare_parameter<std::string>("profile", "");
    vocabulary_path_ = declare_parameter<std::string>("vocabulary", "");
    features_topic_ = declare_parameter<std::string>("features_topic", "");
    cloud_period_s_ = declare_parameter<double>("cloud_period_s", 5.0);
    bag_path_ = declare_parameter<std::string>("bag", "");
    wait_for_viewer_s_ = declare_parameter<double>("wait_for_viewer_s", 0.0);

    try {
      load_profile();
    } catch (const std::exception& e) {
      // A node that cannot start must not leave its container (and `ros2 launch`) waiting forever.
      // Shutting down here, inside the container's load request, could end the process before it
      // answers the launch, which then waits for that answer: the node is created, does nothing,
      // and ends the process just after.
      RCLCPP_FATAL(get_logger(), "cannot start: %s", e.what());
      startup_failed_timer_ =
          create_wall_timer(std::chrono::milliseconds(500), [] { rclcpp::shutdown(); });
      return;
    }
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    // Offline the TF comes from the bag; a sensor's mounting the bag lacks can be given live by a
    // static publisher (`ros2 run tf2_ros static_transform_publisher`): only /tf_static is heard,
    // the bag's own transforms set after it win.
    if (bag_path_.empty())
      tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);
    else
      tf_static_listener_ = std::make_unique<tf2_ros::TransformListener>(
          *tf_buffer_, /*spin_thread=*/true, /*static_only=*/true);
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("strataslam/odometry",
                                                          rclcpp::QoS(10).reliable());
    path_pub_ =
        create_publisher<nav_msgs::msg::Path>("strataslam/path", rclcpp::QoS(10).reliable());
    state_pub_ = create_publisher<strataslam_msgs::msg::FloorState>("strataslam/floor_state",
                                                                    rclcpp::QoS(10).reliable());
    cloud_pub_ = create_publisher<sm::PointCloud2>("strataslam/floor_cloud",
                                                   rclcpp::QoS(1).transient_local().reliable());
    // What the sensors see right now, in the odometry frame (for viewers): latest only, best
    // effort.
    scan_pub_ =
        create_publisher<sm::PointCloud2>("strataslam/scan", rclcpp::SensorDataQoS().keep_last(1));
    depth_cloud_pub_ = create_publisher<sm::PointCloud2>("strataslam/depth_cloud",
                                                         rclcpp::SensorDataQoS().keep_last(1));
    camera_view_pub_ = create_publisher<strataslam_msgs::msg::CameraView>(
        "strataslam/camera_view", rclcpp::SensorDataQoS().keep_last(1));
    // The same camera view as two plain images, for any image viewer: the keypoints painted by
    // their use, and the depth used (16UC1, millimetres). Reliable, so that a viewer's default
    // subscription matches.
    keypoints_image_pub_ =
        create_publisher<sm::Image>("strataslam/camera/keypoints_image", rclcpp::QoS(1));
    depth_used_pub_ = create_publisher<sm::Image>("strataslam/camera/depth_used", rclcpp::QoS(1));
    // The building for any viewer (latched): the transitions as the map records them, one message
    // each; every floor's path and the transitions as markers; and every floor's cloud as one, with
    // the floor of each point.
    transition_pub_ = create_publisher<strataslam_msgs::msg::Transition>(
        "strataslam/transitions", rclcpp::QoS(100).transient_local().reliable());
    markers_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(
        "strataslam/markers", rclcpp::QoS(1).transient_local().reliable());
    map_cloud_pub_ = create_publisher<sm::PointCloud2>("strataslam/map_cloud",
                                                       rclcpp::QoS(1).transient_local().reliable());
    // The same building with the camera's colours (fusion.colorize_cloud), only while one listens.
    map_cloud_camera_pub_ = create_publisher<sm::PointCloud2>(
        "strataslam/map_cloud_camera", rclcpp::QoS(1).transient_local().reliable());
    // The robot (ball, pole and arrowhead, in map) and the building's paths and transitions lifted
    // above it for a top view (latched): what a viewer needs to show where the robot is, seen from
    // above or not.
    // The level line for a plot (strataslam_msgs/LevelLine) and the IMU the SLAM uses, as it came
    // (also from a bag read offline, which no topic carries): for a viewer, only while one listens.
    level_pub_ = create_publisher<strataslam_msgs::msg::LevelLine>("strataslam/level",
                                                                   rclcpp::QoS(10).reliable());
    imu_pub_ = create_publisher<sm::Imu>("strataslam/imu", rclcpp::SensorDataQoS());
    robot_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(
        "strataslam/robot", rclcpp::QoS(1).transient_local().reliable());
    top_view_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(
        "strataslam/top_view", rclcpp::QoS(1).transient_local().reliable());
    // Where the last map was saved (latched): the live view shows its fused building from there.
    map_saved_pub_ = create_publisher<std_msgs::msg::String>(
        "strataslam/map_saved", rclcpp::QoS(1).transient_local().reliable());

    use_sim_time_ = get_parameter("use_sim_time").as_bool();
    if (bag_path_.empty()) {
      start_ingest();
    } else {
      // With a bag the node's executor is busy reading it to its end: the services are answered
      // between two messages by an executor of their own, in the same thread (audit ARQ-05).
      bag_services_group_ =
          create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive,
                                /*automatically_add_to_executor_with_node=*/false);
      bag_services_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
      bag_services_->add_callback_group(bag_services_group_, get_node_base_interface());
    }
    save_srv_ = create_service<std_srvs::srv::Trigger>(
        "~/save_map",
        [this](const std::shared_ptr<rclcpp::Service<std_srvs::srv::Trigger>> service,
               const std::shared_ptr<rmw_request_id_t> request,
               const std::shared_ptr<std_srvs::srv::Trigger::Request>) {
          // Answered once the map is written, by the thread that writes it (ADR-0202).
          auto res = std::make_shared<std_srvs::srv::Trigger::Response>();
          const auto answer = [this, service, request, res] {
            guard("save_map", [&] { service->send_response(*request, *res); });
          };
          if (!guard("save_map", [&] { on_save_map(res, /*end_of_run=*/false, answer); })) {
            res->success = false;
            res->message = "internal error (see the node log)";
            answer();
          }
        },
        rclcpp::ServicesQoS(), bag_services_group_);
    // The live view's "stop without saving": the node will not save the map when it stops (Ctrl+C,
    // the end of a bag). An explicit ~/save_map still saves.
    discard_srv_ = create_service<std_srvs::srv::Trigger>(
        "~/discard_map",
        [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
               std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
          discard_on_stop_ = true;
          const size_t kfs = slam_ ? slam_->keyframes().size() : 0;
          RCLCPP_WARN(get_logger(),
                      "the map of this run will not be saved when the node stops (%zu keyframes): "
                      "discarded at the user's request",
                      kfs);
          res->success = true;
          res->message = "the map will not be saved when the node stops";
        },
        rclcpp::ServicesQoS(), bag_services_group_);
    mark_srv_ = create_service<strataslam_msgs::srv::MarkFloorChange>(
        "~/mark_floor_change",
        [this](const std::shared_ptr<strataslam_msgs::srv::MarkFloorChange::Request> req,
               std::shared_ptr<strataslam_msgs::srv::MarkFloorChange::Response> res) {
          if (!guard("mark_floor_change", [&] { on_mark_floor_change(*req, *res); })) {
            res->success = false;
            res->message = "internal error (see the node log)";
          }
        },
        rclcpp::ServicesQoS(), bag_services_group_);
    session_srv_ = create_service<std_srvs::srv::Trigger>(
        "~/new_session",
        [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
               std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
          const bool ok = guard("new_session", [&] {
            if (slam_) {
              slam_->new_session();
              res->success = true;
              res->message = "new session";
            } else {
              res->success = false;
              res->message = "the pipeline has not started yet";
            }
          });
          if (!ok) {
            res->success = false;
            res->message = "internal error (see the node log)";
          }
        },
        rclcpp::ServicesQoS(), bag_services_group_);
    cloud_timer_ = create_wall_timer(std::chrono::duration<double>(cloud_period_s_),
                                     [this] { guard("publish_cloud", [&] { publish_cloud(); }); });
    RCLCPP_INFO(get_logger(), "%s started with profile %s", get_fully_qualified_name(),
                profile_path_.c_str());
    if (!bag_path_.empty()) {
      // Offline mode: every message of the bag is processed, in order, one after the other (no
      // subscription queues, so no scan is dropped and the result does not depend on the timing).
      offline_timer_ = create_wall_timer(std::chrono::milliseconds(0), [this] {
        offline_timer_->cancel();
        check_single_instance(false);
        guard("offline bag", [&] { run_bag(); });
        rclcpp::shutdown();
      });
    } else {
      announce_instance();
      // Live: the map as it stands is saved every output.autosave_period_s, so that a crash loses
      // at most that much of the run (audit ROB-08). A bag is saved at its end and can be run
      // again.
      if (cfg_.output.autosave_period_s > 0.0)
        autosave_timer_ =
            create_wall_timer(std::chrono::duration<double>(cfg_.output.autosave_period_s),
                              [this] { guard("autosave", [&] { autosave(); }); });
    }
  }

  /// Ctrl+C online: the map of the run is saved as with a bag (`bag:=` saved it, a live run lost it
  /// silently; audit AUD-092), unless nothing new was mapped since the last ~/save_map.
  ~StrataslamNode() override {
    stop_ingest();
    if (autosave_timer_) autosave_timer_->cancel();
    saves_.wait();  // not for the grids of a save before: after the run's own
    if (bag_path_.empty() && slam_ && cfg_.output.localization_only) say_localization();
    if (!bag_path_.empty() || !slam_ || cfg_.output.localization_only) return;
    const size_t kfs = slam_->keyframes().size();
    if (kfs == 0 || kfs == keyframes_at_last_save_) return;
    if (discard_on_stop_) {
      RCLCPP_WARN(get_logger(), "stopping: %zu keyframe(s) not saved, the map was discarded",
                  kfs - keyframes_at_last_save_);
      if (!autosave_dir_.empty())
        RCLCPP_WARN(get_logger(), "the map autosaved during the run stays in %s",
                    autosave_dir_.c_str());
      return;
    }
    RCLCPP_WARN(get_logger(), "stopping with %zu keyframe(s) not saved: saving the map",
                kfs - keyframes_at_last_save_);
    try {
      auto res = std::make_shared<std_srvs::srv::Trigger::Response>();
      on_save_map(res, /*end_of_run=*/true);
    } catch (const std::exception& e) {
      RCLCPP_ERROR(get_logger(), "could not save the map: %s", e.what());
    }
  }

 private:
  /// Runs the body of a ROS callback. An exception from the core or from a malformed message is
  /// logged (throttled) and the message dropped: nothing unwinds into the executor and stops the
  /// node.
  template <class F>
  bool guard(const char* where, F&& body) {
    try {
      body();
      return true;
    } catch (const std::exception& e) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000, "%s: %s (message dropped)", where,
                            e.what());
    } catch (...) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000,
                            "%s: unknown exception (message dropped)", where);
    }
    return false;
  }

  /// With use_sim_time the node's clock is the /clock of a bag played with `ros2 bag play --clock`.
  /// Played without it, the clock stays at 0 and everything the node publishes is stamped 0: said
  /// once, after 5 s of sensor messages (called on their arrival only: a node started before its
  /// bag waits without a word).
  void check_sim_clock() {
    if (!use_sim_time_ || sim_clock_checked_.load()) return;
    if (get_clock()->now().nanoseconds() != 0) {
      sim_clock_checked_ = true;
      return;
    }
    const int64_t t = std::chrono::steady_clock::now().time_since_epoch().count();
    int64_t first = 0;
    if (first_message_.compare_exchange_strong(first, t)) return;
    if (std::chrono::steady_clock::duration(t - first) < std::chrono::seconds(5)) return;
    if (!sim_clock_checked_.exchange(true))
      RCLCPP_WARN(get_logger(),
                  "use_sim_time is true but no /clock has come in 5 s of messages: play the bag "
                  "with `ros2 bag play --clock` (everything published is stamped 0 until then)");
  }

  std::string duplicate_hint() const {
    const char* domain = std::getenv("ROS_DOMAIN_ID");
    return std::string("another ") + get_fully_qualified_name() + " is running in ROS_DOMAIN_ID " +
           (domain ? domain : "0") +
           ": start this one with namespace:=<name> (or another ROS_DOMAIN_ID)";
  }

  /// Online, a second node with the same name would share the topics and answer the same service
  /// calls (a save_map would write two maps). Every node announces when it started on ~/instance
  /// (transient local); a node that hears of an older one with its name refuses to run, whenever
  /// that happens. The older one never stops because of a newcomer.
  void announce_instance() {
    // The wall clock, not now(): with use_sim_time the node's clock reads 0 until a bag's /clock
    // arrives, and an instance on simulated time would look older than one started before it.
    instance_.started = rclcpp::Clock(RCL_SYSTEM_TIME).now();
    instance_.id = std::random_device{}() * 4294967296ULL + std::random_device{}();
    const auto qos = rclcpp::QoS(10).reliable().transient_local();
    instance_pub_ = create_publisher<strataslam_msgs::msg::Instance>("~/instance", qos);
    instance_sub_ = create_subscription<strataslam_msgs::msg::Instance>(
        "~/instance", qos, [this](strataslam_msgs::msg::Instance::ConstSharedPtr m) {
          if (m->id == instance_.id || refused_) return;
          const auto older = [](const strataslam_msgs::msg::Instance& a,
                                const strataslam_msgs::msg::Instance& b) {
            if (a.started.sec != b.started.sec) return a.started.sec < b.started.sec;
            if (a.started.nanosec != b.started.nanosec)
              return a.started.nanosec < b.started.nanosec;
            return a.id < b.id;
          };
          if (!older(*m, instance_)) return;
          refused_ = true;
          RCLCPP_FATAL(get_logger(), "%s", duplicate_hint().c_str());
          rclcpp::shutdown();
        });
    instance_pub_->publish(instance_);
  }

  /// Offline (a bag) nothing is called and the map is saved by the node itself: another instance
  /// with the same name only shares the topics, which is worth a warning, not a refusal.
  void check_single_instance(bool /*fatal*/) {
    const std::string me = get_fully_qualified_name();
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(1500);
    do {
      size_t same = 0;
      for (const auto& n : get_node_names()) same += n == me;
      if (same > 1) {
        RCLCPP_WARN(get_logger(), "%s; both publish on the same topics", duplicate_hint().c_str());
        return;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
    } while (std::chrono::steady_clock::now() < deadline);
  }

  // ---------------- profile and pipeline ----------------

  void load_profile() {
    if (profile_path_.empty()) throw std::runtime_error("parameter 'profile' is required");
    const auto r = strataslam::load_profile_file(profile_path_);
    for (const auto& w : r.warnings)
      RCLCPP_WARN(get_logger(), "config warning: %s: %s", w.path.c_str(), w.message.c_str());
    if (!r.ok()) {
      for (const auto& e : r.errors) RCLCPP_ERROR(get_logger(), "%s", e.format().c_str());
      throw std::runtime_error("invalid profile " + profile_path_ + " (" +
                               std::to_string(r.errors.size()) + " error(s))");
    }
    cfg_ = *r.config;
    std::ifstream in(profile_path_);
    profile_text_.assign(std::istreambuf_iterator<char>(in), {});
    // The launch's `vocabulary:=` overrides the profile's `fusion.vocabulary`.
    const bool from_launch = !vocabulary_path_.empty();
    std::string vocabulary = from_launch ? vocabulary_path_ : cfg_.fusion.vocabulary;
    if (vocabulary == "default") {  // the one shipped with the package (ADR-0054)
      vocabulary = (ament_index_cpp::get_package_share_path("strataslam_ros") / "vocabularies" /
                    "tum_rgbd.bin")
                       .string();
    }
    vocabulary = expand_home(vocabulary);
    if (!vocabulary.empty()) {
      auto v = strataslam::BowVocabulary::load(vocabulary);
      if (!v) throw std::runtime_error(v.error().message);
      tuning_.vocabulary = std::make_shared<const strataslam::BowVocabulary>(std::move(v.value()));
      RCLCPP_INFO(get_logger(), "visual vocabulary: %s (%zu words, from the %s)",
                  vocabulary.c_str(), tuning_.vocabulary->words(),
                  from_launch ? "launch" : "profile");
    } else if (cfg_.sensors.camera.enabled) {
      RCLCPP_WARN(get_logger(),
                  "no vocabulary: visual loop closure is disabled (train one with `strataslam "
                  "vocab train`, then "
                  "set fusion.vocabulary in the profile or pass vocabulary:=)");
    }
    if (cfg_.sensors.camera.features == strataslam::FeatureType::Xfeat) {
      RCLCPP_WARN(get_logger(), "XFeat is not built in this version; using ORB");
    }
    // A saved map to continue (ADR-0146): read now, so that a map that cannot be read stops the
    // node at its start; loaded into the pipeline when it starts.
    if (!cfg_.output.load_map.empty()) {
      const std::string dir = expand_home(cfg_.output.load_map);
      auto m = strataslam::read_map(dir);
      if (!m) throw std::runtime_error("output.load_map: " + m.error().message);
      map_to_load_ = std::make_unique<strataslam::MapData>(std::move(m.value()));
      RCLCPP_INFO(get_logger(), "map to continue: %s (%zu floor(s))", dir.c_str(),
                  map_to_load_->floors.size());
    }
    orb_ = strataslam::make_orb_extractor(cfg_.sensors.camera.max_features);
    const auto& l = cfg_.sensors.lidar;
    if (l.enabled && l.type == strataslam::LidarType::ThreeD && !l.extra_topics.empty())
      start_merger();
    start_rig();
  }

  bool lookup(const std::string& frame, gtsam::Pose3* out) {
    const std::string base = cfg_.robot.base_frame;
    if (frame.empty() || frame == base) {
      *out = gtsam::Pose3();
      return true;
    }
    try {
      // Offline, a mounting not in the bag waits once for a static publisher (up to 3 s, while the
      // bag waits): taken from whichever message came first, the run would depend on the timing.
      // The wall clock, not the buffer's timeout: with use_sim_time the node's clock may read 0.
      if (!bag_path_.empty() && tf_waited_.insert(frame).second) {
        const auto until = std::chrono::steady_clock::now() + std::chrono::seconds(3);
        while (rclcpp::ok() && !tf_buffer_->canTransform(base, frame, tf2::TimePointZero) &&
               std::chrono::steady_clock::now() < until)
          std::this_thread::sleep_for(std::chrono::milliseconds(10));
      }
      const auto t = tf_buffer_->lookupTransform(base, frame, tf2::TimePointZero);
      *out = to_pose(t.transform);
      return true;
    } catch (const tf2::TransformException& e) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "waiting for TF %s -> %s: %s",
                           base.c_str(), frame.c_str(), e.what());
      return false;
    }
  }

  /// The pipeline needs the sensor extrinsics at construction: it starts with the first sensor data
  /// for which every enabled sensor's transform is available.
  bool ensure_system(const std::string& camera_frame, const std::string& lidar_frame,
                     const std::string& imu_frame) {
    if (slam_) return true;
    if (startup_failed_timer_) return false;  // the map to continue was refused: stopping
    if (cfg_.sensors.camera.enabled && camera_frame.empty()) return false;
    if (cfg_.sensors.lidar.enabled && lidar_frame.empty()) return false;
    // An enabled IMU is waited for: its frame comes with its first message, and the extrinsics are
    // fixed when the pipeline starts. Started before it, the pipeline took the IMU as mounted like
    // the base, in silence, and kept that (audit FUS-04).
    if (cfg_.sensors.imu.enabled && !imu_seen_) {
      RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 5000,
          "waiting for the IMU on %s (sensors.imu.enabled): the pipeline starts with "
          "its first message; disable it in the profile to run without it",
          cfg_.sensors.imu.topic.c_str());
      return false;
    }
    if (cfg_.sensors.imu.enabled && imu_frame.empty())
      RCLCPP_WARN(get_logger(),
                  "the IMU's messages carry no frame_id: it is taken as mounted like %s. If it is "
                  "not, set the driver's frame_id and publish its TF",
                  cfg_.robot.base_frame.c_str());
    strataslam::Extrinsics ext;
    if (cfg_.sensors.camera.enabled && !lookup(camera_frame, &ext.T_base_camera)) return false;
    if (cfg_.sensors.lidar.enabled && !lookup(lidar_frame, &ext.T_base_lidar)) return false;
    if (cfg_.sensors.imu.enabled && !lookup(imu_frame, &ext.T_base_imu)) return false;
    // Each is placed when its first image comes (on_extra_image).
    if (rig_) ext.T_base_extra_cameras.resize(cfg_.sensors.camera.extra_cameras.size());
    camera_frame_ = camera_frame;
    lidar_frame_ = lidar_frame;
    imu_frame_ = imu_frame;
    ext_ = ext;
    slam_ = std::make_unique<strataslam::SlamSystem>(cfg_, ext, tuning_,
                                                     std::make_shared<RclcppLogger>(get_logger()));
    if (map_to_load_) {
      const auto loaded = slam_->load_map(
          *map_to_load_,
          cfg_.output.start_floor >= 0 ? std::optional<strataslam::FloorId>(cfg_.output.start_floor)
                                       : std::nullopt,
          cfg_.output.localization_only);
      map_to_load_.reset();  // the pipeline holds it now
      if (!loaded) {
        RCLCPP_FATAL(get_logger(), "output.load_map: %s", loaded.error().message.c_str());
        slam_.reset();
        startup_failed_timer_ =
            create_wall_timer(std::chrono::milliseconds(500), [] { rclcpp::shutdown(); });
        return false;
      }
      // `map` is the loaded map's floor 0 whichever floor the run starts on, and nothing is
      // published in it before the run is placed on the map (ADR-0192).
      placement_.set_loaded(slam_->loaded_placement());
      map_loaded_ = true;
      loaded_keyframes_ = slam_->keyframes().size();
      if (cfg_.output.localization_only)
        RCLCPP_INFO(get_logger(),
                    "localization only: the map is frozen and nothing will be saved; the robot is "
                    "published in %s once a relocalization places it (floor_state.localized)",
                    cfg_.robot.map_frame.c_str());
    }
    for (const auto& m : imu_backlog_)
      slam_->add_imu(m);  // data that arrived while the TF tree filled in
    if (last_baro_reference_)
      slam_->add_baro_reference(*last_baro_reference_);  // before the rover's first sample
    for (const auto& m : baro_backlog_) slam_->add_baro(m);
    imu_backlog_.clear();
    baro_backlog_.clear();
    // Which sensor tracks the motion and which closes loops, with `auto` resolved: the profile may
    // not say.
    const auto modes = strataslam::resolve_modes(cfg_);
    const auto odom = modes.odometry == strataslam::OdometrySource::Camera  ? "camera"
                      : modes.odometry == strataslam::OdometrySource::Lidar ? "lidar"
                                                                            : "external";
    const auto loops = modes.loop_closure == strataslam::LoopSource::Camera  ? "camera"
                       : modes.loop_closure == strataslam::LoopSource::Lidar ? "lidar"
                                                                             : "camera and lidar";
    RCLCPP_INFO(
        get_logger(), "pipeline started: odometry from the %s%s%s, loop closures from the %s%s",
        odom, cfg_.fusion.odometry_from == strataslam::OdometryFrom::Auto ? " (auto)" : "",
        modes.odometry_prior ? " with the wheel odometry as its prior" : "", loops,
        cfg_.fusion.loop_closure_from == strataslam::LoopClosureFrom::Auto ? " (auto)" : "");
    visual_loops_off_ = modes.loop_closure != strataslam::LoopSource::Lidar && !tuning_.vocabulary;
    return true;
  }

  // ---------------- subscriptions ----------------

  // ---------------- live input (audit ROB-02, ROB-14, FUS-09; ADR-0123) ----------------
  //
  // The subscriptions run in a thread of their own that only takes each message and queues it; the
  // node's executor processes the queue in the order the messages came, with the services and the
  // timers, so the SLAM's state stays in one thread. A keyframe, a loop closure or a save that
  // takes a second no longer makes DDS drop the IMU samples and scans that came meanwhile (its
  // queues held 5). What is still lost is counted and said: by the node, the oldest scans or frames
  // when the processing falls more than a queue behind; before the node, a gap in a sensor's stamps
  // several periods long (the transport, the driver).

  enum class Input : size_t {
    Lidar,
    LidarExtra,
    Camera,
    CameraExtra,
    Imu,
    ImuBackup,
    Barometer,
    BarometerReference,
    ExternalOdometry,
    ExternalOdometryTf,
    Gnss,
    Count
  };
  static constexpr size_t kInputs = static_cast<size_t>(Input::Count);
  /// Each input's counts, one after the other; the extra LiDARs and cameras after the first of each
  /// at the end, in turns: each has its own rate, its own silence and its own place among the
  /// frames thinned.
  static size_t channel(Input k, size_t i = 0) {
    if (i == 0) return static_cast<size_t>(k);
    return kInputs + 2 * (i - 1) + (k == Input::CameraExtra ? 1 : 0);
  }
  static Input input_of(size_t c) {
    if (c < kInputs) return static_cast<Input>(c);
    return (c - kInputs) % 2 == 0 ? Input::LidarExtra : Input::CameraExtra;
  }
  std::string input_name(size_t c) const {
    static const char* const names[kInputs] = {"lidar",
                                               "extra lidar",
                                               "camera",
                                               "extra camera",
                                               "imu",
                                               "imu backup",
                                               "barometer",
                                               "barometer reference",
                                               "external odometry",
                                               "external odometry (tf)",
                                               "gnss"};
    const std::string name = names[channel(input_of(c))];
    const std::optional<size_t> extra = extra_of(c);
    if (!extra) return name;
    return name + " " +
           (input_of(c) == Input::LidarExtra
                ? cfg_.sensors.lidar.extra_topics[*extra]
                : cfg_.sensors.camera.extra_cameras[*extra].depth_topic);
  }
  /// Which of `lidar.extra_topics` or `camera.extra_cameras` a channel is, if any.
  static std::optional<size_t> extra_of(size_t c) {
    const Input k = input_of(c);
    if (k != Input::LidarExtra && k != Input::CameraExtra) return std::nullopt;
    return c < kInputs ? 0 : (c - kInputs) / 2 + 1;
  }
  /// The most of one input waiting to be processed, for the memory: the oldest is dropped beyond
  /// it. Scans and frames weigh megabytes; the rest, a few hundred bytes. The frames are thinned
  /// long before, by the time they have waited (LoadPolicy, ADR-0199).
  static size_t max_queued(Input k) {
    return k == Input::Lidar || k == Input::LidarExtra     ? 100
           : k == Input::Camera || k == Input::CameraExtra ? 60
                                                           : 100000;
  }
  struct InputStats {
    uint64_t received = 0;  ///< messages that reached the node
    uint64_t dropped = 0;   ///< by the node: the processing was too far behind
    uint64_t missed = 0;    ///< before the node: gaps in the stamps, in periods
    size_t queued = 0;
    Timestamp last_stamp = 0;
    double period_s = 0.0;  ///< the sensor's period, followed from its stamps
    uint64_t reported_dropped = 0, reported_missed = 0, received_at_report = 0;
    size_t reported_refused = 0;  ///< by the core
    std::string topic;            ///< empty: not an input of this profile
    std::chrono::steady_clock::time_point last_arrival = std::chrono::steady_clock::now();
    double arrival_period_s = 0.0;  ///< between arrivals, by the wall clock (a bag may play slower)
    bool silent = false;            ///< it stopped, and it was said
    bool problem = false;           ///< it is not used (another clock), and it was said
  };
  /// An input is silent after this long without a message, or five of its periods if longer.
  static constexpr double kSilentAfterS = 2.0;

  void start_ingest() {
    ingest_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive,
                                          /*automatically_add_to_executor_with_node=*/false);
    // The small, frequent sensors (IMU, barometer, wheel odometry) in a group and a thread of their
    // own: in the ingest thread they waited behind the deserialization of every cloud and image,
    // and with the process short of CPU 10-23 % of the IMU never reached the node, an elevator ride
    // went unseen or was measured +5.4 m for +3.7 (re-audit C13, V2-01).
    small_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive,
                                         /*automatically_add_to_executor_with_node=*/false);
    create_subscriptions();
    diagnostics_pub_ =
        create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/diagnostics", rclcpp::QoS(10));
    drain_timer_ = create_wall_timer(std::chrono::milliseconds(2), [this] { drain_ingest(); });
    diagnostics_timer_ = create_wall_timer(std::chrono::seconds(1), [this] {
      guard("diagnostics", [&] { publish_diagnostics(); });
      warn_moved_mountings();
      guard("reliability", [&] { match_reliability(); });
    });
    ingest_executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    ingest_executor_->add_callback_group(ingest_group_, get_node_base_interface());
    ingest_thread_ = std::thread([this] { ingest_executor_->spin(); });
    small_executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    small_executor_->add_callback_group(small_group_, get_node_base_interface());
    small_thread_ = std::thread([this] { small_executor_->spin(); });
  }

  /// When the node stops: no more input; what was received and not processed yet is said.
  void stop_ingest() {
    if (!ingest_executor_) return;
    ingest_executor_->cancel();
    if (small_executor_) small_executor_->cancel();
    if (ingest_thread_.joinable()) ingest_thread_.join();
    if (small_thread_.joinable()) small_thread_.join();
    if (drain_timer_) drain_timer_->cancel();
    std::lock_guard<std::mutex> lock(ingest_mutex_);
    if (!ingest_queue_.empty())
      RCLCPP_WARN(get_logger(), "stopping: %zu message(s) received were not processed yet",
                  ingest_queue_.size());
    ingest_queue_.clear();
  }

  /// In the ingest thread: counts the message, follows its sensor's period, queues its processing.
  void ingest(Input k, Timestamp stamp, std::function<void()> process, size_t extra = 0) {
    std::lock_guard<std::mutex> lock(ingest_mutex_);
    const size_t c = channel(k, extra);
    InputStats& s = ingest_stats_[c];
    const auto arrival = std::chrono::steady_clock::now();
    // A silence is no period, but for a sensor whose first step is that long: a slow one.
    if (s.received > 0 && (!s.silent || s.arrival_period_s == 0.0)) {
      const double gap = std::chrono::duration<double>(arrival - s.last_arrival).count();
      s.arrival_period_s =
          s.arrival_period_s > 0.0 ? s.arrival_period_s + 0.05 * (gap - s.arrival_period_s) : gap;
    }
    s.last_arrival = arrival;
    ++s.received;
    if (stamp > 0 && s.last_stamp > 0 && stamp > s.last_stamp) {
      const double dt = 1e-9 * static_cast<double>(stamp - s.last_stamp);
      if (s.period_s > 0.0 && dt > 2.5 * s.period_s) {
        s.missed += static_cast<uint64_t>(std::llround(dt / s.period_s)) - 1;
        s.period_s += 0.01 * (dt - s.period_s);  // a sensor that slowed down is followed
      } else {
        s.period_s = s.period_s > 0.0 ? s.period_s + 0.05 * (dt - s.period_s) : dt;
      }
    }
    if (stamp > 0 && (stamp > s.last_stamp || s.last_stamp - stamp > 10'000'000'000))
      s.last_stamp = stamp;  // a jump back of more than 10 s: the source started again
    std::optional<size_t> place;
    if (is_frame(k)) {
      place = thin_frames(c, arrival);
      frame_arrivals_.emplace_back(stamp, arrival);
      if (frame_arrivals_.size() > 300) frame_arrivals_.pop_front();
    }
    if (s.queued >= max_queued(k)) {
      const auto oldest = std::find_if(ingest_queue_.begin(), ingest_queue_.end(),
                                       [c](const auto& e) { return e.channel == c; });
      if (oldest != ingest_queue_.end()) {
        ingest_queue_.erase(oldest);
        --s.queued;
        ++s.dropped;
      }
    }
    Waiting w{c, arrival, std::move(process)};
    if (place && *place <= ingest_queue_.size())
      ingest_queue_.insert(ingest_queue_.begin() + static_cast<std::ptrdiff_t>(*place),
                           std::move(w));
    else
      ingest_queue_.push_back(std::move(w));
    ++s.queued;
  }

  static bool is_frame(Input k) {
    return k == Input::Lidar || k == Input::LidarExtra || k == Input::Camera ||
           k == Input::CameraExtra;
  }

  /// A frame of `c` came: with the processing behind for too long, those of its sensor that wait
  /// are thinned, down to the newest (ADR-0199). Where the new one goes, if not at the end: an
  /// extra LiDAR's or camera's, in the place of the last one gone. Behind the primary's next sweep
  /// it would be gone in its turn before that sweep was done, and the scans had the primary's
  /// points alone (audit NODO-14). Under ingest_mutex_.
  std::optional<size_t> thin_frames(size_t c, std::chrono::steady_clock::time_point arrival) {
    const auto seconds = [](std::chrono::steady_clock::duration d) {
      return std::chrono::duration<double>(d).count();
    };
    const auto oldest =
        std::find_if(ingest_queue_.begin(), ingest_queue_.end(),
                     [](const Waiting& e) { return is_frame(input_of(e.channel)); });
    const double wait = oldest == ingest_queue_.end() ? 0.0 : seconds(arrival - oldest->arrival);
    if (!load_.frame(seconds(arrival.time_since_epoch()), wait)) return std::nullopt;
    InputStats& s = ingest_stats_[c];
    const auto [gone, place] = strataslam_ros::LoadPolicy::thin(
        ingest_queue_, [c](const Waiting& e) { return e.channel == c; });
    load_.dropped(gone);
    s.dropped += gone;
    s.queued -= gone;
    if (gone == 0 || !extra_of(c)) return std::nullopt;
    return place;
  }

  /// In the executor: processes what came, in its order, for at most 50 ms at a time (the services
  /// and the timers get their turn; the timer comes back at once if more is waiting).
  void drain_ingest() {
    const auto until = std::chrono::steady_clock::now() + std::chrono::milliseconds(50);
    while (std::chrono::steady_clock::now() < until) {
      std::function<void()> process;
      bool overloaded = false;
      {
        std::lock_guard<std::mutex> lock(ingest_mutex_);
        if (ingest_queue_.empty()) return;
        --ingest_stats_[ingest_queue_.front().channel].queued;
        process = std::move(ingest_queue_.front().process);
        ingest_queue_.pop_front();
        overloaded = load_.overloaded();
      }
      if (overloaded != shedding_) {
        shedding_ = overloaded;
        if (overloaded)
          RCLCPP_WARN(get_logger(),
                      "overloaded: the scans or images come faster than they are processed; the "
                      "older ones waiting are dropped and no loops are searched until it keeps up");
        else
          RCLCPP_INFO(get_logger(), "the processing keeps up again: loops are searched");
      }
      if (slam_) slam_->set_load_shedding(shedding_);
      process();
    }
  }

  /// A frame's pose goes out: how long after the frame came (ADR-0199). By the message's stamp when
  /// one was processed for it; a merged sweep's (several LiDARs), by the nearest.
  void note_pose_delay(Timestamp stamp) {
    if (!ingest_executor_) return;
    const Timestamp of = merger_ || processing_frame_ == 0 ? stamp : processing_frame_;
    std::lock_guard<std::mutex> lock(ingest_mutex_);
    const auto nearest = std::min_element(frame_arrivals_.begin(), frame_arrivals_.end(),
                                          [&](const auto& a, const auto& b) {
                                            return std::abs(a.first - of) < std::abs(b.first - of);
                                          });
    if (nearest == frame_arrivals_.end()) return;
    const double s =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - nearest->second).count();
    pose_delay_.max_s = std::max(pose_delay_.max_s, s);
    pose_delay_.total_s += s;
    ++pose_delay_.count;
  }

  /// What the core refused of an input so far (InputRejections). Points that were not finite, taken
  /// out of their scans, are not refusals: many drivers send them in every scan.
  static size_t refused_by_core(Input k, const strataslam::InputRejections& r) {
    switch (k) {
      case Input::Lidar:
        return r.lidar_stamp;
      case Input::Camera:
        return r.rgbd_invalid + r.rgbd_stamp;
      case Input::Imu:
        return r.imu_invalid + r.imu_stamp + r.imu_frozen + r.imu_saturated;
      case Input::Barometer:
        return r.baro_invalid + r.baro_stamp + r.baro_jump;
      case Input::ExternalOdometry:
      case Input::ExternalOdometryTf:
        return r.odom_invalid + r.odom_stamp + r.odom_jump;
      case Input::Gnss:
        return r.gnss_invalid;
      default:
        return 0;
    }
  }

  /// The reasons of those refusals, as key and count (those that happened).
  static std::vector<std::pair<const char*, size_t>> refusal_reasons(
      Input k, const strataslam::InputRejections& r) {
    std::vector<std::pair<const char*, size_t>> all;
    switch (k) {
      case Input::Lidar:
        all = {{"refused: stamp not after the last", r.lidar_stamp},
               {"points not finite, left out", r.lidar_points}};
        break;
      case Input::Camera:
        all = {{"refused: invalid", r.rgbd_invalid},
               {"refused: stamp not after the last", r.rgbd_stamp}};
        break;
      case Input::Imu:
        all = {{"refused: invalid", r.imu_invalid},
               {"refused: stamp not after the last", r.imu_stamp},
               {"refused: frozen", r.imu_frozen},
               {"refused: saturated", r.imu_saturated}};
        break;
      case Input::Barometer:
        all = {{"refused: invalid", r.baro_invalid},
               {"refused: stamp not after the last", r.baro_stamp},
               {"refused: jump", r.baro_jump}};
        break;
      case Input::ExternalOdometry:
      case Input::ExternalOdometryTf:
        all = {{"refused: invalid", r.odom_invalid},
               {"refused: stamp not after the last", r.odom_stamp},
               {"refused: jump", r.odom_jump}};
        break;
      case Input::Gnss:
        all = {{"refused: invalid", r.gnss_invalid}};
        break;
      default:
        break;
    }
    all.erase(std::remove_if(all.begin(), all.end(), [](const auto& e) { return e.second == 0; }),
              all.end());
    return all;
  }

  static void add_value(diagnostic_msgs::msg::DiagnosticStatus& st, const std::string& key,
                        const std::string& value) {
    diagnostic_msgs::msg::KeyValue v;
    v.key = key;
    v.value = value;
    st.values.push_back(v);
  }

  /// /diagnostics, once a second: every input's state and counts, and the SLAM's own (ADR-0197); a
  /// warning in the log when messages were lost since the last one, or an input stopped.
  void publish_diagnostics() {
    diagnostic_msgs::msg::DiagnosticArray a;
    a.header.stamp = now();
    a.status.push_back(slam_status());
    const strataslam::InputRejections refusals =
        slam_ ? slam_->input_rejections() : strataslam::InputRejections();
    std::lock_guard<std::mutex> lock(ingest_mutex_);
    for (size_t c = 0; c < ingest_stats_.size(); ++c)
      if (ingest_stats_[c].received > 0 || !ingest_stats_[c].topic.empty())
        a.status.push_back(input_status(c, refusals));
    diagnostics_pub_->publish(a);
  }

  /// What a sensor's messages do not show, coming as they should: the IMU not read because its
  /// samples are no good (the backup leads), and a backup or an extra LiDAR on another clock, which
  /// is not used (ADR-0212). Empty: nothing.
  std::string second_sensor_problem(size_t c) const {
    const Input k = input_of(c);
    if (k == Input::Imu && imu_failover_ && imu_failover_->on_backup())
      return imu_failover_->reason() + ": the samples of " + cfg_.sensors.imu.backup_topic +
             " are taken instead";
    double apart = 0.0;
    if (k == Input::ImuBackup && imu_failover_) apart = imu_failover_->clocks_apart_s().value_or(0);
    if (const auto extra = extra_of(c);
        extra && k == Input::LidarExtra && merger_ && *extra < extra_logs_.size())
      apart = 1e-9 * static_cast<double>(merger_->clock_apart(*extra).value_or(0));
    if (apart == 0.0) return {};
    return strataslam::strprintf(
        "not used: its stamps are %.2f s %s those of %s (one clock for both is needed)",
        std::abs(apart), apart > 0.0 ? "ahead of" : "behind",
        (k == Input::ImuBackup ? cfg_.sensors.imu.topic : cfg_.sensors.lidar.topic).c_str());
  }

  /// One input's status, and what changed said in the log. Under ingest_mutex_.
  diagnostic_msgs::msg::DiagnosticStatus input_status(size_t c,
                                                      const strataslam::InputRejections& r) {
    using Status = diagnostic_msgs::msg::DiagnosticStatus;
    InputStats& s = ingest_stats_[c];
    const Input k = input_of(c);
    const std::string named = input_name(c);
    const char* name = named.c_str();
    const uint64_t dropped = s.dropped - s.reported_dropped, missed = s.missed - s.reported_missed;
    const uint64_t received = s.received - s.received_at_report;
    const size_t refused_total = refused_by_core(k, r);
    // Fewer than before: the pipeline started again.
    const size_t refused =
        refused_total - (refused_total >= s.reported_refused ? s.reported_refused : 0);
    const double quiet_s =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - s.last_arrival).count();
    const bool silent = quiet_s > std::max(kSilentAfterS, 5.0 * s.arrival_period_s);
    Status st;
    st.name = std::string(get_name()) + ": " + name;
    st.hardware_id = get_fully_qualified_name();
    st.level = Status::OK;
    st.message = "OK";
    if (silent) {
      st.level = Status::ERROR;
      st.message = s.received == 0 ? "nothing received on " + s.topic
                                   : strataslam::strprintf("silent for %.1f s", quiet_s);
    } else if (refused > 0) {
      st.level = Status::WARN;
      st.message = "samples refused by the SLAM in the last second";
    } else if (const std::string wrong = second_sensor_problem(c); !wrong.empty()) {
      st.level = Status::WARN;
      st.message = wrong;
    } else if (dropped + missed > 0) {
      st.level = Status::WARN;
      st.message = "messages lost in the last second";
    }
    add_value(st, "received", std::to_string(s.received));
    add_value(st, "dropped by the node (processing behind)", std::to_string(s.dropped));
    add_value(st, "missed before the node (gaps in the stamps)", std::to_string(s.missed));
    add_value(st, "waiting to be processed", std::to_string(s.queued));
    add_value(st, "rate (Hz)", strataslam::strprintf("%.1f", static_cast<double>(received)));
    add_value(st, "refused by the SLAM", std::to_string(refused_total));
    for (const auto& [reason, count] : refusal_reasons(k, r))
      add_value(st, reason, std::to_string(count));
    if (silent && !s.silent)
      RCLCPP_WARN(get_logger(), "%s: %s (%s)", name, st.message.c_str(), s.topic.c_str());
    else if (!silent && s.silent)
      RCLCPP_INFO(get_logger(), "%s: messages come again", name);
    s.silent = silent;
    // Said once each time: the backup taking over and the extras leading have their own messages.
    const std::string wrong = k == Input::Imu ? std::string() : second_sensor_problem(c);
    if (!wrong.empty() && !s.problem)
      RCLCPP_WARN(get_logger(), "%s: %s", name, wrong.c_str());
    else if (wrong.empty() && s.problem)
      RCLCPP_INFO(get_logger(), "%s: used again, its stamps are on the clock of the others", name);
    s.problem = !wrong.empty();
    if (dropped > 0)
      RCLCPP_WARN(get_logger(),
                  "%s: %lu message(s) dropped by the node in the last second, the processing was "
                  "%zu behind (%lu since the start)",
                  name, static_cast<unsigned long>(dropped), s.queued,
                  static_cast<unsigned long>(s.dropped));
    if (missed > 0)
      RCLCPP_WARN(get_logger(),
                  "%s: %lu message(s) never reached the node in the last second (gaps in the "
                  "stamps; %lu since the start): the driver or the transport lost them, or this "
                  "process was too short of CPU to read them in time (its own share of a core: "
                  "see the node's CPU use); with a best-effort subscription, large messages can "
                  "be lost on the way",
                  name, static_cast<unsigned long>(missed), static_cast<unsigned long>(s.missed));
    s.reported_dropped = s.dropped;
    s.reported_missed = s.missed;
    s.received_at_report = s.received;
    s.reported_refused = refused_total;
    return st;
  }

  /// The SLAM's own status: the tracking over the last second, the floor and how sure the map is
  /// of it, what was refused, and the odometry's sigmas.
  diagnostic_msgs::msg::DiagnosticStatus slam_status() {
    using Status = diagnostic_msgs::msg::DiagnosticStatus;
    using strataslam::TrackingState;
    Status st;
    st.name = std::string(get_name()) + ": slam";
    st.hardware_id = get_fully_qualified_name();
    if (!slam_) {
      st.level = Status::WARN;
      st.message = "waiting for the sensors' first messages and transforms";
      return st;
    }
    const auto q = slam_->tracking_quality();
    const auto floor = slam_->floor_status();
    const auto& refused = slam_->input_rejections();
    const size_t kf_refused =
        refused.keyframes - (refused.keyframes >= reported_kf_refused_ ? reported_kf_refused_ : 0);
    reported_kf_refused_ = refused.keyframes;
    const auto [good, degraded, lost] = std::exchange(frames_, {});
    const size_t frames = good + degraded + lost;
    const auto now_t = std::chrono::steady_clock::now();
    if (frames > 0 || last_tracked_ == std::chrono::steady_clock::time_point{})
      last_tracked_ = now_t;
    const double idle_s = std::chrono::duration<double>(now_t - last_tracked_).count();
    std::string warnings;
    const auto warn = [&](const char* text) {
      warnings += (warnings.empty() ? "" : "; ") + std::string(text);
    };
    if (idle_s >= kSilentAfterS)
      warn(strataslam::strprintf("no scan or image tracked for %.0f s", idle_s).c_str());
    if (frames > 0 && 2 * degraded > frames)
      warn("tracking degraded: the scans or images hold the motion poorly");
    if (floor.pending)
      warn("on no known floor since a tracking loss: waiting to be relocalized");
    else if (!floor.localized)
      warn("not localized on the map");
    if (!floor.height_known) warn("the floor's height was not measured");
    if (!floor.placed) warn("the floor is not placed against the others");
    if (kf_refused > 0) warn("keyframes refused by the graph");
    if (shedding_) warn("overloaded: frames dropped and no loops searched");
    if (q.state == TrackingState::Lost) {
      st.level = Status::ERROR;
      st.message = "tracking lost" + (warnings.empty() ? "" : "; " + warnings);
    } else {
      st.level = warnings.empty() ? Status::OK : Status::WARN;
      st.message = warnings.empty() ? "OK" : warnings;
    }
    const auto yes = [](bool b) { return std::string(b ? "yes" : "no"); };
    add_value(st, "tracking",
              q.state == TrackingState::Good       ? "good"
              : q.state == TrackingState::Degraded ? "degraded"
                                                   : "lost");
    add_value(st, "frames in the last second (good, degraded, lost)",
              strataslam::strprintf("%zu, %zu, %zu", good, degraded, lost));
    add_value(st, "inliers", std::to_string(q.inliers));
    const auto P = slam_->odometry_covariance();
    add_value(st, "odometry sigma x, y, z (m)",
              strataslam::strprintf("%.3f, %.3f, %.3f", std::sqrt(P(0, 0)), std::sqrt(P(1, 1)),
                                    std::sqrt(P(2, 2))));
    add_value(st, "odometry sigma heading (deg)",
              strataslam::strprintf("%.2f", std::sqrt(P(5, 5)) * 180.0 / M_PI));
    add_value(st, "floor", std::to_string(floor.floor));
    add_value(st, "floors", std::to_string(floor.num_floors));
    add_value(st, "floor height known", yes(floor.height_known));
    add_value(st, "floor placed", yes(floor.placed));
    add_value(st, "localized", yes(floor.localized));
    add_value(st, "keyframes", std::to_string(slam_->keyframes().size()));
    add_value(st, "keyframes waiting for a floor", std::to_string(slam_->undecided_keyframes()));
    add_value(st, "keyframes refused by the graph", std::to_string(refused.keyframes));
    add_value(st, "loops", std::to_string(slam_->loops().size()));
    add_value(st, "ambiguous loops refused", std::to_string(slam_->ambiguous_loops_refused()));
    add_value(st, "overloaded", yes(shedding_));
    add_value(st, "keyframes without a loop search (overloaded)",
              std::to_string(slam_->loop_searches_shed()));
    const auto stage = [&](const char* name, const strataslam::StageTime& t) {
      add_value(st, std::string(name) + " (ms: mean, max in the last second)",
                strataslam::strprintf("%.1f, %.1f", 1e3 * t.mean_s(), 1e3 * t.max_s));
    };
    {
      std::lock_guard<std::mutex> lock(ingest_mutex_);
      stage("pose delay since the frame came", std::exchange(pose_delay_, {}));
    }
    const auto stages = slam_->take_stage_times();
    stage("time per frame", stages.frame);
    stage("time tracking", stages.tracking);
    stage("time verifying loops and revisits", stages.verification);
    add_value(st, "odometry restarts", std::to_string(slam_->odometry_restarts()));
    add_value(st, "disagreements with the wheels", std::to_string(slam_->odometry_disagreements()));
    return st;
  }

  /// What reached the node and what was lost, for the summary of a save.
  std::string input_summary() {
    std::lock_guard<std::mutex> lock(ingest_mutex_);
    std::string out;
    for (size_t c = 0; c < ingest_stats_.size(); ++c) {
      const InputStats& s = ingest_stats_[c];
      if (s.received == 0) continue;
      out += strataslam::strprintf(
          "%s%s %lu received, %lu dropped, %lu missed", out.empty() ? "" : "; ",
          input_name(c).c_str(), static_cast<unsigned long>(s.received),
          static_cast<unsigned long>(s.dropped), static_cast<unsigned long>(s.missed));
    }
    return out;
  }

  /// A sensor topic and how to subscribe to it with a reliability: best effort first (it matches
  /// every publisher), reliable when every publisher of the topic is, as `ros2 bag record` does
  /// (audit PERF-05: a reliable publisher's large messages were lost on the way to a best-effort
  /// subscription, 69 % of the scans on one machine).
  struct SensorTopic {
    std::string topic;
    std::function<void(const rclcpp::QoS&)> subscribe;
    rclcpp::QoS qos;
    bool reliable = false;
  };

  void create_subscriptions() {
    // Deep enough for what arrives while the ingest thread is busy for a moment; the backlog is
    // kept by the node (ingest), not by DDS.
    const auto qos = rclcpp::SensorDataQoS().keep_last(50);
    const auto imu_qos = rclcpp::SensorDataQoS().keep_last(1000);
    rclcpp::SubscriptionOptions opts, small;
    opts.callback_group = ingest_group_;
    small.callback_group = small_group_;
    const auto& s = cfg_.sensors;
    const auto add = [this](const std::string& topic, const rclcpp::QoS& q,
                            std::function<void(const rclcpp::QoS&)> make) {
      make(q);
      sensor_topics_.push_back({topic, std::move(make), q, false});
    };
    // Expected from now on: one that never speaks is said too.
    const auto expect = [this](Input k, bool on, const std::string& topic, size_t extra = 0) {
      if (!on) return;
      std::lock_guard<std::mutex> lock(ingest_mutex_);
      InputStats& st = ingest_stats_[channel(k, extra)];
      st.topic = topic;
      st.last_arrival = std::chrono::steady_clock::now();
    };
    expect(Input::Camera, s.camera.enabled, s.camera.depth_topic);
    expect(Input::Lidar, s.lidar.enabled, s.lidar.topic);
    if (merger_) {
      const auto& extras = s.lidar.extra_topics;
      {
        std::lock_guard<std::mutex> lock(ingest_mutex_);
        ingest_stats_.resize(std::max(ingest_stats_.size(), kInputs + 2 * extras.size()));
      }
      for (size_t i = 0; i < extras.size(); ++i) expect(Input::LidarExtra, true, extras[i], i);
      extra_subs_.resize(extras.size());
    }
    if (rig_) {
      {
        std::lock_guard<std::mutex> lock(ingest_mutex_);
        ingest_stats_.resize(std::max(ingest_stats_.size(), kInputs + 2 * extra_cameras_.size()));
      }
      for (size_t i = 0; i < extra_cameras_.size(); ++i) {
        ExtraCamera& e = *extra_cameras_[i];
        expect(Input::CameraExtra, true, e.topics.depth_topic, i);
        add(e.topics.depth_topic, qos, [this, opts, &e](const rclcpp::QoS& q) {
          subscribe(e.depth_sub, this, e.topics.depth_topic, q, opts);
        });
        add(e.topics.info_topic, qos, [this, opts, &e](const rclcpp::QoS& q) {
          subscribe(e.info_sub, this, e.topics.info_topic, q, opts);
        });
        add(e.topics.rgb_topic, qos, [this, opts, &e](const rclcpp::QoS& q) {
          subscribe(e.rgb_sub, this, e.topics.rgb_topic, q, opts);
        });
        e.sync = std::make_unique<message_filters::Synchronizer<RgbPolicy>>(
            RgbPolicy(10), e.depth_sub, e.rgb_sub, e.info_sub);
        e.synced = [this, i](const sm::Image::ConstSharedPtr& depth,
                             const sm::Image::ConstSharedPtr& rgb,
                             const sm::CameraInfo::ConstSharedPtr& info) {
          if (!one_frame(stamp_ns(rgb->header.stamp), stamp_ns(depth->header.stamp),
                         "colour image"))
            return;
          ingest(
              Input::CameraExtra, stamp_ns(depth->header.stamp),
              [this, i, depth, rgb, info] { on_rgb_guarded(depth, rgb, info, i + 1); }, i);
        };
        e.sync->registerCallback(std::bind(&ExtraCamera::on_synced, &e, std::placeholders::_1,
                                           std::placeholders::_2, std::placeholders::_3));
      }
    }
    expect(Input::Imu, s.imu.enabled, s.imu.topic);
    expect(Input::ImuBackup, s.imu.enabled && !s.imu.backup_topic.empty(), s.imu.backup_topic);
    expect(Input::Barometer, s.barometer.enabled, s.barometer.topic);
    expect(Input::BarometerReference, s.barometer.enabled && !s.barometer.reference_topic.empty(),
           s.barometer.reference_topic);
    expect(Input::Gnss, s.gnss.enabled, s.gnss.topic);
    expect(Input::ExternalOdometry,
           s.external_odometry.enabled && !s.external_odometry.topic.empty(),
           s.external_odometry.topic);
    expect(Input::ExternalOdometryTf,
           s.external_odometry.enabled && !s.external_odometry.frame.empty(),
           "/tf, from " + s.external_odometry.frame);
    if (s.camera.enabled) {
      add(s.camera.depth_topic, qos, [this, opts, t = s.camera.depth_topic](const rclcpp::QoS& q) {
        subscribe(depth_sub_, this, t, q, opts);
      });
      add(s.camera.info_topic, qos, [this, opts, t = s.camera.info_topic](const rclcpp::QoS& q) {
        subscribe(info_sub_, this, t, q, opts);
      });
      if (!features_topic_.empty()) {
        add(features_topic_, qos, [this, opts, t = features_topic_](const rclcpp::QoS& q) {
          subscribe(feat_sub_, this, t, q, opts);
        });
        feat_sync_ = std::make_unique<message_filters::Synchronizer<FeatPolicy>>(
            FeatPolicy(10), depth_sub_, feat_sub_, info_sub_);
        feat_sync_->registerCallback(std::bind(&StrataslamNode::on_features_synced, this,
                                               std::placeholders::_1, std::placeholders::_2,
                                               std::placeholders::_3));
      } else {
        add(s.camera.rgb_topic, qos, [this, opts, t = s.camera.rgb_topic](const rclcpp::QoS& q) {
          subscribe(rgb_sub_, this, t, q, opts);
        });
        rgb_sync_ = std::make_unique<message_filters::Synchronizer<RgbPolicy>>(
            RgbPolicy(10), depth_sub_, rgb_sub_, info_sub_);
        rgb_sync_->registerCallback(std::bind(&StrataslamNode::on_rgb_synced, this,
                                              std::placeholders::_1, std::placeholders::_2,
                                              std::placeholders::_3));
      }
    }
    if (s.lidar.enabled && s.lidar.type == strataslam::LidarType::Planar)
      add(s.lidar.topic, qos, [this, opts, t = s.lidar.topic](const rclcpp::QoS& q) {
        scan_sub_ = create_subscription<sm::LaserScan>(
            t, q,
            [this](sm::LaserScan::ConstSharedPtr m) {
              ingest(Input::Lidar, stamp_ns(m->header.stamp), [this, m] {
                check_sim_clock();
                guard("lidar", [&] { dispatch_scan(m); });
              });
            },
            opts);
      });
    else if (s.lidar.enabled)
      add(s.lidar.topic, qos, [this, opts, t = s.lidar.topic](const rclcpp::QoS& q) {
        lidar_sub_ = create_subscription<sm::PointCloud2>(
            t, q,
            [this](sm::PointCloud2::ConstSharedPtr m) {
              ingest(Input::Lidar, stamp_ns(m->header.stamp), [this, m] {
                check_sim_clock();
                guard("lidar", [&] { dispatch_cloud(m); });
              });
            },
            opts);
      });
    if (merger_) {
      for (size_t i = 0; i < s.lidar.extra_topics.size(); ++i)
        add(s.lidar.extra_topics[i], qos,
            [this, opts, i, t = s.lidar.extra_topics[i]](const rclcpp::QoS& q) {
              // In its own place: subscribed again with another reliability, the one before goes.
              extra_subs_[i] = create_subscription<sm::PointCloud2>(
                  t, q,
                  [this, i](sm::PointCloud2::ConstSharedPtr m) {
                    ingest(
                        Input::LidarExtra, stamp_ns(m->header.stamp),
                        [this, i, m] {
                          check_sim_clock();
                          guard("lidar", [&] { dispatch_extra(i, m); });
                        },
                        i);
                  },
                  opts);
            });
    }
    if (s.imu.enabled)
      add(s.imu.topic, imu_qos, [this, small, t = s.imu.topic](const rclcpp::QoS& q) {
        imu_sub_ = create_subscription<sm::Imu>(
            t, q,
            [this](sm::Imu::ConstSharedPtr m) {
              ingest(Input::Imu, stamp_ns(m->header.stamp), [this, m] {
                check_sim_clock();
                guard("imu", [&] { on_imu(*m); });
              });
            },
            small);
      });
    if (s.imu.enabled && !s.imu.backup_topic.empty())
      add(s.imu.backup_topic, imu_qos, [this, small, t = s.imu.backup_topic](const rclcpp::QoS& q) {
        imu_backup_sub_ = create_subscription<sm::Imu>(
            t, q,
            [this](sm::Imu::ConstSharedPtr m) {
              ingest(Input::ImuBackup, stamp_ns(m->header.stamp), [this, m] {
                check_sim_clock();
                guard("imu", [&] { on_imu_backup(*m); });
              });
            },
            small);
      });
    else if (!s.imu.enabled && !s.imu.topic.empty())
      // Read only to check the TF's up against its gravity (check_tf_up).
      imu_sub_ = create_subscription<sm::Imu>(
          s.imu.topic, imu_qos, [this](sm::Imu::ConstSharedPtr m) { check_tf_up(*m); }, small);
    if (s.barometer.enabled)
      add(s.barometer.topic, imu_qos, [this, small, t = s.barometer.topic](const rclcpp::QoS& q) {
        baro_sub_ = create_subscription<sm::FluidPressure>(
            t, q,
            [this](sm::FluidPressure::ConstSharedPtr m) {
              ingest(Input::Barometer, stamp_ns(m->header.stamp), [this, m] {
                check_sim_clock();
                guard("barometer", [&] { on_baro(*m); });
              });
            },
            small);
      });
    if (s.barometer.enabled && !s.barometer.reference_topic.empty())
      add(s.barometer.reference_topic, imu_qos,
          [this, small, t = s.barometer.reference_topic](const rclcpp::QoS& q) {
            baro_ref_sub_ = create_subscription<sm::FluidPressure>(
                t, q,
                [this](sm::FluidPressure::ConstSharedPtr m) {
                  ingest(Input::BarometerReference, stamp_ns(m->header.stamp), [this, m] {
                    check_sim_clock();
                    guard("barometer reference", [&] { on_baro_reference(*m); });
                  });
                },
                small);
          });
    if (s.gnss.enabled)
      add(s.gnss.topic, imu_qos, [this, small, t = s.gnss.topic](const rclcpp::QoS& q) {
        gnss_sub_ = create_subscription<sm::NavSatFix>(
            t, q,
            [this](sm::NavSatFix::ConstSharedPtr m) {
              ingest(Input::Gnss, stamp_ns(m->header.stamp), [this, m] {
                check_sim_clock();
                guard("gnss", [&] { on_gnss(*m); });
              });
            },
            small);
      });
    if (s.external_odometry.enabled && !s.external_odometry.topic.empty())
      add(s.external_odometry.topic, imu_qos,
          [this, small, t = s.external_odometry.topic](const rclcpp::QoS& q) {
            ext_odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
                t, q,
                [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {
                  ingest(Input::ExternalOdometry, stamp_ns(m->header.stamp), [this, m] {
                    check_sim_clock();
                    guard("external odometry", [&] { on_ext_odom(*m); });
                  });
                },
                small);
          });
    // Who publishes odom -> base is decided at the first pose; a robot's odometry that starts later
    // is seen here, by a transform from odom that the node did not send (audit ROB-11).
    if (cfg_.output.publish_tf)
      odom_watch_sub_ = create_subscription<tf2_msgs::msg::TFMessage>(
          "/tf", rclcpp::QoS(100),
          [this](tf2_msgs::msg::TFMessage::ConstSharedPtr m) { watch_odom_tf(*m); }, opts);
    if (s.external_odometry.enabled && !s.external_odometry.frame.empty())
      ext_tf_sub_ = create_subscription<tf2_msgs::msg::TFMessage>(
          "/tf", rclcpp::QoS(1000),
          [this](tf2_msgs::msg::TFMessage::ConstSharedPtr m) {
            // /tf has everyone's transforms, the node's own among them.
            if (std::none_of(m->transforms.begin(), m->transforms.end(), [this](const auto& tf) {
                  return tf.header.frame_id == cfg_.sensors.external_odometry.frame &&
                         !own_odom_tf(tf);
                }))
              return;
            ingest(Input::ExternalOdometryTf, 0,
                   [this, m] { guard("external odometry", [&] { on_ext_tf(*m); }); });
          },
          small);
  }

  /// Once a second: every sensor topic subscribed reliable when all its publishers are, best effort
  /// when one is not (a reliable subscription would not hear it). Said in the log when it changes.
  void match_reliability() {
    for (SensorTopic& st : sensor_topics_) {
      const auto pubs = get_publishers_info_by_topic(st.topic);
      if (pubs.empty()) continue;
      const bool reliable = std::all_of(pubs.begin(), pubs.end(), [](const auto& i) {
        return i.qos_profile().reliability() == rclcpp::ReliabilityPolicy::Reliable;
      });
      if (reliable == st.reliable) continue;
      st.reliable = reliable;
      rclcpp::QoS q = st.qos;
      if (reliable) q.reliable();
      st.subscribe(q);
      RCLCPP_INFO(get_logger(),
                  reliable ? "%s: every publisher is reliable: subscribed reliable, so that no "
                             "message is lost on the way (as ros2 bag record does)"
                           : "%s: a publisher is best effort: subscribed best effort",
                  st.topic.c_str());
    }
  }

  /// In the ingest thread: a transform from robot.odom_frame that is not one the node sent (its
  /// odom -> base at a stamp it published) means that another node publishes the robot's odometry.
  bool own_odom_tf(const geometry_msgs::msg::TransformStamped& tf) {
    std::lock_guard<std::mutex> lock(ingest_mutex_);
    return tf.child_frame_id == cfg_.robot.base_frame &&
           tf.header.frame_id == cfg_.robot.odom_frame &&
           own_odom_stamps_.count(stamp_ns(tf.header.stamp)) > 0;
  }
  void watch_odom_tf(const tf2_msgs::msg::TFMessage& m) {
    if (foreign_odom_tf_) return;
    for (const auto& tf : m.transforms) {
      if (tf.header.frame_id != cfg_.robot.odom_frame) continue;
      if (own_odom_tf(tf)) continue;
      std::lock_guard<std::mutex> lock(ingest_mutex_);
      foreign_odom_child_ = tf.child_frame_id;
      foreign_odom_tf_ = true;
      return;
    }
  }

  // message_filters takes a bound member function, not a lambda.
  void on_features_guarded(const sm::Image::ConstSharedPtr& depth,
                           const strataslam_msgs::msg::FeatureFrame::ConstSharedPtr& feat,
                           const sm::CameraInfo::ConstSharedPtr& info) {
    check_sim_clock();
    queue_frame(stamp_ns(depth->header.stamp), cfg_.sensors.camera.time_offset,
                [this, depth, feat, info] {
                  guard("camera features", [&] { on_features(depth, feat, info); });
                });
  }
  void on_rgb_guarded(const sm::Image::ConstSharedPtr& depth, const sm::Image::ConstSharedPtr& rgb,
                      const sm::CameraInfo::ConstSharedPtr& info, size_t camera = 0) {
    check_sim_clock();
    queue_frame(stamp_ns(depth->header.stamp), cfg_.sensors.camera.time_offset,
                [this, depth, rgb, info, camera] {
                  guard("camera", [&] { on_rgb(depth, rgb, info, camera); });
                });
  }
  /// A colour image (or feature frame) and a depth image are one frame within this: below half
  /// the period of a 15-30 Hz camera. A bag pairs within it; live, the synchronizer pairs the
  /// closest it has, however far apart, and a pair beyond it is dropped (ADR-0138).
  static constexpr Timestamp kPairTolerance = 25'000'000;  // ns
  /// Live: whether a colour image and a depth image the synchronizer paired are one frame. A pair
  /// apart (one stream dropping frames, two clocks) is dropped and said every 5 s: before, its
  /// keypoints were lifted with the depth of another instant (audit 2026-12-08, FUS sync).
  bool one_frame(Timestamp colour, Timestamp depth, const char* what) {
    const Timestamp apart = std::llabs(colour - depth);
    if (apart <= kPairTolerance) return true;
    ++camera_pairs_apart_;
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                         "camera: %s and depth %.0f ms apart (more than %.0f): frames dropped (%zu "
                         "so far); check that both streams come at the camera's rate and from one "
                         "clock",
                         what, apart * 1e-6, kPairTolerance * 1e-6, camera_pairs_apart_);
    return false;
  }
  // Live, in the ingest thread (the synchronizer's, once it has a frame): the frame waits its turn.
  void on_features_synced(const sm::Image::ConstSharedPtr& depth,
                          const strataslam_msgs::msg::FeatureFrame::ConstSharedPtr& feat,
                          const sm::CameraInfo::ConstSharedPtr& info) {
    if (!one_frame(stamp_ns(feat->header.stamp), stamp_ns(depth->header.stamp), "feature frame"))
      return;
    ingest(Input::Camera, stamp_ns(depth->header.stamp),
           [this, depth, feat, info] { on_features_guarded(depth, feat, info); });
  }
  void on_rgb_synced(const sm::Image::ConstSharedPtr& depth, const sm::Image::ConstSharedPtr& rgb,
                     const sm::CameraInfo::ConstSharedPtr& info) {
    if (!one_frame(stamp_ns(rgb->header.stamp), stamp_ns(depth->header.stamp), "colour image"))
      return;
    ingest(Input::Camera, stamp_ns(depth->header.stamp),
           [this, depth, rgb, info] { on_rgb_guarded(depth, rgb, info); });
  }

  /// With the external odometry as the tracking's prior, a camera frame (and a LiDAR scan, when the
  /// LiDAR tracks: ADR-0071) waits until it covers the frame's stamp (wheel odometry trails the
  /// sensors by a fraction of a second), at most kFrameWait behind the newest frame. It waits for
  /// the IMU too, unless that has been quiet for a second: live, its thread can fall behind the
  /// frames', and a frame without its samples does not see a ride's push (ADR-0198). In arrival
  /// order, so a bag gives the same result run after run. `all`: process every frame waiting (end
  /// of a bag).
  /// `offset_s`: the frame's `time_offset`. The stamps compared are on the common clock.
  void queue_frame(Timestamp stamp, double offset_s, std::function<void()> process) {
    const Timestamp common = on_common_clock(stamp, offset_s);
    frame_queue_.push_back({stamp, common, std::move(process)});
    follow(newest_frame_, common);
    drain_frames(false);
  }
  static Timestamp on_common_clock(Timestamp stamp, double offset_s) {
    return stamp + static_cast<Timestamp>(std::llround(offset_s * 1e9));
  }
  /// The newest stamp so far; one far behind it means that the clock went back, or that the one
  /// before was wrong.
  static void follow(Timestamp& newest, Timestamp stamp) {
    if (stamp > newest || newest - stamp > strataslam::StampWatch::kFar) newest = stamp;
  }
  void drain_frames(bool all) {
    constexpr Timestamp kFrameWait = 500'000'000;  // ns
    const bool prior = strataslam::resolve_modes(cfg_).odometry_prior;
    while (!frame_queue_.empty()) {
      const Timestamp stamp = frame_queue_.front().common, raw = frame_queue_.front().stamp;
      const bool behind = (prior && stamp > last_ext_stamp_) || imu_behind(stamp);
      if (!all && behind && stamp + kFrameWait > newest_frame_) break;
      if (prior) warn_if_no_ext_odometry(stamp);
      const auto process = std::move(frame_queue_.front().process);
      frame_queue_.pop_front();
      processing_frame_ = raw;
      process();
    }
  }

  /// The IMU, speaking, has not reached a frame's stamp yet.
  bool imu_behind(Timestamp stamp) const {
    constexpr Timestamp kQuiet = 1'000'000'000;  // ns
    return cfg_.sensors.imu.enabled && last_imu_stamp_ != 0 && last_imu_stamp_ < stamp &&
           last_imu_stamp_ + kQuiet > stamp;
  }

  /// A LiDAR message: queued with the camera frames when the LiDAR tracks and the wheel odometry is
  /// its prior (ADR-0071) or there is an IMU (ADR-0198), so that it waits for them to cover it;
  /// processed at once otherwise.
  bool lidar_waits() const {
    const auto modes = strataslam::resolve_modes(cfg_);
    return modes.odometry == strataslam::OdometrySource::Lidar &&
           (modes.odometry_prior || cfg_.sensors.imu.enabled);
  }
  /// With the gyroscope's deskew (`sensors.imu.gyro_deskew`), a scan waits until the IMU covers its
  /// sweep (ADR-0188): a bag converted from another format records each scan at its sweep's start.
  void dispatch_cloud(sm::PointCloud2::ConstSharedPtr m) {
    if (!strataslam::resolve_modes(cfg_).gyro_deskew) return dispatch_cloud_now(m);
    sweep_hold_.push(on_common_clock(stamp_ns(m->header.stamp), cfg_.sensors.lidar.time_offset),
                     [this, m] { guard("lidar", [&] { dispatch_cloud_now(m); }); });
  }
  void dispatch_cloud_now(const sm::PointCloud2::ConstSharedPtr& m) {
    processing_frame_ = stamp_ns(m->header.stamp);
    if (!lidar_waits()) return on_lidar(*m);
    queue_frame(stamp_ns(m->header.stamp), cfg_.sensors.lidar.time_offset,
                [this, m] { guard("lidar", [&] { on_lidar(*m); }); });
  }
  void dispatch_scan(sm::LaserScan::ConstSharedPtr m) {
    processing_frame_ = stamp_ns(m->header.stamp);
    if (!lidar_waits()) return on_laser_scan(*m);
    queue_frame(stamp_ns(m->header.stamp), cfg_.sensors.lidar.time_offset,
                [this, m] { guard("lidar", [&] { on_laser_scan(*m); }); });
  }

  void on_ext_odom(const nav_msgs::msg::Odometry& m) {
    strataslam::OdomMeasurement o;
    o.stamp = stamp_ns(m.header.stamp);
    const auto& p = m.pose.pose;
    o.pose = strataslam::pose_from(p.orientation.w, p.orientation.x, p.orientation.y,
                                   p.orientation.z, {p.position.x, p.position.y, p.position.z});
    // The pose is of the message's child_frame_id. Another frame than the base, fixed to it (an
    // axle, a tracking camera), swings about the base in every turn (audit FUS-17). Settled at the
    // first message the pipeline takes: changed later, it would be a jump.
    if (slam_ && !ext_child_settled_) {
      ext_child_settled_ = true;
      settle_ext_child(m.child_frame_id);
    }
    if (ext_child_to_base_) o.pose = o.pose * *ext_child_to_base_;
    if (slam_) slam_->add_odom(o);
    follow(last_ext_stamp_, on_common_clock(o.stamp, cfg_.sensors.external_odometry.time_offset));
    drain_frames(false);
  }

  /// The external odometry from TF: the transforms `external_odometry.frame` -> robot.base_frame
  /// (wheels). The odometry may move a frame above the base instead (odom -> base_footprint, with
  /// base_footprint -> base_link fixed in the URDF, while the profile names base_link): the moving
  /// transform is composed with the fixed chain below it. A transform from the odometry frame to a
  /// frame that is not an ancestor of the base is not the robot's motion and is skipped.
  void on_ext_tf(const tf2_msgs::msg::TFMessage& m) {
    const std::string& odom = cfg_.sensors.external_odometry.frame;
    const std::string& base = cfg_.robot.base_frame;
    for (const auto& t : m.transforms) {
      if (t.header.frame_id != odom) continue;
      gtsam::Pose3 T_odom_base = to_pose(t.transform);
      if (t.child_frame_id != base) {
        const auto below = fixed_chain_to_base(t.child_frame_id);
        if (!below) continue;
        T_odom_base = T_odom_base * *below;
      }
      if (!ext_tf_reported_) {
        ext_tf_reported_ = true;
        const std::string chain = t.child_frame_id == base ? ""
                                                           : " composed with the fixed " +
                                                                 t.child_frame_id + " -> " + base;
        RCLCPP_INFO(get_logger(), "wheel odometry: TF %s -> %s%s", odom.c_str(),
                    t.child_frame_id.c_str(), chain.c_str());
      }
      if (slam_) slam_->add_odom({stamp_ns(t.header.stamp), T_odom_base});
      follow(last_ext_stamp_,
             on_common_clock(stamp_ns(t.header.stamp), cfg_.sensors.external_odometry.time_offset));
    }
    drain_frames(false);
  }

  /// `frame` -> robot.base_frame when `frame` is an ancestor of the base below the odometry frame
  /// (the base's parents are followed up to it); nullopt otherwise, or while TF does not have the
  /// chain yet (its static transforms arrive after the first odometry).
  std::optional<gtsam::Pose3> fixed_chain_to_base(const std::string& frame) {
    const std::string& base = cfg_.robot.base_frame;
    const std::string& odom = cfg_.sensors.external_odometry.frame;
    std::string f = base, parent;
    bool ancestor = false;
    for (int depth = 0; depth < 32 && tf_buffer_->_getParent(f, tf2::TimePointZero, parent);
         ++depth) {
      if (parent == frame) {
        ancestor = true;
        break;
      }
      if (parent == odom) break;
      f = parent;
    }
    if (!ancestor) return std::nullopt;
    try {
      return to_pose(tf_buffer_->lookupTransform(frame, base, tf2::TimePointZero).transform);
    } catch (const tf2::TransformException&) {
      return std::nullopt;
    }
  }

  /// The external odometry's own frame -> the base, from TF, when it is not the base.
  void settle_ext_child(std::string child) {
    if (!child.empty() && child.front() == '/') child.erase(0, 1);  // as ROS 1 wrote them
    const std::string& base = cfg_.robot.base_frame;
    if (child.empty() || child == base) return;
    if (!tf_buffer_->canTransform(child, base, tf2::TimePointZero)) {
      RCLCPP_WARN(get_logger(),
                  "external_odometry: its poses are of %s and TF does not place it on %s: they are "
                  "taken as %s's",
                  child.c_str(), base.c_str(), base.c_str());
      return;
    }
    if (moves(child, base)) return;  // a body over its footprint: its sway is not the odometry's
    ext_child_to_base_ =
        to_pose(tf_buffer_->lookupTransform(child, base, tf2::TimePointZero).transform);
    const auto& t = ext_child_to_base_->translation();
    if (t.norm() > 0.01 || ext_child_to_base_->rotation().axisAngle().second > 0.01)
      RCLCPP_INFO(get_logger(), "external_odometry: its poses are of %s, taken to %s by TF",
                  child.c_str(), base.c_str());
  }

  /// Whether the transform between two frames comes on /tf, not on /tf_static: only a fixed one is
  /// known at any time.
  bool moves(const std::string& a, const std::string& b) const {
    return !tf_buffer_->canTransform(a, b, tf2::TimePoint(std::chrono::nanoseconds(1)));
  }

  /// The sensors' mountings are read once, when the pipeline starts: a sensor on a head, a mast or
  /// a tilt unit that moves later turns every scan the wrong way, and only the doctor said it
  /// (audit FUS-15). Said once per sensor, when it has moved. Some robots publish their fixed
  /// joints on /tf: those never do.
  void warn_moved_mountings() {
    if (!slam_) return;
    const auto check = [&](const char* name, bool used, const std::string& frame,
                           const gtsam::Pose3& started) {
      const std::string& base = cfg_.robot.base_frame;
      if (!used || frame.empty() || frame == base || mounting_moved_.count(frame) ||
          !tf_buffer_->canTransform(base, frame, tf2::TimePointZero) || !moves(base, frame))
        return;
      const gtsam::Pose3 d = started.between(
          to_pose(tf_buffer_->lookupTransform(base, frame, tf2::TimePointZero).transform));
      const double deg = std::abs(d.rotation().axisAngle().second) * 180.0 / M_PI;
      if (d.translation().norm() < 0.02 && deg < 1.0) return;
      mounting_moved_.insert(frame);
      RCLCPP_WARN(get_logger(),
                  "the %s (%s) moves on %s: %.2f m and %.1f deg since the start. Its mounting is "
                  "read once, at the start: keep it still while mapping",
                  name, frame.c_str(), base.c_str(), d.translation().norm(), deg);
    };
    guard("mounting", [&] {
      check("LiDAR", cfg_.sensors.lidar.enabled, lidar_frame_, ext_.T_base_lidar);
      check("camera", cfg_.sensors.camera.enabled, camera_frame_, ext_.T_base_camera);
      check("IMU", cfg_.sensors.imu.enabled, imu_frame_, ext_.T_base_imu);
    });
  }

  /// Frames that went on without the external odometry because none had arrived: after 2 s of them
  /// (camera time) the profile and the robot's TF disagree, which is said once with what TF has.
  void warn_if_no_ext_odometry(Timestamp stamp) {
    constexpr Timestamp kGrace = 2'000'000'000;  // ns
    if (ext_odom_warned_ || last_ext_stamp_ != 0) return;
    if (!first_unodometered_) first_unodometered_ = stamp;
    if (stamp - *first_unodometered_ < kGrace) return;
    ext_odom_warned_ = true;
    const auto& ext = cfg_.sensors.external_odometry;
    if (!ext.topic.empty()) {
      RCLCPP_WARN(get_logger(),
                  "external_odometry: nothing on %s after 2 s of frames: the tracking goes on "
                  "without the wheel odometry (check the topic)",
                  ext.topic.c_str());
      return;
    }
    std::string children;
    for (const auto& name : tf_buffer_->getAllFrameNames()) {
      std::string parent;
      if (tf_buffer_->_getParent(name, tf2::TimePointZero, parent) && parent == ext.frame)
        children += (children.empty() ? "" : ", ") + name;
    }
    RCLCPP_WARN(get_logger(),
                "external_odometry: no TF %s -> %s after 2 s of frames: the tracking goes on "
                "without the wheel odometry. TF has %s -> {%s}: set robot.base_frame to the frame "
                "the odometry moves, or one fixed below it",
                ext.frame.c_str(), cfg_.robot.base_frame.c_str(), ext.frame.c_str(),
                children.empty() ? "nothing" : children.c_str());
  }

  /// A sensor topic of the profile that the bag does not have is a mistake (a namespace, a typo):
  /// the run would end with an empty map. Each one is reported with the bag's topics of that type.
  void warn_missing_topics(const std::vector<rosbag2_storage::TopicMetadata>& topics) {
    const auto& s = cfg_.sensors;
    std::vector<std::pair<std::string, std::string>> wanted;  // topic, message type
    if (s.lidar.enabled)
      wanted.push_back({s.lidar.topic, s.lidar.type == strataslam::LidarType::Planar
                                           ? "sensor_msgs/msg/LaserScan"
                                           : "sensor_msgs/msg/PointCloud2"});
    if (s.lidar.enabled && s.lidar.type == strataslam::LidarType::ThreeD)
      for (const auto& t : s.lidar.extra_topics)
        wanted.push_back({t, "sensor_msgs/msg/PointCloud2"});
    if (s.imu.enabled) wanted.push_back({s.imu.topic, "sensor_msgs/msg/Imu"});
    if (s.imu.enabled && !s.imu.backup_topic.empty())
      wanted.push_back({s.imu.backup_topic, "sensor_msgs/msg/Imu"});
    if (s.barometer.enabled) wanted.push_back({s.barometer.topic, "sensor_msgs/msg/FluidPressure"});
    if (s.gnss.enabled) wanted.push_back({s.gnss.topic, "sensor_msgs/msg/NavSatFix"});
    if (s.external_odometry.enabled && !s.external_odometry.topic.empty())
      wanted.push_back({s.external_odometry.topic, "nav_msgs/msg/Odometry"});
    if (s.camera.enabled) {
      if (features_topic_.empty())
        wanted.push_back({s.camera.rgb_topic, "sensor_msgs/msg/Image"});
      else
        wanted.push_back({features_topic_, "strataslam_msgs/msg/FeatureFrame"});
      wanted.push_back({s.camera.depth_topic, "sensor_msgs/msg/Image"});
      wanted.push_back({s.camera.info_topic, "sensor_msgs/msg/CameraInfo"});
      for (const auto& t : s.camera.extra_cameras) {
        wanted.push_back({t.rgb_topic, "sensor_msgs/msg/Image"});
        wanted.push_back({t.depth_topic, "sensor_msgs/msg/Image"});
        wanted.push_back({t.info_topic, "sensor_msgs/msg/CameraInfo"});
      }
    }
    for (const auto& [topic, type] : wanted) {
      std::string same_type;
      bool found = false;
      for (const auto& t : topics) {
        if (t.name == topic) found = true;
        if (t.type == type) same_type += (same_type.empty() ? "" : ", ") + t.name;
      }
      if (!found)
        RCLCPP_ERROR(get_logger(), "the bag has no topic %s (%s), so that sensor gets no data; %s",
                     topic.c_str(), type.c_str(),
                     same_type.empty() ? "the bag has no topic of that type"
                                       : ("topics of that type in the bag: " + same_type).c_str());
    }
  }

  /// Reads the bag at `bag_path_` and feeds the pipeline synchronously, then saves the map.
  void run_bag() {
    // With a viewer (launch argument viewer:=true) the bag starts once it listens, so it sees every
    // pose.
    if (wait_for_viewer_s_ > 0.0) {
      RCLCPP_INFO(get_logger(),
                  "waiting up to %.0f s for a viewer (the live view, RViz2, PlotJuggler...) on the "
                  "node's topics",
                  wait_for_viewer_s_);
      const auto deadline =
          std::chrono::steady_clock::now() + std::chrono::duration<double>(wait_for_viewer_s_);
      while (rclcpp::ok() && !viewer_listens() && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
      }
      // A viewer subscribes to its topics one after the other: the rest of them, before the bag.
      if (viewer_listens()) std::this_thread::sleep_for(std::chrono::seconds(1));
    }
    // A bag compressed file by file (`ros2 bag record --compression-mode file`, its files
    // `*.mcap.zstd`) is read through rosbag2's decompressing reader, as `ros2 bag play` does; the
    // plain reader did not open it. Compressed message by message, the storage reads it itself.
    bool file_compressed = false;
    if (rosbag2_storage::MetadataIo io; io.metadata_file_exists(bag_path_)) {
      const auto md = io.read_metadata(bag_path_);
      file_compressed = !md.compression_format.empty() && md.compression_mode == "FILE";
    }
    rosbag2_cpp::Reader reader(
        file_compressed ? std::unique_ptr<rosbag2_cpp::reader_interfaces::BaseReaderInterface>(
                              std::make_unique<rosbag2_compression::SequentialCompressionReader>())
                        : std::make_unique<rosbag2_cpp::readers::SequentialReader>());
    reader.open(bag_path_);
    const auto& s = cfg_.sensors;
    warn_missing_topics(reader.get_all_topics_and_types());
    rclcpp::Serialization<sm::PointCloud2> ser_cloud;
    rclcpp::Serialization<sm::LaserScan> ser_scan;
    rclcpp::Serialization<sm::Imu> ser_imu;
    rclcpp::Serialization<sm::FluidPressure> ser_baro;
    rclcpp::Serialization<sm::NavSatFix> ser_gnss;
    rclcpp::Serialization<nav_msgs::msg::Odometry> ser_odom;
    rclcpp::Serialization<tf2_msgs::msg::TFMessage> ser_tf;
    rclcpp::Serialization<sm::Image> ser_image;
    rclcpp::Serialization<sm::CameraInfo> ser_info;
    rclcpp::Serialization<strataslam_msgs::msg::FeatureFrame> ser_feat;
    size_t n_lidar = 0, n_total = 0, n_camera = 0;
    // Camera: each colour image (or feature frame) is paired with the depth image of the closest
    // stamp within kPairTolerance, and with the latest camera_info; a pair is processed as soon as
    // both are read, in bag order. Deterministic, unlike the time-window policy of message_filters.
    const bool use_features = !features_topic_.empty();
    struct BagCamera {
      std::deque<sm::Image::SharedPtr> depth_q, rgb_q;
      sm::CameraInfo::SharedPtr info;
    };
    std::vector<BagCamera> bag_cameras(1 + s.camera.extra_cameras.size());  // the primary first
    std::deque<strataslam_msgs::msg::FeatureFrame::SharedPtr> feat_q;
    const auto pair_camera = [&](size_t camera) {
      auto& [depth_q, rgb_q, info] = bag_cameras[camera];
      const bool from_features = !features_topic_.empty() && camera == 0;
      while (!depth_q.empty() && (from_features ? !feat_q.empty() : !rgb_q.empty())) {
        const Timestamp tc = from_features ? stamp_ns(feat_q.front()->header.stamp)
                                           : stamp_ns(rgb_q.front()->header.stamp);
        const Timestamp td = stamp_ns(depth_q.front()->header.stamp);
        if (std::llabs(tc - td) <= kPairTolerance) {
          if (info) {
            if (from_features)
              on_features_guarded(depth_q.front(), feat_q.front(), info);
            else
              on_rgb_guarded(depth_q.front(), rgb_q.front(), info, camera);
            ++n_camera;
          }
          depth_q.pop_front();
          if (from_features)
            feat_q.pop_front();
          else
            rgb_q.pop_front();
        } else if (td < tc) {
          depth_q.pop_front();  // no colour image this close: the older one is dropped
        } else if (from_features) {
          feat_q.pop_front();
        } else {
          rgb_q.pop_front();
        }
      }
    };
    // The cloud timer cannot fire while this callback runs: the floor cloud is published from the
    // loop, at the same wall-clock period.
    const auto cloud_period = std::chrono::duration<double>(cloud_period_s_);
    auto next_cloud = std::chrono::steady_clock::now() + cloud_period;
    constexpr auto kServicesPeriod = std::chrono::milliseconds(50);
    auto next_services = std::chrono::steady_clock::now();
    // Ctrl+C (SIGINT, or the launch's SIGTERM) stops reading: the map of what was processed is
    // saved.
    bool interrupted = false;
    while (reader.has_next()) {
      if (!rclcpp::ok()) {
        interrupted = true;
        break;
      }
      if (std::chrono::steady_clock::now() >= next_cloud) {
        guard("publish_cloud", [&] { publish_cloud(); });
        next_cloud = std::chrono::steady_clock::now() + cloud_period;
      }
      if (std::chrono::steady_clock::now() >= next_services) {
        bag_services_->spin_some();
        next_services = std::chrono::steady_clock::now() + kServicesPeriod;
        warn_moved_mountings();
      }
      const auto bm = reader.read_next();
      ++n_total;
      rclcpp::SerializedMessage raw(*bm->serialized_data);
      const std::string& topic = bm->topic_name;
      guard(topic.c_str(), [&] {
        if (topic == "/tf" || topic == "/tf_static") {
          tf2_msgs::msg::TFMessage m;
          ser_tf.deserialize_message(&raw, &m);
          for (const auto& tr : m.transforms)
            tf_buffer_->setTransform(tr, "bag", topic == "/tf_static");
          if (s.external_odometry.enabled && !s.external_odometry.frame.empty()) on_ext_tf(m);
        } else if (s.lidar.enabled && topic == s.lidar.topic &&
                   s.lidar.type == strataslam::LidarType::Planar) {
          auto m = std::make_shared<sm::LaserScan>();
          ser_scan.deserialize_message(&raw, m.get());
          ++n_lidar;
          dispatch_scan(m);
        } else if (s.lidar.enabled && topic == s.lidar.topic) {
          auto m = std::make_shared<sm::PointCloud2>();
          ser_cloud.deserialize_message(&raw, m.get());
          ++n_lidar;
          dispatch_cloud(m);
        } else if (const auto x = extra_index(topic)) {
          auto m = std::make_shared<sm::PointCloud2>();
          ser_cloud.deserialize_message(&raw, m.get());
          ++n_lidar;
          dispatch_extra(*x, m);
        } else if (s.imu.enabled && topic == s.imu.topic) {
          sm::Imu m;
          ser_imu.deserialize_message(&raw, &m);
          on_imu(m);
        } else if (s.imu.enabled && !s.imu.backup_topic.empty() && topic == s.imu.backup_topic) {
          sm::Imu m;
          ser_imu.deserialize_message(&raw, &m);
          on_imu_backup(m);
        } else if (!s.imu.enabled && !s.imu.topic.empty() && topic == s.imu.topic) {
          if (!tf_up_checked_) {
            sm::Imu m;
            ser_imu.deserialize_message(&raw, &m);
            check_tf_up(m);
          }
        } else if (s.barometer.enabled && topic == s.barometer.topic) {
          sm::FluidPressure m;
          ser_baro.deserialize_message(&raw, &m);
          on_baro(m);
        } else if (s.barometer.enabled && !s.barometer.reference_topic.empty() &&
                   topic == s.barometer.reference_topic) {
          sm::FluidPressure m;
          ser_baro.deserialize_message(&raw, &m);
          on_baro_reference(m);
        } else if (s.gnss.enabled && topic == s.gnss.topic) {
          sm::NavSatFix m;
          ser_gnss.deserialize_message(&raw, &m);
          on_gnss(m);
        } else if (s.external_odometry.enabled && topic == s.external_odometry.topic) {
          nav_msgs::msg::Odometry m;
          ser_odom.deserialize_message(&raw, &m);
          on_ext_odom(m);
        } else if (const auto camera = camera_index(topic, &strataslam::CameraTopics::info_topic)) {
          auto m = std::make_shared<sm::CameraInfo>();
          ser_info.deserialize_message(&raw, m.get());
          // One camera_info may be of two cameras' images.
          for (size_t c = *camera; c < bag_cameras.size(); ++c)
            if (camera_topics(c).info_topic == topic) bag_cameras[c].info = m;
        } else if (const auto camera =
                       camera_index(topic, &strataslam::CameraTopics::depth_topic)) {
          auto m = std::make_shared<sm::Image>();
          ser_image.deserialize_message(&raw, m.get());
          bag_cameras[*camera].depth_q.push_back(m);
          pair_camera(*camera);
        } else if (const auto camera = camera_index(topic, &strataslam::CameraTopics::rgb_topic);
                   camera && !(use_features && *camera == 0)) {
          auto m = std::make_shared<sm::Image>();
          ser_image.deserialize_message(&raw, m.get());
          bag_cameras[*camera].rgb_q.push_back(m);
          pair_camera(*camera);
        } else if (s.camera.enabled && use_features && topic == features_topic_) {
          auto m = std::make_shared<strataslam_msgs::msg::FeatureFrame>();
          ser_feat.deserialize_message(&raw, m.get());
          feat_q.push_back(m);
          pair_camera(0);
        }
      });
    }
    sweep_hold_.flush();
    drain_frames(true);
    flush_merger();
    flush_rig();
    if (interrupted) {
      RCLCPP_WARN(get_logger(),
                  "bag interrupted after %zu of %zu messages: saving the map of what was processed",
                  n_total, static_cast<size_t>(reader.get_metadata().message_count));
    } else {  // with the context shut down there is nobody to publish to
      guard("same level", [&] { check_same_level(true); });
    }
    RCLCPP_INFO(get_logger(),
                "bag %s: %zu messages, %zu LiDAR scans and %zu camera frames processed",
                bag_path_.c_str(), n_total, n_lidar, n_camera);
    if (discard_on_stop_) {
      RCLCPP_WARN(get_logger(), "no map saved: it was discarded");
      return;
    }
    if (cfg_.output.localization_only) {
      say_localization();
      RCLCPP_INFO(get_logger(), "localization only: the map was not changed, nothing saved");
      return;
    }
    auto res = std::make_shared<std_srvs::srv::Trigger::Response>();
    on_save_map(res, /*end_of_run=*/true);
    if (!res->success) RCLCPP_ERROR(get_logger(), "no map saved: %s", res->message.c_str());
    if (!interrupted && slam_) guard("final view", [&] { publish_final_view(); });
  }

  /// The view of the saved map: the last loop closures and the final optimization of `save_map`
  /// move the path and the cloud, and the node shuts down right after a bag, so the path, the
  /// floor -> odom transform and the cloud are published once more (the cloud past its rate limit)
  /// and delivered before it goes.
  void publish_final_view() {
    // At the time of the last data: the last keyframe's is earlier than the frames after it, and
    // the odometry, the transforms and the clouds went back in time.
    const auto path = slam_->floor_path(last_floor_);
    Timestamp t = last_stamp_;
    if (!path.empty()) t = std::max(t, path.back().first);
    if (t == 0) t = static_cast<Timestamp>(now().nanoseconds());
    publish_state(t);
    publish_path(rclcpp::Time(t, RCL_ROS_TIME));
    publish_transitions(/*final=*/true);
    publish_cloud(
        true);  // first: the building's top, that the markers and the robot are drawn above
    publish_markers(/*force=*/true);
    publish_robot(/*force=*/true);
    const auto timeout = std::chrono::seconds(10);  // a cloud of 100 MB to a viewer on this machine
    if (path_pub_->get_subscription_count() > 0) path_pub_->wait_for_all_acked(timeout);
    if (cloud_pub_->get_subscription_count() > 0) cloud_pub_->wait_for_all_acked(timeout);
    if (transition_pub_->get_subscription_count() > 0) transition_pub_->wait_for_all_acked(timeout);
    if (markers_pub_->get_subscription_count() > 0) markers_pub_->wait_for_all_acked(timeout);
    if (map_cloud_pub_->get_subscription_count() > 0) map_cloud_pub_->wait_for_all_acked(timeout);
    if (map_cloud_camera_pub_->get_subscription_count() > 0)
      map_cloud_camera_pub_->wait_for_all_acked(timeout);
    if (top_view_pub_->get_subscription_count() > 0) top_view_pub_->wait_for_all_acked(timeout);
    if (robot_pub_->get_subscription_count() > 0) robot_pub_->wait_for_all_acked(timeout);
  }

  void on_imu(const sm::Imu& m) {
    if (imu_pub_->get_subscription_count() > 0) imu_pub_->publish(m);
    imu_frame_pending_ = m.header.frame_id;
    imu_seen_ = true;
    strataslam::ImuSample s;
    s.stamp = stamp_ns(m.header.stamp);
    s.accel =
        Eigen::Vector3d(m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z);
    s.gyro = Eigen::Vector3d(m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z);
    if (!imu_failover_) {
      imu_before_failover_[0] = imu_before_failover_[1];
      imu_before_failover_[1] = s;
      return deliver_imu(s);
    }
    for (const auto& o : imu_failover_->primary(s)) deliver_imu(o);
    say_imu_failover();
  }

  void deliver_imu(const strataslam::ImuSample& s) {
    // Its gyroscope now, for the sweep of a scan held before it; the sample itself after that scan,
    // as it came (ADR-0188).
    if (slam_) slam_->preview_imu(s);
    sweep_hold_.later([this, s] {
      if (slam_) {
        slam_->add_imu(s);
      } else {
        imu_backlog_.push_back(s);
        if (imu_backlog_.size() > 1200) imu_backlog_.pop_front();  // ~6 s at 200 Hz
      }
    });
    const Timestamp common = on_common_clock(s.stamp, cfg_.sensors.imu.time_offset);
    sweep_hold_.imu(common);  // the scans whose sweep it covers
    follow(last_imu_stamp_, common);
    drain_frames(false);
  }

  // The backup IMU (`sensors.imu.backup_topic`, ADR-0196): placed by its TF on the primary once
  // the pipeline has started (the primary's mounting is then known).
  std::unique_ptr<strataslam::ImuFailover> imu_failover_;
  // The primary's last two samples before the failover: it starts knowing the primary's rate.
  std::array<std::optional<strataslam::ImuSample>, 2> imu_before_failover_;
  bool imu_failover_said_ = false;
  void on_imu_backup(const sm::Imu& m) {
    if (!slam_) return;
    strataslam::ImuSample s;
    s.stamp = stamp_ns(m.header.stamp);
    s.accel =
        Eigen::Vector3d(m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z);
    s.gyro = Eigen::Vector3d(m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z);
    if (!imu_failover_) {
      gtsam::Pose3 T_base_backup;
      if (!lookup(m.header.frame_id, &T_base_backup)) return;
      const Eigen::Matrix3d R_bi = ext_.T_base_imu.rotation().matrix();
      const Eigen::Matrix3d R_pb = R_bi.transpose() * T_base_backup.rotation().matrix();
      const Eigen::Vector3d lever =
          R_bi.transpose() * (ext_.T_base_imu.translation() - T_base_backup.translation());
      imu_failover_ = std::make_unique<strataslam::ImuFailover>(R_pb, lever);
      for (const auto& p : imu_before_failover_)
        if (p) imu_failover_->primary(*p);  // delivered already: what it returns is not sent again
      RCLCPP_INFO(
          get_logger(),
          "%s (%s) is the backup of the IMU %s, %.2f m from it: it takes over while the "
          "IMU is silent, frozen or saturated",
          cfg_.sensors.imu.backup_topic.c_str(),
          m.header.frame_id.empty() ? cfg_.robot.base_frame.c_str() : m.header.frame_id.c_str(),
          cfg_.sensors.imu.topic.c_str(), lever.norm());
    }
    for (const auto& o : imu_failover_->backup(s)) deliver_imu(o);
    say_imu_failover();
  }
  void say_imu_failover() {
    if (imu_failover_->on_backup() == imu_failover_said_) return;
    imu_failover_said_ = imu_failover_->on_backup();
    const auto& g = imu_failover_->gyro_offset();
    const auto& a = imu_failover_->accel_offset();
    const double turned = imu_failover_->turned_from_tf_deg();
    if (imu_failover_said_) {
      RCLCPP_WARN(get_logger(),
                  "the IMU %s is %s: its samples come from %s as it would have read them "
                  "(offsets %s: gyroscope %.4f rad/s, accelerometer %.3f m/s^2%s)",
                  cfg_.sensors.imu.topic.c_str(), imu_failover_->reason().c_str(),
                  cfg_.sensors.imu.backup_topic.c_str(),
                  imu_failover_->offsets_learned() ? "learned" : "not learned yet", g.norm(),
                  a.norm(),
                  turned > 0.0 ? strataslam::strprintf("; its axes against the IMU's as their "
                                                       "readings show them, %.0f deg from the TF",
                                                       turned)
                                     .c_str()
                               : "");
      if (imu_failover_->backup_slow() && cfg_.sensors.imu.floor_changes)
        RCLCPP_WARN(get_logger(),
                    "%s comes at %.0f Hz: an elevator ride it measures alone may be missed or "
                    "mismeasured (%.0f Hz or more for it, or a barometer)",
                    cfg_.sensors.imu.backup_topic.c_str(), imu_failover_->backup_rate(),
                    strataslam::ImuFailover::kRideRate);
    } else {
      RCLCPP_INFO(get_logger(), "the IMU %s is back: its samples lead again",
                  cfg_.sensors.imu.topic.c_str());
    }
  }

  /// A disabled IMU's messages, read to say once whether the TF's base points its z where the IMU's
  /// gravity says up: without the IMU the map's up is the TF's, and a z-down base_link drew the map
  /// upside down with nothing said (NTU VIRAL, its VN100's FRD frame as the base). The mean of the
  /// first samples near gravity in size, a robot at rest or moving gently; not checked without the
  /// IMU's TF.
  void check_tf_up(const sm::Imu& m) {
    if (tf_up_checked_) return;
    const Eigen::Vector3d a(m.linear_acceleration.x, m.linear_acceleration.y,
                            m.linear_acceleration.z);
    if (!a.allFinite() || std::abs(a.norm() - strataslam::kStandardGravity) > 1.0) return;
    tf_up_sum_ += a;
    if (++tf_up_n_ < kTfUpSamples) return;
    tf_up_checked_ = true;
    const std::string& base = cfg_.robot.base_frame;
    const std::string& frame = m.header.frame_id;
    Eigen::Matrix3d R = Eigen::Matrix3d::Identity();
    if (!frame.empty() && frame != base) {
      if (!tf_buffer_->canTransform(base, frame, tf2::TimePointZero)) return;
      R = to_pose(tf_buffer_->lookupTransform(base, frame, tf2::TimePointZero).transform)
              .rotation()
              .matrix();
    }
    const double deg = strataslam::imu_up_from_base_z_deg(R, tf_up_sum_ / tf_up_n_);
    if (deg > 90.0)
      RCLCPP_WARN(get_logger(),
                  "sensors.imu is disabled, but its messages on %s put up %.0f deg from %s's z by "
                  "the TF: without the IMU the map's up is the TF's, and the map is drawn upside "
                  "down. %s must have z up (REP 103); or the IMU gives gravity with the opposite "
                  "sign",
                  cfg_.sensors.imu.topic.c_str(), deg, base.c_str(), base.c_str());
  }

  /// The fixed base station: kept until the pipeline starts, then given to it with every sample.
  void on_baro_reference(const sm::FluidPressure& m) {
    const strataslam::BaroSample b{stamp_ns(m.header.stamp), m.fluid_pressure};
    last_baro_reference_ = b;
    if (slam_) slam_->add_baro_reference(b);
  }

  /// A GNSS fix: its antenna's place on the robot from TF (the fix's frame against the base, looked
  /// up once per frame; the base itself, said once, when TF has none), kept by the pipeline to
  /// place the map on the Earth at each save (ADR-0191). Before the pipeline starts there is no
  /// trajectory to place it on.
  void on_gnss(const sm::NavSatFix& m) {
    strataslam::GnssFix f;
    f.stamp = stamp_ns(m.header.stamp);
    f.latitude_deg = m.latitude;
    f.longitude_deg = m.longitude;
    f.altitude_m = m.altitude;
    f.status = static_cast<strataslam::GnssFix::Status>(std::clamp<int>(m.status.status, -1, 2));
    f.covariance_known = m.position_covariance_type != sm::NavSatFix::COVARIANCE_TYPE_UNKNOWN;
    for (int r = 0; r < 3; ++r)
      for (int c = 0; c < 3; ++c) f.covariance(r, c) = m.position_covariance[3 * r + c];
    f.antenna = gnss_antenna(m.header.frame_id);
    sweep_hold_.later([this, f] {  // after a scan held before it (ADR-0188)
      if (slam_) slam_->add_gnss(f);
    });
  }

  Eigen::Vector3d gnss_antenna(const std::string& frame) {
    const std::string& base = cfg_.robot.base_frame;
    if (frame.empty() || frame == base) return Eigen::Vector3d::Zero();
    const auto known = gnss_antenna_.find(frame);
    if (known != gnss_antenna_.end()) return known->second;
    try {
      if (tf_buffer_->canTransform(base, frame, tf2::TimePointZero)) {
        const Eigen::Vector3d t =
            to_pose(tf_buffer_->lookupTransform(base, frame, tf2::TimePointZero).transform)
                .translation();
        RCLCPP_INFO(get_logger(), "gnss: antenna %s at (%.3f, %.3f, %.3f) m in %s", frame.c_str(),
                    t.x(), t.y(), t.z(), base.c_str());
        return gnss_antenna_[frame] = t;
      }
    } catch (const tf2::TransformException&) {
    }
    if (!gnss_antenna_warned_) {
      gnss_antenna_warned_ = true;
      RCLCPP_WARN(get_logger(),
                  "gnss: no TF from %s to the fix's frame %s yet: its fixes are taken at %s's "
                  "origin until there is",
                  base.c_str(), frame.c_str(), base.c_str());
    }
    return Eigen::Vector3d::Zero();
  }

  void on_baro(const sm::FluidPressure& m) {
    const strataslam::BaroSample b{stamp_ns(m.header.stamp), m.fluid_pressure};
    sweep_hold_.later([this, b] {  // after a scan held before it (ADR-0188)
      if (slam_) {
        slam_->add_baro(b);
      } else {
        baro_backlog_.push_back(b);
        if (baro_backlog_.size() > 400) baro_backlog_.pop_front();
      }
    });
  }

  static bool depth_to_meters(const sm::Image& img, strataslam::DepthImage* out) {
    out->width = static_cast<int>(img.width);
    out->height = static_cast<int>(img.height);
    const size_t n = static_cast<size_t>(img.width) * img.height;
    out->meters.assign(n, 0.f);
    if (img.encoding == "32FC1") {
      if (img.data.size() < n * 4) return false;
      for (size_t i = 0; i < n; ++i) {
        float v;
        std::memcpy(&v, &img.data[i * 4], 4);
        out->meters[i] = std::isfinite(v) ? v : 0.f;
      }
      return true;
    }
    if (img.encoding == "16UC1") {
      if (img.data.size() < n * 2) return false;
      for (size_t i = 0; i < n; ++i) {
        uint16_t v;
        std::memcpy(&v, &img.data[i * 2], 2);
        out->meters[i] = v * 0.001f;
      }
      return true;
    }
    return false;
  }

  bool fill_frame(const sm::Image& depth, const sm::CameraInfo& info, strataslam::RgbdFrame* f,
                  size_t camera = 0) {
    const std::string info_topic = camera_topics(camera).info_topic;
    f->stamp = stamp_ns(depth.header.stamp);
    f->K.fx = info.k[0];
    f->K.fy = info.k[4];
    f->K.cx = info.k[2];
    f->K.cy = info.k[5];
    f->K.width = static_cast<int>(info.width);
    f->K.height = static_cast<int>(info.height);
    if (!(f->K.fx > 0) ||
        !(f->K.fy > 0)) {  // NaN or zero: some drivers publish a depth camera_info without K
      RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 5000,
          "camera_info on %s has no valid K (fx=%g): frames dropped; use the colour camera_info",
          info_topic.c_str(), f->K.fx);
      return false;
    }
    // The image is taken as rectified (audit FUS-11): a camera_info with distortion is a raw
    // image's, whose rays are off by tens of pixels at its edges.
    if (!distortion_warned_.count(camera) &&
        std::any_of(info.d.begin(), info.d.end(), [](double d) { return std::abs(d) > 1e-6; })) {
      distortion_warned_.insert(camera);
      std::string d;
      for (size_t i = 0; i < std::min<size_t>(info.d.size(), 5); ++i)
        d += (i ? ", " : "") + strataslam::strprintf("%g", info.d[i]);
      RCLCPP_WARN(get_logger(),
                  "camera_info on %s has distortion (%s: %s): the images are taken as rectified; "
                  "use the camera's rectified topics (image_rect, aligned depth), or the "
                  "features are off at the edges",
                  info_topic.c_str(), info.distortion_model.c_str(), d.c_str());
    }
    if (!depth_to_meters(depth, &f->depth)) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                           "unsupported depth encoding '%s' (need 16UC1 or 32FC1)",
                           depth.encoding.c_str());
      return false;
    }
    if (f->depth.width != f->K.width || f->depth.height != f->K.height) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                           "depth %dx%d and camera_info %dx%d: frames dropped (the depth must be "
                           "registered to the camera whose camera_info is given)",
                           f->depth.width, f->depth.height, f->K.width, f->K.height);
      return false;
    }
    return true;
  }

  void on_features(const sm::Image::ConstSharedPtr& depth,
                   const strataslam_msgs::msg::FeatureFrame::ConstSharedPtr& feat,
                   const sm::CameraInfo::ConstSharedPtr& info) {
    camera_frame_pending_ = depth->header.frame_id;
    if (!ensure_system(depth->header.frame_id, lidar_frame_pending_, imu_frame_pending_)) return;
    strataslam::RgbdFrame f;
    if (!fill_frame(*depth, *info, &f)) return;
    const size_t n = std::min({feat->u.size(), feat->v.size(), feat->response.size(),
                               feat->descriptors.size() / strataslam::kDescriptorBytes});
    for (size_t i = 0; i < n; ++i) {
      strataslam::RgbKeypoint k;
      k.u = feat->u[i];
      k.v = feat->v[i];
      k.response = feat->response[i];
      std::memcpy(k.descriptor.data(), &feat->descriptors[i * strataslam::kDescriptorBytes],
                  strataslam::kDescriptorBytes);
      f.keypoints.push_back(k);
    }
    process_rgbd(f, nullptr);
  }

  void on_rgb(const sm::Image::ConstSharedPtr& depth, const sm::Image::ConstSharedPtr& rgb,
              const sm::CameraInfo::ConstSharedPtr& info, size_t camera) {
    if (camera > 0) return on_extra_image(depth, rgb, info, camera);
    camera_frame_pending_ = depth->header.frame_id;
    if (!ensure_system(depth->header.frame_id, lidar_frame_pending_, imu_frame_pending_)) return;
    if (rig_) return add_to_rig(depth, rgb, info, 0);
    strataslam::RgbdFrame f;
    if (!fill_frame(*depth, *info, &f) || !read_image(*rgb, &f, *orb_)) return;
    process_rgbd(f, rgb.get());
  }

  /// The keypoints of a colour image, and its colours if the map takes them, into the frame of its
  /// depth. False when it cannot be used (said).
  bool read_image(const sm::Image& rgb, strataslam::RgbdFrame* out,
                  strataslam::FeatureExtractor& extractor) {
    strataslam::RgbdFrame& f = *out;
    // A keypoint's depth is read at its own pixel: colour and depth of one size, one aligned to the
    // other (audit FUS-11: a larger colour image read the depth at pixels not its own).
    if (static_cast<int>(rgb.width) != f.depth.width ||
        static_cast<int>(rgb.height) != f.depth.height) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                           "colour image %ux%u and depth %dx%d: frames dropped (use the depth "
                           "aligned to the colour image, at its resolution)",
                           rgb.width, rgb.height, f.depth.width, f.depth.height);
      return false;
    }
    strataslam::GrayImage g;
    g.width = static_cast<int>(rgb.width);
    g.height = static_cast<int>(rgb.height);
    g.data.resize(static_cast<size_t>(g.width) * g.height);
    const auto layout = color_layout(rgb.encoding);
    if (!layout || rgb.step < rgb.width * static_cast<uint32_t>(layout->channels) ||
        rgb.data.size() < static_cast<size_t>(rgb.step) * rgb.height) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                           "unsupported color image '%s' (mono8, rgb8, bgr8, rgba8, bgra8)",
                           rgb.encoding.c_str());
      return false;
    }
    const bool mono = layout->channels == 1;
    // The pixel at (row, column): rows are `step` bytes apart (a driver may pad them).
    const auto px = [&](size_t i) {
      return &rgb.data[(i / g.width) * rgb.step + (i % g.width) * layout->channels];
    };
    for (size_t i = 0; i < g.data.size(); ++i) {
      const uint8_t* p = px(i);
      g.data[i] = mono ? p[0]
                       : static_cast<uint8_t>(0.299 * p[layout->r] + 0.587 * p[layout->g] +
                                              0.114 * p[layout->b]);
    }
    // Only keypoints with a depth can become landmarks of the RGB-D tracker: detect them there.
    const auto with_depth = strataslam::valid_depth_mask(f.depth, cfg_.sensors.camera.depth_min,
                                                         cfg_.sensors.camera.depth_max);
    f.keypoints = extractor.extract(g, &with_depth);
    if (!mono && cfg_.fusion.colorize_cloud) {
      f.rgb.width = g.width;
      f.rgb.height = g.height;
      f.rgb.data.resize(g.data.size() * 3);
      for (size_t i = 0; i < g.data.size(); ++i) {
        const uint8_t* p = px(i);
        f.rgb.data[3 * i] = p[layout->r];
        f.rgb.data[3 * i + 1] = p[layout->g];
        f.rgb.data[3 * i + 2] = p[layout->b];
      }
    }
    return true;
  }

  // More RGB-D cameras (`sensors.camera.extra_cameras`, ADR-0242): each image with those the others
  // took at about its time, and all of them to the pipeline as one frame.
  struct ExtraCamera {
    strataslam::CameraTopics topics;
    message_filters::Subscriber<sm::Image> depth_sub, rgb_sub;
    message_filters::Subscriber<sm::CameraInfo> info_sub;
    std::unique_ptr<message_filters::Synchronizer<
        message_filters::sync_policies::ApproximateTime<sm::Image, sm::Image, sm::CameraInfo>>>
        sync;
    std::function<void(const sm::Image::ConstSharedPtr&, const sm::Image::ConstSharedPtr&,
                       const sm::CameraInfo::ConstSharedPtr&)>
        synced;
    // message_filters takes a bound member function, not a lambda.
    void on_synced(const sm::Image::ConstSharedPtr& depth, const sm::Image::ConstSharedPtr& rgb,
                   const sm::CameraInfo::ConstSharedPtr& info) {
      synced(depth, rgb, info);
    }
    bool placed = false;
    bool apart_said = false;
  };
  std::vector<std::unique_ptr<ExtraCamera>> extra_cameras_;
  std::unique_ptr<strataslam::CameraRig> rig_;
  std::vector<std::unique_ptr<strataslam::FeatureExtractor>> rig_extractors_;  ///< one per camera
  /// The messages of the frames the rig holds: their keypoints are found when it gives them.
  std::map<const strataslam::RgbdFrame*,
           std::pair<std::shared_ptr<const strataslam::RgbdFrame>, sm::Image::ConstSharedPtr>>
      rig_images_;
  bool rig_silent_said_ = false;

  /// The topics of a camera: 0 the primary's, i + 1 the i-th extra's.
  strataslam::CameraTopics camera_topics(size_t camera) const {
    const auto& c = cfg_.sensors.camera;
    if (camera > 0) return c.extra_cameras.at(camera - 1);
    return {c.rgb_topic, c.depth_topic, c.info_topic};
  }
  /// The first camera of the profile with this topic, if any.
  std::optional<size_t> camera_index(const std::string& topic,
                                     std::string strataslam::CameraTopics::*which) const {
    if (!cfg_.sensors.camera.enabled) return std::nullopt;
    for (size_t c = 0; c <= cfg_.sensors.camera.extra_cameras.size(); ++c)
      if (camera_topics(c).*which == topic) return c;
    return std::nullopt;
  }

  void start_rig() {
    auto& c = cfg_.sensors.camera;
    if (!c.enabled || c.extra_cameras.empty()) return;
    if (!features_topic_.empty()) {
      // Their descriptors would not compare with the primary's.
      RCLCPP_WARN(get_logger(),
                  "sensors.camera.extra_cameras: not used, the keypoints come from %s, of the "
                  "first camera alone",
                  features_topic_.c_str());
      c.extra_cameras.clear();
      return;
    }
    rig_ = std::make_unique<strataslam::CameraRig>(c.extra_cameras.size());
    for (const auto& t : c.extra_cameras) {
      extra_cameras_.push_back(std::make_unique<ExtraCamera>());
      extra_cameras_.back()->topics = t;
    }
    for (size_t i = 0; i <= c.extra_cameras.size(); ++i)
      rig_extractors_.push_back(strataslam::make_orb_extractor(c.max_features));
  }

  void on_extra_image(const sm::Image::ConstSharedPtr& depth, const sm::Image::ConstSharedPtr& rgb,
                      const sm::CameraInfo::ConstSharedPtr& info, size_t camera) {
    if (!slam_ || !rig_) return;  // the primary starts the pipeline
    ExtraCamera& e = *extra_cameras_.at(camera - 1);
    if (!e.placed) {
      const std::string& frame = depth->header.frame_id;
      if (frame.empty()) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                             "%s: its images carry no frame_id, the camera cannot be placed on the "
                             "robot: dropped. Set the driver's frame_id and its TF",
                             e.topics.depth_topic.c_str());
        return;
      }
      gtsam::Pose3 T;
      if (!lookup(frame, &T)) return;
      e.placed = true;
      ext_.T_base_extra_cameras.resize(extra_cameras_.size());
      ext_.T_base_extra_cameras[camera - 1] = T;
      slam_->place_extra_camera(camera - 1, T);
      RCLCPP_INFO(get_logger(), "%s (%s) joins the camera %s, %.2f m from it and turned %.0f deg",
                  e.topics.depth_topic.c_str(), frame.c_str(),
                  cfg_.sensors.camera.depth_topic.c_str(),
                  (T.translation() - ext_.T_base_camera.translation()).norm(),
                  gtsam::Rot3::Logmap(ext_.T_base_camera.rotation().between(T.rotation())).norm() *
                      180.0 / M_PI);
    }
    add_to_rig(depth, rgb, info, camera);
  }

  void add_to_rig(const sm::Image::ConstSharedPtr& depth, const sm::Image::ConstSharedPtr& rgb,
                  const sm::CameraInfo::ConstSharedPtr& info, size_t camera) {
    auto f = std::make_shared<strataslam::RgbdFrame>();
    if (!fill_frame(*depth, *info, f.get(), camera)) return;
    rig_images_[f.get()] = {f, rgb};
    for (const auto& r : rig_->add(camera, f)) process_rig(r);
    // Those that joined no frame.
    for (auto it = rig_images_.begin(); it != rig_images_.end();)
      it = it->second.first->stamp + strataslam::CameraRig::kLive < f->stamp ? rig_images_.erase(it)
                                                                             : std::next(it);
    say_rig();
  }
  void flush_rig() {
    if (!rig_ || !slam_) return;
    for (const auto& r : rig_->flush()) process_rig(r);
  }

  /// The keypoints of each camera's image, at the same time in a thread each, and the frame.
  void process_rig(const strataslam::RigFrame& given) {
    std::vector<std::shared_ptr<strataslam::RgbdFrame>> frames;
    std::vector<sm::Image::ConstSharedPtr> images;
    for (const auto& v : given.views) {
      const auto it = rig_images_.find(v.frame.get());
      images.push_back(it != rig_images_.end() ? it->second.second : nullptr);
      if (it != rig_images_.end()) rig_images_.erase(it);
      frames.push_back(std::make_shared<strataslam::RgbdFrame>(*v.frame));
    }
    std::vector<char> good(frames.size(), 0);
    const auto read = [&](size_t i) {
      good[i] = images[i] &&
                read_image(*images[i], frames[i].get(), *rig_extractors_[given.views[i].camera]);
    };
    if (cfg_.runtime.threads == 1) {
      for (size_t i = 0; i < frames.size(); ++i) read(i);
    } else {
      std::vector<std::future<void>> others;
      for (size_t i = 1; i < frames.size(); ++i)
        others.push_back(std::async(std::launch::async, read, i));
      read(0);
      for (auto& o : others) o.get();
    }
    strataslam::RigFrame rig;
    const sm::Image* shown = nullptr;
    for (size_t i = 0; i < frames.size(); ++i) {
      if (!good[i]) continue;
      if (rig.views.empty()) {
        shown = images[i].get();
        camera_frame_pending_ = images[i]->header.frame_id;
      }
      rig.views.push_back({given.views[i].camera, frames[i]});
    }
    if (rig.views.empty()) return;
    timed([&] { slam_->add_rig(rig); });
    publish_state(rig.stamp());
    publish_camera_view(*rig.views.front().frame, shown);
    if (depth_cloud_pub_->get_subscription_count() == 0 ||
        std::chrono::steady_clock::now() < next_depth_pub_)
      return;
    std::vector<Eigen::Vector3f> all;  // in the base
    for (const auto& v : rig.views)
      for (const auto& p : strataslam::depth_to_cloud(v.frame->depth, v.frame->K, 4, depth_range()))
        all.push_back(ext_.camera(v.camera).transformFrom(p.cast<double>().eval()).cast<float>());
    publish_live(*depth_cloud_pub_, all, gtsam::Pose3(), rig.stamp(), next_depth_pub_);
  }
  strataslam::BackprojectionConfig depth_range() const {
    strataslam::BackprojectionConfig bp;
    bp.depth_min = cfg_.sensors.camera.depth_min;
    bp.depth_max = cfg_.sensors.camera.depth_max;
    return bp;
  }

  /// The extras leading, the primary back, and a camera whose images join none: said once each
  /// time.
  void say_rig() {
    if (rig_->primary_silent() != rig_silent_said_) {
      rig_silent_said_ = rig_->primary_silent();
      if (rig_silent_said_)
        RCLCPP_WARN(get_logger(),
                    "the camera %s is silent: sensors.camera.extra_cameras go on without it",
                    cfg_.sensors.camera.depth_topic.c_str());
      else
        RCLCPP_INFO(get_logger(), "the camera %s is back: it leads again",
                    cfg_.sensors.camera.depth_topic.c_str());
    }
    constexpr size_t kNone = 60;  // images: seconds of any camera
    for (size_t i = 0; i < extra_cameras_.size(); ++i) {
      ExtraCamera& e = *extra_cameras_[i];
      if (e.apart_said || rig_->joined(i) > 0 || rig_->left_out(i) < kNone) continue;
      e.apart_said = true;
      RCLCPP_WARN(get_logger(),
                  "%s: none of its %zu images came within half a period of the others': it is not "
                  "used (another clock?)",
                  e.topics.depth_topic.c_str(), rig_->left_out(i));
    }
  }

  /// `rgb`: the colour image the keypoints come from (null with feature-frame input), for the live
  /// view.
  void process_rgbd(const strataslam::RgbdFrame& f, const sm::Image* rgb) {
    timed([&] { slam_->add_rgbd(f); });
    publish_state(f.stamp);
    publish_camera_view(f, rgb);
    if (depth_cloud_pub_->get_subscription_count() > 0 &&
        std::chrono::steady_clock::now() >= next_depth_pub_) {
      publish_live(*depth_cloud_pub_, strataslam::depth_to_cloud(f.depth, f.K, 4, depth_range()),
                   ext_.T_base_camera, f.stamp, next_depth_pub_);
    }
  }

  /// The image, the depth and the keypoints of a camera frame with what the tracking did with each
  /// one (strataslam_msgs/CameraView), reduced to at most kViewWidth pixels wide: at most
  /// kViewPeriod apart (wall clock), and only when someone listens.
  void publish_camera_view(const strataslam::RgbdFrame& f, const sm::Image* rgb) {
    using strataslam_msgs::msg::CameraView;
    constexpr auto kViewPeriod = std::chrono::milliseconds(200);
    constexpr int kViewWidth = 320;
    const auto now = std::chrono::steady_clock::now();
    const bool want_view = camera_view_pub_->get_subscription_count() > 0;
    const bool want_keypoints = keypoints_image_pub_->get_subscription_count() > 0;
    const bool want_depth = depth_used_pub_->get_subscription_count() > 0;
    if ((!want_view && !want_keypoints && !want_depth) || now < next_camera_view_) return;
    next_camera_view_ = now + kViewPeriod;
    const int step = std::max(1, (f.depth.width + kViewWidth - 1) / kViewWidth);
    CameraView v;
    v.header.stamp = rclcpp::Time(f.stamp, RCL_ROS_TIME);
    v.header.frame_id = camera_frame_pending_;
    const auto& cam = cfg_.sensors.camera;
    v.depth.width = static_cast<uint32_t>(f.depth.width / step);
    v.depth.height = static_cast<uint32_t>(f.depth.height / step);
    // Millimetres in 16 bits: the view stays under the 512 KB of a Fast DDS shared-memory segment
    // (a 320 x 240 view with its depth in 32-bit metres took 537 KB, went by UDP in fragments, and
    // as a best-effort message was lost whole whenever one was: the live view's camera froze).
    v.depth.encoding = "16UC1";
    v.depth.step = v.depth.width * 2;
    v.depth.data.resize(static_cast<size_t>(v.depth.step) * v.depth.height);
    for (uint32_t r = 0; r < v.depth.height; ++r) {
      for (uint32_t c = 0; c < v.depth.width; ++c) {
        const float z = f.depth.meters[static_cast<size_t>(r * step) * f.depth.width + c * step];
        const uint16_t mm = (z >= cam.depth_min && z <= cam.depth_max)
                                ? static_cast<uint16_t>(std::min(65535.f, std::round(z * 1000.f)))
                                : 0;
        std::memcpy(&v.depth.data[(static_cast<size_t>(r) * v.depth.width + c) * 2], &mm, 2);
      }
    }
    const auto layout = rgb ? color_layout(rgb->encoding) : std::nullopt;
    if (layout && static_cast<int>(rgb->width) == f.depth.width &&
        static_cast<int>(rgb->height) == f.depth.height) {
      const int ch = layout->channels == 1 ? 1 : 3;
      v.image.width = v.depth.width;
      v.image.height = v.depth.height;
      v.image.encoding = ch == 1 ? "mono8" : "rgb8";
      v.image.step = v.image.width * ch;
      v.image.data.resize(static_cast<size_t>(v.image.step) * v.image.height);
      const int rgb_offsets[3] = {layout->r, layout->g, layout->b};
      for (uint32_t r = 0; r < v.image.height; ++r) {
        const uint8_t* src = &rgb->data[static_cast<size_t>(r * step) * rgb->step];
        uint8_t* dst = &v.image.data[static_cast<size_t>(r) * v.image.step];
        for (uint32_t c = 0; c < v.image.width; ++c)
          for (int k = 0; k < ch; ++k)
            dst[c * ch + k] = src[c * step * layout->channels + rgb_offsets[k]];
      }
    }
    // Without camera tracking (LiDAR odometry) the keypoints only serve loop closures.
    const auto use = slam_->keypoint_use();
    for (size_t i = 0; i < f.keypoints.size(); ++i) {
      v.u.push_back(f.keypoints[i].u / static_cast<float>(step));
      v.v.push_back(f.keypoints[i].v / static_cast<float>(step));
      uint8_t kind = use ? CameraView::UNMATCHED : CameraView::NOT_TRACKED;
      if (use && use->size() == f.keypoints.size()) {
        kind = (*use)[i] == strataslam::KeypointUse::Inlier     ? CameraView::INLIER
               : (*use)[i] == strataslam::KeypointUse::Rejected ? CameraView::REJECTED
                                                                : CameraView::UNMATCHED;
      }
      v.use.push_back(kind);
    }
    if (want_keypoints) keypoints_image_pub_->publish(views::keypoints_image(v));
    if (want_depth) {
      v.depth.header = v.header;
      depth_used_pub_->publish(v.depth);
    }
    if (want_view) camera_view_pub_->publish(v);
  }

  /// The points a sensor sees now, moved to the odometry frame with the pose just estimated: at
  /// most kLivePeriod apart (wall clock) and kLiveMaxPoints per message, and only when someone
  /// listens.
  void publish_live(rclcpp::Publisher<sm::PointCloud2>& pub,
                    const std::vector<Eigen::Vector3f>& pts, const gtsam::Pose3& T_base_sensor,
                    Timestamp stamp, std::chrono::steady_clock::time_point& next) {
    constexpr auto kLivePeriod = std::chrono::milliseconds(100);
    constexpr size_t kLiveMaxPoints = 20000;
    const auto now = std::chrono::steady_clock::now();
    if (pts.empty() || pub.get_subscription_count() == 0 || now < next) return;
    const auto pose = slam_->current_pose_odom();
    if (!pose || !pose->matrix().allFinite()) return;
    next = now + kLivePeriod;
    const gtsam::Pose3 T_odom_sensor = *pose * T_base_sensor;
    const Eigen::Matrix3f R = T_odom_sensor.rotation().matrix().cast<float>();
    const Eigen::Vector3f tr = T_odom_sensor.translation().cast<float>();
    const size_t step = (pts.size() + kLiveMaxPoints - 1) / kLiveMaxPoints;
    std::vector<Eigen::Vector3f> out;
    out.reserve(pts.size() / step + 1);
    for (size_t i = 0; i < pts.size(); i += step) out.push_back(R * pts[i] + tr);
    pub.publish(xyz_cloud(out, slam_odom_frame(), rclcpp::Time(stamp, RCL_ROS_TIME)));
  }

  /// The frame of the SLAM's own odometry: `odom`, or `strataslam_odom` where `odom` is the
  /// robot's or another node's.
  std::string slam_odom_frame() const {
    const bool robots = robot_odom_tf_ && *robot_odom_tf_;
    return robots || !cfg_.output.publish_tf ? std::string("strataslam_odom")
                                             : cfg_.robot.odom_frame;
  }

  size_t lidar_received_ = 0;
  std::set<size_t> distortion_warned_;  ///< cameras whose camera_info with distortion was said
  /// What a LiDAR topic's clouds have said: their per-point times' convention, why they were not
  /// used, the malformed ones dropped.
  struct CloudLog {
    bool times_logged = false;
    std::string times_problem;
    size_t malformed = 0;
  };
  CloudLog lidar_log_;
  void on_lidar(const sm::PointCloud2& m) {
    ++lidar_received_;
    lidar_frame_pending_ = m.header.frame_id;
    if (!ensure_system(camera_frame_pending_, m.header.frame_id, imu_frame_pending_)) return;
    auto scan = read_cloud(m, cfg_.sensors.lidar.topic, lidar_log_);
    if (!scan) return;
    if (!merger_) return process_scan(*scan);
    for (const auto& s : merger_->primary(*scan)) process_scan(s);
    say_merger();
  }

  /// A PointCloud2 as a sweep: its points, intensities and per-point times; none if malformed.
  std::optional<strataslam::LidarScan> read_cloud(const sm::PointCloud2& m,
                                                  const std::string& topic, CloudLog& log) {
    const sm::PointField *fx = nullptr, *fy = nullptr, *fz = nullptr, *ft = nullptr, *fi = nullptr;
    for (const auto& f : m.fields) {
      if (f.name == "intensity")  // kept with the map's points (ADR-0193)
        fi = &f;
      else if (f.name == "x")
        fx = &f;
      else if (f.name == "y")
        fy = &f;
      else if (f.name == "z")
        fz = &f;
      else if (f.name == "t" || f.name == "time" || f.name == "timestamp")
        ft = &f;
    }
    if (!fx || !fy || !fz) return std::nullopt;
    // An intensity that cannot be read is left out, the scan is not.
    if (fi && !cloud_layout_error(m, {fi}).empty()) fi = nullptr;
    if (const std::string err = cloud_layout_error(m, {fx, fy, fz, ft}); !err.empty()) {
      ++log.malformed;
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                           "dropping malformed PointCloud2 on %s (%zu so far): %s", topic.c_str(),
                           log.malformed, err.c_str());
      return std::nullopt;
    }
    strataslam::LidarScan scan;
    scan.stamp = stamp_ns(m.header.stamp);
    const size_t n = static_cast<size_t>(m.width) * m.height;
    const bool integer_times =
        ft && ft->datatype != sm::PointField::FLOAT32 && ft->datatype != sm::PointField::FLOAT64;
    const size_t row = m.height > 1 ? m.row_step : static_cast<size_t>(m.width) * m.point_step;
    scan.points.reserve(n);
    std::vector<double> times;
    for (size_t i = 0; i < n; ++i) {
      const uint8_t* p = m.data.data() + (i / m.width) * row + (i % m.width) * m.point_step;
      const Eigen::Vector3f pt(static_cast<float>(read_field(p, *fx)),
                               static_cast<float>(read_field(p, *fy)),
                               static_cast<float>(read_field(p, *fz)));
      if (!pt.allFinite()) continue;
      scan.points.push_back(pt);
      if (ft) times.push_back(read_field(p, *ft));
      if (fi) scan.intensities.push_back(static_cast<float>(read_field(p, *fi)));
    }
    if (ft && !times.empty()) {
      // The driver's convention, from the times themselves (audit FUS-10): their unit, and whether
      // they count from the stamp (before it, for a sweep stamped at its end) or on a clock.
      auto st = strataslam::sweep_times(times, integer_times, scan.stamp);
      if (!st.problem.empty()) {
        if (st.problem != log.times_problem)
          RCLCPP_WARN(get_logger(),
                      "%s: the per-point times (field '%s') are not used, the sweep is not "
                      "deskewed: %s",
                      topic.c_str(), ft->name.c_str(), st.problem.c_str());
        log.times_problem = st.problem;
      } else {
        if (!log.times_logged && !st.offsets_s.empty() && st.offsets_s.size() == times.size()) {
          log.times_logged = true;
          const double sweep_ms = 1e3 * *std::max_element(st.offsets_s.begin(), st.offsets_s.end());
          RCLCPP_INFO(get_logger(),
                      "%s: per-point times (field '%s') in %s %s, a sweep of %.1f ms starting "
                      "%.1f ms from the message's stamp",
                      topic.c_str(), ft->name.c_str(),
                      st.unit_s == 1.0    ? "s"
                      : st.unit_s == 1e-6 ? "us"
                                          : "ns",
                      st.absolute ? "on a clock" : "from the stamp", sweep_ms,
                      1e-6 * static_cast<double>(st.start - scan.stamp));
        }
        log.times_problem.clear();
        scan.stamp = st.start;
        scan.time_offsets_s = std::move(st.offsets_s);
      }
    }
    return scan;
  }

  void start_merger() {
    merger_ = std::make_unique<strataslam::LidarMerger>(cfg_.sensors.lidar.extra_topics.size());
    extra_logs_.assign(cfg_.sensors.lidar.extra_topics.size(), CloudLog{});
  }
  /// The sweeps the merger holds (the end of a bag).
  void flush_merger() {
    if (!merger_ || !slam_) return;
    for (const auto& s : merger_->flush()) process_scan(s);
  }

  void process_scan(const strataslam::LidarScan& scan) {
    timed([&] { slam_->add_lidar(scan); });
    publish_state(scan.stamp);
    publish_live(*scan_pub_, scan.points, ext_.T_base_lidar, scan.stamp, next_scan_pub_);
  }

  // More 3D LiDARs (`sensors.lidar.extra_topics`, ADR-0195): each sweep in the primary's frame, by
  // TF, merged into the primary's sweeps; leading while the primary is silent.
  std::unique_ptr<strataslam::LidarMerger> merger_;
  std::vector<CloudLog> extra_logs_;
  std::vector<rclcpp::Subscription<sm::PointCloud2>::SharedPtr> extra_subs_;
  std::map<std::string, gtsam::Pose3> T_lidar_extra_;  ///< by frame
  bool merger_silent_said_ = false;
  size_t merger_late_said_ = 0;
  size_t merger_overtaken_said_ = 0;

  /// An extra LiDAR's message: in order with the primary's (after the scans the gyroscope holds,
  /// with the frames that wait for the wheel odometry), so that the primary is not taken as silent
  /// while its sweeps wait.
  std::optional<size_t> extra_index(const std::string& topic) const {
    if (!merger_) return std::nullopt;
    const auto& x = cfg_.sensors.lidar.extra_topics;
    const auto it = std::find(x.begin(), x.end(), topic);
    if (it == x.end()) return std::nullopt;
    return static_cast<size_t>(it - x.begin());
  }

  void dispatch_extra(size_t i, sm::PointCloud2::ConstSharedPtr m) {
    auto go = [this, i, m] { guard("lidar", [&] { on_extra_lidar(i, *m); }); };
    auto queued = [this, m, go] {
      if (lidar_waits())
        queue_frame(stamp_ns(m->header.stamp), cfg_.sensors.lidar.time_offset, go);
      else
        go();
    };
    if (strataslam::resolve_modes(cfg_).gyro_deskew)
      sweep_hold_.later(queued);
    else
      queued();
  }

  void on_extra_lidar(size_t i, const sm::PointCloud2& m) {
    // The primary starts the pipeline: its frame is where the others' points go.
    if (!slam_ || !merger_ || i >= extra_logs_.size()) return;
    const std::string& topic = cfg_.sensors.lidar.extra_topics[i];
    auto scan = read_cloud(m, topic, extra_logs_[i]);
    if (!scan) return;
    const std::string& frame = m.header.frame_id;
    auto it = T_lidar_extra_.find(frame);
    if (it == T_lidar_extra_.end()) {
      gtsam::Pose3 T_base_extra;
      if (frame.empty()) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                             "%s: its clouds carry no frame_id, they cannot be placed on the "
                             "primary LiDAR's: dropped. Set the driver's frame_id and its TF",
                             topic.c_str());
        return;
      }
      if (!lookup(frame, &T_base_extra)) return;
      it = T_lidar_extra_.emplace(frame, ext_.T_base_lidar.inverse() * T_base_extra).first;
      RCLCPP_INFO(get_logger(), "%s (%s) joins the LiDAR %s, %.2f m from it", topic.c_str(),
                  frame.c_str(), cfg_.sensors.lidar.topic.c_str(), it->second.translation().norm());
    }
    // Its own range first: the robot's body is near it, not near the primary.
    const Eigen::Matrix3f R = it->second.rotation().matrix().cast<float>();
    const Eigen::Vector3f t = it->second.translation().cast<float>();
    const double lo = cfg_.sensors.lidar.min_range, hi = cfg_.sensors.lidar.max_range;
    const bool timed = scan->time_offsets_s.size() == scan->points.size();
    const bool lit = scan->intensities.size() == scan->points.size();
    size_t kept = 0;
    for (size_t k = 0; k < scan->points.size(); ++k) {
      const double r = scan->points[k].norm();
      if (r < lo || r > hi || !(r > 0.0)) continue;  // null: a ray without return
      scan->points[kept] = R * scan->points[k] + t;
      if (timed) scan->time_offsets_s[kept] = scan->time_offsets_s[k];
      if (lit) scan->intensities[kept] = scan->intensities[k];
      ++kept;
    }
    scan->points.resize(kept);
    if (timed) scan->time_offsets_s.resize(kept);
    if (lit) scan->intensities.resize(kept);
    for (const auto& s : merger_->extra(i, *scan)) process_scan(s);
    say_merger();
  }

  /// The extras leading, the primary back, and what was dropped: said once each time.
  void say_merger() {
    if (merger_->primary_silent() != merger_silent_said_) {
      merger_silent_said_ = merger_->primary_silent();
      if (merger_silent_said_)
        RCLCPP_WARN(get_logger(),
                    "the LiDAR %s is silent: the scans go on with sensors.lidar.extra_topics alone",
                    cfg_.sensors.lidar.topic.c_str());
      else
        RCLCPP_INFO(get_logger(), "the LiDAR %s is back: its sweeps lead again",
                    cfg_.sensors.lidar.topic.c_str());
    }
    if (merger_->overtaken() > merger_overtaken_said_) {
      merger_overtaken_said_ = merger_->overtaken();
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                           "%s: %zu sweep(s) dropped, they came after the extra LiDARs had led "
                           "past them",
                           cfg_.sensors.lidar.topic.c_str(), merger_overtaken_said_);
    }
    // A few are a sweep that straddled a scan; said again every hundred thousand more.
    if (merger_->late_points() > merger_late_said_ + 100000) {
      merger_late_said_ = merger_->late_points();
      RCLCPP_WARN(get_logger(),
                  "sensors.lidar.extra_topics: %zu point(s) dropped so far, they came after the "
                  "scan they belonged to (an extra LiDAR's clock or transport late by a sweep?)",
                  merger_late_said_);
    }
  }

  /// A planar scanner's sweep (`lidar.type: 2d`, ADR-0066): its rays as points in its own plane,
  /// each with its time from the first ray when the driver gives the time between rays.
  void on_laser_scan(const sm::LaserScan& m) {
    ++lidar_received_;
    lidar_frame_pending_ = m.header.frame_id;
    if (!ensure_system(camera_frame_pending_, m.header.frame_id, imu_frame_pending_)) return;
    strataslam::LidarScan scan;
    scan.stamp = stamp_ns(m.header.stamp);
    scan.points.reserve(m.ranges.size());
    std::vector<double> times;
    for (size_t i = 0; i < m.ranges.size(); ++i) {
      const float r = m.ranges[i];
      if (!std::isfinite(r) || r < m.range_min || r > m.range_max) continue;
      const double a = m.angle_min + static_cast<double>(i) * m.angle_increment;
      scan.points.emplace_back(static_cast<float>(r * std::cos(a)),
                               static_cast<float>(r * std::sin(a)), 0.0f);
      if (m.intensities.size() == m.ranges.size()) scan.intensities.push_back(m.intensities[i]);
      if (m.time_increment != 0.0f) times.push_back(static_cast<double>(i) * m.time_increment);
    }
    if (!times.empty()) {
      // From the first ray, which the stamp is of, also where it met nothing.
      const double t0 = std::min(0.0, *std::min_element(times.begin(), times.end()));
      for (double t : times) scan.time_offsets_s.push_back(static_cast<float>(t - t0));
    }
    timed([&] { slam_->add_lidar(scan); });
    publish_state(scan.stamp);
    publish_live(*scan_pub_, scan.points, ext_.T_base_lidar, scan.stamp, next_scan_pub_);
  }

  // ---------------- publishing ----------------

  /// Whether the robot itself publishes odom -> base on TF (its wheel odometry). Decided once,
  /// online, before the node publishes anything there: then the node cannot publish that transform
  /// too (a frame has one parent) and publishes floor_<k> -> odom as the correction on top of the
  /// robot's odometry, its own odometry going to a sibling frame `strataslam_odom`. Otherwise (no
  /// wheel odometry, or a bag processed offline) it publishes odom -> base itself and the tree is
  /// whole (audit AUD-044). Another node giving odom a parent (a localizer's map -> odom) and the
  /// SLAM's floor_<k> -> odom make two parents for one frame: TF keeps one, and the floors hang
  /// loose. Said once, with what to do; nothing is changed.
  void warn_if_odom_has_another_parent() {
    if (odom_conflict_warned_ || !tf_listener_) return;
    std::string parent;
    if (!tf_buffer_->_getParent(cfg_.robot.odom_frame, tf2::TimePointZero, parent) ||
        parent.rfind("floor_", 0) == 0)
      return;
    odom_conflict_warned_ = true;
    RCLCPP_WARN(get_logger(),
                "TF: %s also has the parent '%s', from another node (a localizer such as AMCL "
                "publishing %s -> %s?). A frame "
                "has one parent: if that node owns %s -> %s, set output.publish_tf: false in the "
                "profile (StrataSLAM then "
                "publishes only floor_<k> -> strataslam_odom); if StrataSLAM should localize, stop "
                "the other node",
                cfg_.robot.odom_frame.c_str(), parent.c_str(), parent.c_str(),
                cfg_.robot.odom_frame.c_str(), parent.c_str(), cfg_.robot.odom_frame.c_str());
  }

  bool robot_publishes_odom() {
    if (!robot_odom_tf_) {
      robot_odom_tf_ =
          tf_listener_ && tf_buffer_->canTransform(cfg_.robot.odom_frame, cfg_.robot.base_frame,
                                                   tf2::TimePointZero);
      RCLCPP_INFO(get_logger(),
                  *robot_odom_tf_ ? "TF %s -> %s comes from the robot: publishing floor_<k> -> %s "
                                    "as the correction on top of it, "
                                    "the SLAM odometry in strataslam_odom"
                                  : "no TF %s -> %s from the robot: publishing it (and floor_<k> "
                                    "-> %s) from the SLAM odometry",
                  cfg_.robot.odom_frame.c_str(), cfg_.robot.base_frame.c_str(),
                  cfg_.robot.odom_frame.c_str());
    }
    return *robot_odom_tf_;
  }

  void publish_state(Timestamp stamp_ns_value) {
    const rclcpp::Time stamp(stamp_ns_value, RCL_ROS_TIME);
    last_stamp_ = stamp_ns_value;
    // A pose that is not finite is never published (ADR-0100): the core refuses the inputs that
    // made one, so this is the last guard, and it says so.
    const auto finite_or_none = [&](std::optional<gtsam::Pose3> p, const char* what) {
      if (p && !p->matrix().allFinite()) {
        RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000,
                              "%s is not finite: not published (a bug: please report it)", what);
        p.reset();
      }
      return p;
    };
    const auto pose = finite_or_none(slam_->current_pose_odom(), "the odometry pose");
    const auto tracking = slam_->tracking_quality().state;
    ++(tracking == strataslam::TrackingState::Good       ? frames_.good
       : tracking == strataslam::TrackingState::Degraded ? frames_.degraded
                                                         : frames_.lost);
    const auto st = slam_->floor_status();
    // output.publish_tf: false leaves map and odom to another node (a localizer that owns map ->
    // odom): the SLAM keeps only its own branch floor_<k> -> strataslam_odom.
    const bool tf_tree = cfg_.output.publish_tf;
    if (!tf_tree && !tf_mode_logged_) {
      tf_mode_logged_ = true;
      RCLCPP_INFO(get_logger(),
                  "output.publish_tf is false: publishing only floor_<k> -> strataslam_odom; %s "
                  "and %s are left to other nodes",
                  cfg_.robot.map_frame.c_str(), cfg_.robot.odom_frame.c_str());
    }
    // The node decided it publishes odom -> base, and a robot's odometry came later: two parents
    // for the base, and the tree jumps between them. The robot's odometry keeps it; the node goes
    // over to the correction on top of it, as when the robot's came first (audit ROB-11).
    if (tf_tree && robot_odom_tf_ && !*robot_odom_tf_ && foreign_odom_tf_) {
      robot_odom_tf_ = true;
      std::string child;
      {
        std::lock_guard<std::mutex> lock(ingest_mutex_);
        child = foreign_odom_child_;
      }
      RCLCPP_WARN(get_logger(),
                  "TF: another node publishes %s -> %s (the robot's odometry started after the "
                  "SLAM): %s -> %s is left to it; publishing floor_<k> -> %s as the correction on "
                  "top of it, the SLAM odometry in strataslam_odom",
                  cfg_.robot.odom_frame.c_str(), child.c_str(), cfg_.robot.odom_frame.c_str(),
                  cfg_.robot.base_frame.c_str(), cfg_.robot.odom_frame.c_str());
    }
    const bool robot_odom = tf_tree && robot_publishes_odom();
    const std::string own_odom_frame = slam_odom_frame();
    if (tf_tree) warn_if_odom_has_another_parent();
    if (pose) {
      nav_msgs::msg::Odometry o;
      o.header.stamp = stamp;
      o.header.frame_id = own_odom_frame;
      o.child_frame_id = cfg_.robot.base_frame;
      const auto t = to_transform(*pose);
      o.pose.pose.position.x = t.translation.x;
      o.pose.pose.position.y = t.translation.y;
      o.pose.pose.position.z = t.translation.z;
      o.pose.pose.orientation = t.rotation;
      const Eigen::Matrix<double, 6, 6> P = slam_->odometry_covariance();
      for (int r = 0; r < 6; ++r)
        for (int c = 0; c < 6; ++c) o.pose.covariance[static_cast<size_t>(6 * r + c)] = P(r, c);
      // The velocity in the base's frame; unknown (lost, just restarted), zero with sigmas no
      // filter takes for a measurement.
      const auto v = slam_->velocity();
      if (v) {
        o.twist.twist.linear.x = v->linear.x();
        o.twist.twist.linear.y = v->linear.y();
        o.twist.twist.linear.z = v->linear.z();
        o.twist.twist.angular.x = v->angular.x();
        o.twist.twist.angular.y = v->angular.y();
        o.twist.twist.angular.z = v->angular.z();
      }
      const double worse = tracking == strataslam::TrackingState::Good ? 1.0 : 10.0;
      const double sv = v ? kVelocitySigma * worse : 1e3, sw = v ? kRateSigma * worse : 1e3;
      for (size_t k = 0; k < 6; ++k) o.twist.covariance[7 * k] = k < 3 ? sv * sv : sw * sw;
      odom_pub_->publish(o);
      note_pose_delay(stamp_ns_value);
    }
    // On a loaded map the run's odometry is in the map's frame only once it is placed on it.
    const bool on_map = !map_loaded_ || slam_->first_localized().has_value();
    if (const auto fo = on_map ? finite_or_none(slam_->floor_from_odom(), "the floor's correction")
                               : std::nullopt) {
      const int cur = std::max<int>(
          0, static_cast<int>(slam_->floor_status().floor < 0 ? last_floor_
                                                              : slam_->floor_status().floor));
      const std::string floor_frame = "floor_" + std::to_string(cur);
      std::vector<geometry_msgs::msg::TransformStamped> out;
      geometry_msgs::msg::TransformStamped ts;
      ts.header.stamp = stamp;
      ts.header.frame_id = floor_frame;
      ts.child_frame_id = own_odom_frame;
      ts.transform = to_transform(*fo);
      out.push_back(ts);
      // map -> floor_<k>: map is the first floor; every other floor is placed once, when it
      // appears, where the floor the robot came from puts the robot on its optimized map then (that
      // floor's correction at the departure, and the odometry across the transition): the path goes
      // on without a jump (ADR-0075). The floors' anchors would carry the odometry's drift since
      // the start (1.4 m of height on a Summit XL recording). `strataslam fuse` refines it
      // offline.
      placement_.update(cur, *fo, [&] { return slam_->floor_anchor_from_odom(); });
      // Once a transition is recorded or a loop closes, the floors where the fusion of their
      // transitions puts them, as `strataslam fuse` would without anchors (audit C-13).
      if (const auto online = slam_->online_placement(); online.version != fused_version_) {
        placement_.set_fused(online.map_from_floor);
        fused_version_ = online.version;
      }
      const auto& map_from_floor = placement_.map_from_floor();
      if (pose) {
        continuity_.add(stamp_ns_value, cur, placement_.map_from_odom(cur), *pose,
                        slam_->odometry_restarts());
        last_robot_ = std::make_pair(cur, (*fo) * (*pose));
        publish_robot(/*force=*/false);
        if (map_from_floor.count(cur))
          publish_level(st.floor, st.num_floors, (map_from_floor.at(cur) * last_robot_->second).z(),
                        stamp);
      }
      if (tf_tree) {
        for (const auto& [k, T_map_floor] : map_from_floor) {
          geometry_msgs::msg::TransformStamped tm;
          tm.header.stamp = stamp;
          tm.header.frame_id = cfg_.robot.map_frame;
          tm.child_frame_id = "floor_" + std::to_string(k);
          tm.transform = to_transform(T_map_floor);
          out.push_back(tm);
        }
      }
      if (!tf_tree) {
        // nothing above or on the robot's frames
      } else if (pose && !robot_odom) {
        geometry_msgs::msg::TransformStamped
            tb;  // odom -> base from the SLAM odometry: the tree is whole
        tb.header.stamp = stamp;
        tb.header.frame_id = cfg_.robot.odom_frame;
        tb.child_frame_id = cfg_.robot.base_frame;
        tb.transform = to_transform(*pose);
        out.push_back(tb);
        if (odom_watch_sub_) {  // before it is sent: the watch must know it as the node's
          std::lock_guard<std::mutex> lock(ingest_mutex_);
          if (own_odom_stamps_.insert(stamp_ns_value).second)
            own_odom_order_.push_back(stamp_ns_value);
          if (own_odom_order_.size() > 2000) {
            own_odom_stamps_.erase(own_odom_order_.front());
            own_odom_order_.pop_front();
          }
        }
      } else if (pose && robot_odom) {
        // floor -> odom(robot) = (floor -> base, from the SLAM) * (odom(robot) -> base)^-1, at this
        // stamp if TF has it.
        try {
          geometry_msgs::msg::TransformStamped wheel;
          try {
            wheel =
                tf_buffer_->lookupTransform(cfg_.robot.odom_frame, cfg_.robot.base_frame, stamp);
          } catch (const tf2::TransformException&) {
            wheel = tf_buffer_->lookupTransform(cfg_.robot.odom_frame, cfg_.robot.base_frame,
                                                tf2::TimePointZero);
          }
          geometry_msgs::msg::TransformStamped tc;
          tc.header.stamp = stamp;
          tc.header.frame_id = floor_frame;
          tc.child_frame_id = cfg_.robot.odom_frame;
          tc.transform = to_transform((*fo) * (*pose) * from_transform(wheel.transform).inverse());
          out.push_back(tc);
        } catch (const tf2::TransformException& e) {
          RCLCPP_WARN_THROTTLE(
              get_logger(), *get_clock(), 5000, "no TF %s -> %s for the correction: %s",
              cfg_.robot.odom_frame.c_str(), cfg_.robot.base_frame.c_str(), e.what());
        }
      }
      tf_broadcaster_->sendTransform(out);
    }
    if (st.floor >= 0) {
      last_floor_ = st.floor;
      if (const auto anchor = slam_->floor_anchor_from_odom()) floor_from_odom_[st.floor] = *anchor;
    }
    const bool localized = st.localized && on_map;
    if (map_loaded_) {
      if (!first_output_) first_output_ = stamp_ns_value;
      ++outputs_;
      outputs_localized_ += localized;
    }
    if (st.floor != last_state_floor_ || st.pending != last_pending_ ||
        localized != last_localized_ || st.num_floors != last_num_floors_ ||
        state_counter_++ % 10 == 0) {
      strataslam_msgs::msg::FloorState fs;
      fs.header.stamp = stamp;
      fs.header.frame_id = cfg_.robot.map_frame;
      fs.floor = st.floor;
      fs.state = st.pending                                         ? "pending"
                 : st.state == strataslam::FloorState::InTransition ? "in_transition"
                 : st.state == strataslam::FloorState::Lost         ? "lost"
                                                                    : "on_floor";
      fs.transition_type = st.last_transition ? strataslam::to_string(*st.last_transition) : "";
      fs.session = st.session;
      fs.num_floors = static_cast<uint32_t>(st.num_floors);
      fs.altitude = st.altitude;
      fs.height_known = st.height_known;
      fs.placed = st.placed;
      fs.localized = localized;
      if (const auto h = slam_->baro_height()) {
        fs.has_baro = true;
        fs.baro_height = *h;
      }
      state_pub_->publish(fs);
      last_state_floor_ = st.floor;
      last_pending_ = st.pending;
      last_localized_ = localized;
      last_num_floors_ = st.num_floors;
    }
    const size_t kfs = slam_->keyframes().size();
    if (kfs != last_kf_count_) {
      last_kf_count_ = kfs;
      publish_path(stamp);
      publish_transitions(/*final=*/false);
      publish_markers(/*force=*/false);
      check_same_level(false);
    }
  }

  /// The frame every floor is placed in (`map`), when this node owns it: with output.publish_tf
  /// false it is another node's, and the building's outputs (markers, the whole map's cloud) have
  /// no frame to go in.
  bool owns_map_frame() const { return cfg_.output.publish_tf; }

  /// A keyframe's floor, stamp and optimized position in that floor's frame.
  struct KeyframePoint {
    int floor = 0;
    Timestamp stamp = 0;
    gtsam::Point3 position;
  };
  /// None while the keyframe is in no floor's graph.
  std::optional<KeyframePoint> keyframe_point(strataslam::KeyframeId id) const {
    const auto& backend = slam_->backend();
    if (!backend.has_keyframe(id)) return std::nullopt;
    const auto floor = backend.floor_of(id);
    const auto floors = backend.floors();
    if (std::find(floors.begin(), floors.end(), floor) == floors.end() ||
        !backend.floor(floor).has(id))
      return std::nullopt;
    const auto& graph = backend.floor(floor);
    return KeyframePoint{floor, graph.node(id).stamp, graph.pose(id).translation()};
  }

  static geometry_msgs::msg::PointStamped point_stamped(const KeyframePoint& k) {
    geometry_msgs::msg::PointStamped out;
    out.header.stamp = rclcpp::Time(k.stamp, RCL_ROS_TIME);
    out.header.frame_id = "floor_" + std::to_string(k.floor);
    out.point.x = k.position.x();
    out.point.y = k.position.y();
    out.point.z = k.position.z();
    return out;
  }

  /// The transitions the map recorded since the last call, one message each (strataslam_msgs/
  /// Transition): a viewer draws them without reading the log. A transition whose arrival keyframe
  /// is not in its floor's graph yet waits for it, except at the end of the run (`final`).
  void publish_transitions(bool final) {
    const auto& all = slam_->transitions();
    for (; transitions_published_ < all.size(); ++transitions_published_) {
      const auto& t = all[transitions_published_];
      const auto arrival = keyframe_point(t.kf_after);
      if (!arrival && !final) return;
      strataslam_msgs::msg::Transition m;
      m.header.stamp = rclcpp::Time(arrival ? arrival->stamp : last_stamp_, RCL_ROS_TIME);
      if (owns_map_frame()) m.header.frame_id = cfg_.robot.map_frame;
      m.index = static_cast<uint32_t>(transitions_published_);
      m.type = strataslam::to_string(t.type);
      m.from_floor = t.from;
      m.to_floor = t.to;
      m.has_delta_z = t.delta_z.has_value();
      m.delta_z = t.delta_z.value_or(0.0);
      m.continuous_tracking = t.continuous_tracking;
      if (arrival) {
        m.arrival = point_stamped(*arrival);
      } else {
        m.arrival.header.stamp = m.header.stamp;
        m.arrival.header.frame_id = "floor_" + std::to_string(t.to);
      }
      const auto departure = keyframe_point(t.kf_before);
      m.departure = departure ? point_stamped(*departure) : m.arrival;
      transition_pub_->publish(m);
    }
  }

  /// Every floor's path and the transitions as markers, in the map frame (visualization_msgs/
  /// MarkerArray, latched): what RViz2 or Foxglove draw of the building. Rebuilt from the optimized
  /// keyframes, so at most once a second (wall clock) and only when someone listens.
  void publish_markers(bool force) {
    constexpr auto kMarkersPeriod = std::chrono::seconds(1);
    const auto now = std::chrono::steady_clock::now();
    const bool want_markers = markers_pub_->get_subscription_count() > 0;
    const bool want_top = top_view_pub_->get_subscription_count() > 0;
    if (!owns_map_frame() || (!want_markers && !want_top) || (!force && now < next_markers_))
      return;
    next_markers_ = now + kMarkersPeriod;
    const auto& placement = view_placement();
    const auto in_map =
        [&](const std::optional<KeyframePoint>& k) -> std::optional<Eigen::Vector3d> {
      const auto placed = k ? placement.find(k->floor) : placement.end();
      if (placed == placement.end()) return std::nullopt;
      return placed->second.transformFrom(k->position);
    };
    std::map<int, views::PathPoints> paths;
    for (const auto& [floor, T_map_floor] : placement)
      for (const auto& [t, pose] : slam_->floor_path(floor)) {
        const Eigen::Vector3d p = T_map_floor.transformFrom(pose.translation());
        paths[floor].push_back({t, p});
        paths_top_z_ = std::max(paths_top_z_.value_or(p.z()), p.z());
        paths_min_ = paths_min_ ? paths_min_->cwiseMin(p.head<2>()) : Eigen::Vector2d(p.head<2>());
        paths_max_ = paths_max_ ? paths_max_->cwiseMax(p.head<2>()) : Eigen::Vector2d(p.head<2>());
      }
    std::vector<views::TransitionMark> marks;
    for (const auto& t : slam_->transitions()) {
      const auto after = keyframe_point(t.kf_after);
      const auto arrival = in_map(after);
      if (!arrival) continue;  // its floor is not placed yet
      const auto departure = in_map(keyframe_point(t.kf_before));
      views::TransitionMark mark{strataslam::to_string(t.type), t.from,  t.to, t.delta_z,
                                 departure.value_or(*arrival),  *arrival};
      if (departure)
        mark.arrival =
            views::drawn_arrival(*departure, *arrival, after->stamp, t.delta_z, paths[t.to]);
      marks.push_back(mark);
    }
    const rclcpp::Time stamp(last_stamp_, RCL_ROS_TIME);
    if (want_markers)
      markers_pub_->publish(views::building_markers(marks, paths, cfg_.robot.map_frame, stamp));
    if (want_top)
      top_view_pub_->publish(views::top_view_markers(marks, paths, view_top_z(),
                                                     cfg_.robot.map_frame, stamp,
                                                     view_mark_m() / views::kRobotMarkM));
  }

  void publish_path(const rclcpp::Time& stamp) {
    const FloorIdLocal floor = last_floor_;
    nav_msgs::msg::Path path;
    path.header.stamp = stamp;
    path.header.frame_id = "floor_" + std::to_string(floor);
    for (const auto& [t, pose] : slam_->floor_path(floor)) {
      geometry_msgs::msg::PoseStamped ps;
      ps.header.stamp = rclcpp::Time(t, RCL_ROS_TIME);
      ps.header.frame_id = path.header.frame_id;
      const auto tf = to_transform(pose);
      ps.pose.position.x = tf.translation.x;
      ps.pose.position.y = tf.translation.y;
      ps.pose.position.z = tf.translation.z;
      ps.pose.orientation = tf.rotation;
      path.poses.push_back(ps);
    }
    path_pub_->publish(path);
  }

  void publish_cloud(bool force = false) {
    // Building the cloud of a whole floor is not free: only when someone listens (a viewer, RViz),
    // and at most a tenth of the time. A floor of a large map (a 1 km drive: 9 million points, 100
    // MB) takes long to build and to send; at a fixed period of one second it took most of the run,
    // and the viewer's machine froze under the messages.
    constexpr double kCloudShare = 0.1;
    const auto start = std::chrono::steady_clock::now();
    const bool want_floor = cloud_pub_->get_subscription_count() > 0;
    const bool want_camera =
        owns_map_frame() && map_cloud_camera_pub_->get_subscription_count() > 0;
    const bool want_map =
        (owns_map_frame() && map_cloud_pub_->get_subscription_count() > 0) || want_camera;
    if (!want_map)
      map_views_.clear();  // nobody draws the building: its floors' clouds are not kept
    if (!slam_ || slam_->keyframes().empty() || (!want_floor && !want_map) ||
        (!force && start < cloud_not_before_))
      return;
    // The time of the data, as the path and the transforms carry it: a viewer places the cloud with
    // the transform of that instant (with the wall clock, a bag processed offline had its cloud
    // years after its transforms).
    const rclcpp::Time stamp(last_stamp_, RCL_ROS_TIME);
    // With colorize_cloud, the cloud carries the colours each keyframe's own image gave it (an
    // `rgb` field, PCL's packing): the viewer's tab "3D: colour" (ADR-0069).
    const std::string frame = "floor_" + std::to_string(last_floor_);
    auto current = view_cloud(last_floor_);
    if (want_floor && !current.cloud.points.empty())
      cloud_pub_->publish(xyzrgb_cloud(current.cloud, frame, stamp));
    if (want_map) {
      // The other floors change only while the robot is on them (and when the map is optimized as a
      // whole, at the end: `force`): each is rebuilt when its keyframes changed since its cloud.
      map_views_[last_floor_] = std::move(current);
      for (const auto floor : slam_->backend().floors()) {
        if (floor == last_floor_) continue;
        const auto cached = map_views_.find(floor);
        if (force || cached == map_views_.end() ||
            cached->second.keyframes != slam_->backend().floor(floor).size())
          map_views_[floor] = view_cloud(floor);
      }
      constexpr size_t kMapPoints = 1'500'000;  // as a floor's view: what a viewer draws
      auto building =
          views::map_cloud(map_views_, view_placement(), kMapPoints, cfg_.robot.map_frame, stamp);
      if (const auto top = views::high_z(building)) cloud_top_z_ = *top;
      map_cloud_pub_->publish(std::move(building));
      if (want_camera)
        map_cloud_camera_pub_->publish(views::map_cloud(map_views_, view_placement(), kMapPoints,
                                                        cfg_.robot.map_frame, stamp, true));
    }
    const auto spent = std::chrono::steady_clock::now() - start;
    cloud_not_before_ = start + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                                    spent * (1.0 / kCloudShare));
  }

  /// A floor's cloud for a viewer, in the floor's frame, with the keyframes it was built from.
  /// A view's cloud, not the map's: no more points than a viewer draws of a floor (the live
  /// view keeps 1.5 million), built from no more than it needs. Every point of a 1 km drive (KITTI
  /// 06: 9 million at the map's 0.1 m, 2.3 s to build) refreshed the cloud every 25 s under the
  /// budget of publish_cloud, so a loop closure showed in the path long before in the cloud. The
  /// voxel grows with the floor; the saved map keeps the profile's.
  views::FloorView view_cloud(int floor) {
    constexpr size_t kViewPoints = 1'500'000, kViewInput = 3'000'000;
    double& voxel = view_voxel_[floor];
    voxel = std::max(voxel, cfg_.output.voxel_size);
    views::FloorView view;
    const auto floors = slam_->backend().floors();
    if (std::find(floors.begin(), floors.end(), floor) != floors.end())
      view.keyframes = slam_->backend().floor(floor).size();
    if (cfg_.fusion.colorize_cloud)
      view.cloud = slam_->floor_cloud_colored(floor, voxel, kViewInput);
    else
      view.cloud.points = slam_->floor_cloud(floor, voxel, kViewInput);
    // A surface's points go with the square of the voxel: the next cloud within the bound.
    const size_t n = view.cloud.points.size();
    if (n > kViewPoints) voxel *= 1.05 * std::sqrt(static_cast<double>(n) / kViewPoints);
    return view;
  }

  // ---------------- same-level candidates ----------------

  /// Floors that could be one level (a drift of the odometry in z split it, or the robot came back
  /// to a floor without relocalizing on it), checked as `strataslam fuse` checks them (ADR-0031)
  /// and only reported. While on a floor: that floor against the others within same_level_max_dz,
  /// every kLevelCheckKeyframes keyframes; at the end of a bag (`all`), every pair. The clouds are
  /// copied here (read-only, so the run is unchanged) and registered in a background thread; its
  /// findings are logged on the next call.
  void check_same_level(bool all) {
    constexpr size_t kLevelCheckKeyframes = 20;
    collect_same_level(all);
    if (!slam_) return;  // the pipeline never started (no sensor data, or the TF never arrived)
    if (level_job_.valid()) return;  // the previous check is still running
    const auto st = slam_->floor_status();
    std::vector<std::pair<int, int>> pairs;
    if (all) {
      for (auto i = floor_from_odom_.begin(); i != floor_from_odom_.end(); ++i)
        for (auto j = std::next(i); j != floor_from_odom_.end(); ++j)
          pairs.push_back({i->first, j->first});
    } else {
      if (st.floor < 0 || st.state != strataslam::FloorState::OnFloor ||
          !floor_from_odom_.count(st.floor))
        return;
      const size_t kfs = slam_->floor_path(st.floor).size();
      if (kfs < level_checked_kfs_[st.floor] + kLevelCheckKeyframes) return;
      level_checked_kfs_[st.floor] = kfs;
      for (const auto& [g, unused] : floor_from_odom_)
        if (g != st.floor)
          pairs.push_back({std::min<int>(g, st.floor), std::max<int>(g, st.floor)});
    }
    struct Job {
      int a, b;
      strataslam::Pose4 a_to_b;
    };
    std::vector<Job> jobs;
    std::map<int, strataslam::PointCloud> clouds;
    const strataslam::FusionOptions opt;
    for (const auto& [a, b] : pairs) {
      if (level_reported_.count({a, b})) continue;
      // Pose of b's floor frame in a's: in the plane through the odometry frame that both were
      // tracked in; in height from the floor manager's levels, since the odometry misses an
      // elevator or a change while lost.
      const gtsam::Pose3 a_to_b = floor_from_odom_.at(a) * floor_from_odom_.at(b).inverse();
      const auto alt_a = slam_->floor_altitude(a), alt_b = slam_->floor_altitude(b);
      if (!alt_a || !alt_b) continue;
      const double dz = *alt_b - *alt_a;
      if (std::abs(dz) > opt.same_level_max_dz) continue;
      jobs.push_back({a, b,
                      strataslam::Pose4(a_to_b.rotation().yaw(),
                                        Eigen::Vector3d(a_to_b.x(), a_to_b.y(), dz))});
      for (int f : {a, b})
        if (!clouds.count(f)) clouds[f].points = slam_->floor_cloud(f, cfg_.output.voxel_size);
    }
    if (jobs.empty()) return;
    level_job_ = std::async(std::launch::async, [jobs, clouds = std::move(clouds), opt] {
      std::vector<strataslam::LevelCandidate> found;
      for (const auto& j : jobs)
        if (auto c = strataslam::same_level_candidate(j.a, clouds.at(j.a), j.b, clouds.at(j.b),
                                                      j.a_to_b, opt))
          found.push_back(*c);
      return found;
    });
    if (all) collect_same_level(true);  // end of the bag: wait for it and log what it found
  }

  /// Logs the findings of the background check once it is done (`wait`: wait for it).
  void collect_same_level(bool wait) {
    if (!level_job_.valid() ||
        (!wait && level_job_.wait_for(std::chrono::seconds(0)) != std::future_status::ready))
      return;
    for (const auto& c : level_job_.get()) {
      if (!level_reported_.insert({static_cast<int>(c.a), static_cast<int>(c.b)}).second) continue;
      RCLCPP_WARN(get_logger(),
                  "floors %d and %d could be the same level: compatible structure (score %.2f%s), "
                  "heights %.2f m apart"
                  " (a candidate, not applied: confirm with `strataslam fuse --same-level %d,%d`)",
                  static_cast<int>(c.a), static_cast<int>(c.b), c.score,
                  c.structure_ambiguous ? ", but it also fits elsewhere" : "", std::abs(c.dz),
                  static_cast<int>(c.a), static_cast<int>(c.b));
    }
  }

  static sm::PointCloud2 xyz_cloud(const std::vector<Eigen::Vector3f>& pts,
                                   const std::string& frame, const rclcpp::Time& stamp) {
    sm::PointCloud2 c;
    c.header.stamp = stamp;
    c.header.frame_id = frame;
    c.height = 1;
    c.width = static_cast<uint32_t>(pts.size());
    c.is_bigendian = false;
    c.is_dense = true;
    c.point_step = 12;
    c.row_step = c.point_step * c.width;
    for (const char* name : {"x", "y", "z"}) {
      sm::PointField f;
      f.name = name;
      f.offset = static_cast<uint32_t>(c.fields.size() * 4);
      f.datatype = sm::PointField::FLOAT32;
      f.count = 1;
      c.fields.push_back(f);
    }
    c.data.resize(static_cast<size_t>(c.row_step));
    for (size_t i = 0; i < pts.size(); ++i) std::memcpy(c.data.data() + 12 * i, pts[i].data(), 12);
    return c;
  }

  /// x y z and, when the cloud has colours, `rgb` (FLOAT32 holding 0x00RRGGBB, as PCL and RViz
  /// read).
  static sm::PointCloud2 xyzrgb_cloud(const strataslam::PointCloud& pc, const std::string& frame,
                                      const rclcpp::Time& stamp) {
    if (pc.colors.size() != pc.points.size()) return xyz_cloud(pc.points, frame, stamp);
    sm::PointCloud2 c;
    c.header.stamp = stamp;
    c.header.frame_id = frame;
    c.height = 1;
    c.width = static_cast<uint32_t>(pc.points.size());
    c.is_bigendian = false;
    c.is_dense = true;
    c.point_step = 16;
    c.row_step = c.point_step * c.width;
    for (const char* name : {"x", "y", "z", "rgb"}) {
      sm::PointField f;
      f.name = name;
      f.offset = static_cast<uint32_t>(c.fields.size() * 4);
      f.datatype = sm::PointField::FLOAT32;
      f.count = 1;
      c.fields.push_back(f);
    }
    c.data.resize(static_cast<size_t>(c.row_step));
    for (size_t i = 0; i < pc.points.size(); ++i) {
      uint8_t* p = c.data.data() + 16 * i;
      std::memcpy(p, pc.points[i].data(), 12);
      const auto& k = pc.colors[i];
      const uint32_t rgb = (uint32_t{k[0]} << 16) | (uint32_t{k[1]} << 8) | uint32_t{k[2]};
      std::memcpy(p + 12, &rgb, 4);
    }
    return c;
  }

  // ---------------- services ----------------

  /// output.autosave_period_s: the map as it stands (`snapshot_task`, the run untouched), made and
  /// written by the saves' thread. Nothing when nothing was mapped since the last one, while a save
  /// is still being written, or once the map was discarded. Always to the same folder, replaced
  /// whole (ADR-0120).
  void autosave() {
    if (!slam_ || discard_on_stop_ || saves_.busy()) return;
    const size_t kfs = slam_->keyframes().size();
    if (kfs == 0 || kfs == keyframes_at_autosave_ || kfs == keyframes_at_last_save_) return;
    if (autosave_dir_.empty()) autosave_dir_ = expand_map_dir(cfg_.output.map_dir);
    keyframes_at_autosave_ = kfs;
    saves_.push([this, make = take_snapshot("autosave"), dir = autosave_dir_, kfs,
                 jumps = continuity_.csv()] {
      try {
        const auto map = std::make_shared<const strataslam::MapData>(make());
        const auto w = strataslam::write_map(dir, *map);
        if (w) {
          RCLCPP_INFO(get_logger(), "autosave: %s (%zu keyframes)", dir.c_str(), kfs);
          // Where a ~/save_map left its own (map_dir without {time}), what goes beside a map again:
          // nav2 was left without its grids (audit NODO-12).
          if (dir == saved_dir_) write_beside(dir, map, jumps);
        } else
          RCLCPP_ERROR(get_logger(), "autosave failed: %s", w.error().message.c_str());
      } catch (const std::exception& e) {
        RCLCPP_ERROR(get_logger(), "autosave failed: %s", e.what());
      }
    });
  }

  /// The map as it stands, to be made by the saves' thread; how long the processing waited for it
  /// is said.
  std::function<strataslam::MapData()> take_snapshot(const char* what) {
    const auto t0 = std::chrono::steady_clock::now();
    auto task = slam_->snapshot_task(profile_text_);
    RCLCPP_INFO(
        get_logger(), "%s: %zu keyframes taken in %.1f ms; the run goes on", what,
        slam_->keyframes().size(),
        std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count());
    return task;
  }

  /// A scan or an image given to the SLAM: how long it took is kept for the summary of the run.
  void timed(const std::function<void()>& process) {
    const auto t0 = std::chrono::steady_clock::now();
    process();
    frame_ms_.push_back(
        std::chrono::duration<float, std::milli>(std::chrono::steady_clock::now() - t0).count());
  }
  /// "15296 scans or images, 9.1 ms each (99 % under 95 ms, the longest 240 ms)".
  std::string time_summary() const {
    if (frame_ms_.empty()) return "nothing processed";
    std::vector<float> t = frame_ms_;
    std::sort(t.begin(), t.end());
    const double mean = std::accumulate(t.begin(), t.end(), 0.0) / static_cast<double>(t.size());
    return strataslam::strprintf(
        "%zu scans or images, %.1f ms each (99 %% under %.0f ms, the longest %.0f ms)", t.size(),
        mean, static_cast<double>(t[(t.size() - 1) * 99 / 100]), static_cast<double>(t.back()));
  }

  /// What a save says of the run, as it stood when the save was asked for.
  struct SaveFacts {
    size_t keyframes = 0, loops = 0, undecided = 0, scans = 0;
    std::string jumps_csv, input;
  };

  /// `end_of_run`: the run is over (Ctrl+C, the end of a bag), what is still open is decided and
  /// the map closed (`finalize`), here. Otherwise (~/save_map during the run) the map as it stands
  /// is saved by the saves' thread and the run goes on untouched (ADR-0101, ADR-0202): an open
  /// transition stays open. `answered`: called once `res` is filled in.
  void on_save_map(
      std::shared_ptr<std_srvs::srv::Trigger::Response> res, bool end_of_run,
      const std::function<void()>& answered = [] {}) {
    if (cfg_.output.localization_only) {
      res->success = false;
      res->message = "localization only (output.localization_only): the map is frozen, not saved";
      return answered();
    }
    if (!slam_) {
      res->success = false;
      res->message = "the pipeline has not started yet";
      return answered();
    }
    // The map of the run's end goes where the autosaves went: one folder per run, not a stale
    // autosave beside it. Never two writers of one folder at once (map_dir without {time}): the
    // saves are made one after the other.
    if (end_of_run) saves_.wait();
    const std::string dir =
        end_of_run && !autosave_dir_.empty() ? autosave_dir_ : expand_map_dir(cfg_.output.map_dir);
    std::function<strataslam::MapData()> make;
    if (end_of_run)
      make = [this] { return slam_->finalize(profile_text_); };
    else
      make = take_snapshot("save_map");
    SaveFacts facts;
    facts.undecided = end_of_run ? 0 : slam_->undecided_keyframes();
    // The jumps of the robot as published in map (ADR-0137): beside the map, for a scorer.
    facts.jumps_csv = continuity_.csv();
    facts.scans = lidar_received_;
    if (bag_path_.empty()) facts.input = input_summary();
    if (!end_of_run) {
      facts.keyframes = slam_->keyframes().size();
      facts.loops = slam_->loops().size();
      saves_.push([this, res, dir, make, facts, answered] {
        if (!guard("save_map", [&] { save_map(*res, dir, make(), facts, false); })) {
          res->success = false;
          res->message = "internal error (see the node log)";
        }
        answered();
      });
      return;
    }
    strataslam::MapData map = make();
    facts.keyframes = slam_->keyframes().size();
    facts.loops = slam_->loops().size();
    save_map(*res, dir, std::move(map), facts, true);
    answered();
  }

  /// What goes beside a map saved in `dir`: the jumps of the published robot (ADR-0137) and, after
  /// the answer and after any other save, each floor's occupancy grid for nav2's map_server
  /// (ADR-0193; a building of 2700 keyframes takes half a minute) and its traversability
  /// (output.traversability), unless the folder has been written again by then.
  void write_beside(const std::string& dir, const std::shared_ptr<const strataslam::MapData>& map,
                    const std::string& jumps_csv) {
    std::ofstream jumps(std::filesystem::path(dir) / "output_jumps.csv");
    jumps << jumps_csv;
    jumps.close();
    if (!jumps)
      RCLCPP_WARN(get_logger(), "save_map: could not write %s/output_jumps.csv", dir.c_str());
    const size_t written = ++map_written_[dir];
    strataslam::GridOptions options;
    options.max_bytes = 1ull << 30;  // beside the run
    options.coarsen = true;
    for (size_t i = 0; cfg_.output.grid && i < map->floors.size(); ++i)
      saves_.push_after([this, map, dir, options, written, i] {
        if (map_written_[dir] != written) return;
        guard("save_map", [&] {
          RCLCPP_INFO(get_logger(), "save_map: grid %s",
                      strataslam::write_floor_grid(dir, map->floors[i], options).c_str());
        });
      });
    if (cfg_.output.traversability.enabled)
      saves_.push_after([this, dir, written] {
        if (map_written_[dir] == written) guard("save_map", [&] { write_traversability(dir); });
      });
  }

  /// output.traversability: `strataslam traversability` run on the map saved in `dir`, whose grids
  /// it reads, with the profile's limits (ADR-0219). What it says goes to the node's own output.
  void write_traversability(const std::string& dir) {
    const auto& t = cfg_.output.traversability;
    std::vector<std::string> command;
    try {
      // <prefix>/share/strataslam_tools
      const auto share = ament_index_cpp::get_package_share_path("strataslam_tools");
      command.push_back((share.parent_path().parent_path() / "bin" / "strataslam").string());
    } catch (const ament_index_cpp::PackageNotFoundError&) {
      command.push_back("strataslam");
    }
    command.insert(command.end(), {"traversability", dir});
    for (const auto& [option, value] :
         {std::pair{"--max-step", t.max_step}, std::pair{"--max-slope", t.max_slope_deg},
          std::pair{"--max-roughness", t.max_roughness}, std::pair{"--height", t.height},
          std::pair{"--width", t.width}})
      command.insert(command.end(), {option, strataslam::strprintf("%.9g", value)});
    const int status = strataslam_ros::run_command(command);
    if (status == 0)
      RCLCPP_INFO(get_logger(), "save_map: traversability %s/traversability", dir.c_str());
    else
      RCLCPP_WARN(get_logger(),
                  "save_map: the map is saved, its traversability is not (%s: %s); by hand: "
                  "strataslam traversability %s",
                  command.front().c_str(),
                  status < 0 ? std::strerror(-status)
                             : strataslam::strprintf("exit status %d", status).c_str(),
                  dir.c_str());
  }

  /// Writes `made` in `dir`, with what goes beside it, and says so. In the saves' thread during a
  /// run: nothing of the run's state is read here but at its end.
  void save_map(std_srvs::srv::Trigger::Response& res, const std::string& dir,
                strataslam::MapData made, const SaveFacts& facts, bool end_of_run) {
    const auto saved = std::make_shared<const strataslam::MapData>(std::move(made));
    const strataslam::MapData& map = *saved;
    if (facts.undecided > 0)
      RCLCPP_WARN(get_logger(),
                  "save_map: %zu keyframe(s) of a floor change still open are not in this map; "
                  "the map saved at the end of the run will have them",
                  facts.undecided);
    const auto w = strataslam::write_map(dir, map);
    res.success = static_cast<bool>(w);
    res.message = w ? dir : w.error().message;
    if (w) {
      // Those of a floor change still open are not in it: a run that stops here is saved again
      // (audit NODO-01: the floor reached last was lost).
      keyframes_at_last_save_ = facts.keyframes - std::min(facts.keyframes, facts.undecided);
      saved_dir_ = dir;
      write_beside(dir, saved, facts.jumps_csv);
    }
    if (end_of_run) {
      const auto c = continuity_.stats();
      RCLCPP_INFO(
          get_logger(),
          "output continuity: the robot published in %s jumped by up to %.2f m (p99 %.3f m, "
          "%.1f deg) on a floor and %.2f m (%.2f m vertical) at %zu floor change(s), over "
          "%zu outputs",
          cfg_.robot.map_frame.c_str(), c.max_m, c.p99_m, c.max_yaw_deg, c.floor_change_max_m,
          c.floor_change_max_vertical_m, c.floor_changes, c.outputs);
    }
    RCLCPP_INFO(
        get_logger(),
        "save_map: %s (%zu keyframes, %zu loop closures accepted, lidar scans received: %zu)",
        res.message.c_str(), facts.keyframes, facts.loops, facts.scans);
    if (!facts.input.empty()) RCLCPP_INFO(get_logger(), "input: %s", facts.input.c_str());
    if (end_of_run) RCLCPP_INFO(get_logger(), "processing: %s", time_summary().c_str());
    // At the end of a bag, with a viewer drawing the building: its floors as the fusion places
    // them, so that the viewer ends on the building aligned (the map's files keep the odometry's
    // placement, ADR-0064; output.fuse_on_save also writes the fusion).
    const bool fused_view =
        end_of_run && !bag_path_.empty() && building_view_listens() && map.floors.size() > 1;
    if ((w && cfg_.output.fuse_on_save) || fused_view)
      fuse_saved_map(dir, map, /*write=*/w && cfg_.output.fuse_on_save, fused_view);
    if (w && end_of_run && !cfg_.output.fuse_on_save && map.floors.size() > 1)
      RCLCPP_INFO(get_logger(),
                  "save_map: global_cloud.pcd has the floors where the odometry left them; "
                  "`strataslam fuse %s` aligns them into fused/global_cloud.pcd",
                  dir.c_str());
    if (w) {
      std_msgs::msg::String where;
      where.data = dir;
      map_saved_pub_->publish(where);
    }
    // Said again at the end: the warning at start-up scrolls away, and a map without loops looks
    // like a failed SLAM.
    if (visual_loops_off_) {
      RCLCPP_WARN(get_logger(),
                  "save_map: visual loop closure was disabled for the whole run: no vocabulary "
                  "(set fusion.vocabulary in "
                  "the profile or pass vocabulary:=)");
    }
  }

  /// output.fuse_on_save: the floors fused into one building in `<dir>/fused/`, as `strataslam
  /// fuse` would (ADR-0087). What the fusion could not use is said: a rejected transition or an
  /// ambiguous stacking is where the building it shows may be wrong.
  /// With `write`, the fusion also goes to `<dir>/fused/`; with `view`, the building's views
  /// (markers, top view, cloud, robot) place the floors as it does from then on (view_placement).
  void fuse_saved_map(const std::string& dir, const strataslam::MapData& map, bool write,
                      bool view) {
    strataslam::FusionOptions options;  // with the height the profile gives, as strataslam fuse
    options.floor_height_prior = strataslam::floor_height_of_profile(map.profile_yaml);
    const auto fused =
        write ? strataslam::fuse_and_write(dir, map, options) : strataslam::fuse(map, options);
    if (!fused) {
      RCLCPP_WARN(get_logger(), "save_map: the floors were not fused: %s",
                  fused.error().message.c_str());
      return;
    }
    if (write)
      RCLCPP_INFO(get_logger(), "save_map: %zu floor(s) fused into %s/fused%s", map.floors.size(),
                  dir.c_str(),
                  options.floor_height_prior
                      ? strataslam::strprintf(", with the profile's %g m between floors",
                                              *options.floor_height_prior)
                            .c_str()
                      : "");
    for (const auto& w : fused.value().warnings) RCLCPP_WARN(get_logger(), "fusion: %s", w.c_str());
    if (!view) return;
    if (!fused.value().finite()) {
      RCLCPP_WARN(get_logger(), "the fusion is not finite: the building is shown as placed live");
      return;
    }
    for (const auto& [floor, T] : fused.value().floor_to_map)
      fused_from_floor_[static_cast<int>(floor)] =
          gtsam::Pose3(gtsam::Rot3(T.rotation()), T.translation());
    RCLCPP_INFO(get_logger(),
                "the building is shown with its %zu floors placed by the fusion (strataslam fuse); "
                "the TF tree keeps the live placement",
                fused_from_floor_.size());
  }

  /// Where the building's views place each floor: as the fusion did at the end of a bag (with a
  /// viewer), and otherwise live, as the TF tree does (placement_).
  const std::map<int, gtsam::Pose3>& view_placement() const {
    return fused_from_floor_.empty() ? placement_.map_from_floor() : fused_from_floor_;
  }

  /// A viewer listens to the building (its cloud, markers, top view or the robot).
  bool building_view_listens() const {
    return owns_map_frame() && (map_cloud_pub_->get_subscription_count() > 0 ||
                                markers_pub_->get_subscription_count() > 0 ||
                                top_view_pub_->get_subscription_count() > 0 ||
                                robot_pub_->get_subscription_count() > 0);
  }

  /// A viewer listens to any of the node's outputs: the live view (odometry), RViz2 or
  /// PlotJuggler (the building, the floor state).
  bool viewer_listens() const {
    return odom_pub_->get_subscription_count() > 0 || state_pub_->get_subscription_count() > 0 ||
           cloud_pub_->get_subscription_count() > 0 || building_view_listens();
  }

  /// The building's top for the views: above every floor's cloud (most of its points, see
  /// views::high_z) and at least above the highest keyframe; without a cloud, a storey above it.
  double view_top_z() const {
    constexpr double kStoreyM = 2.5;
    if (!paths_top_z_) return cloud_top_z_.value_or(0.0);
    return std::max(cloud_top_z_.value_or(*paths_top_z_ + kStoreyM), *paths_top_z_ + 0.5);
  }

  /// A sample of the level line (views::level_line): the robot's height in the map frame, placed
  /// live; at most twenty times a second (wall clock), and whenever it changes floor.
  void publish_level(int floor, size_t floors_found, double height, const rclcpp::Time& stamp) {
    constexpr auto kLevelPeriod = std::chrono::milliseconds(50);
    if (!owns_map_frame() || level_pub_->get_subscription_count() == 0) return;
    const auto now = std::chrono::steady_clock::now();
    floor = std::max(floor, -1);
    if (level_floor_ && *level_floor_ == floor && now < next_level_) return;
    next_level_ = now + kLevelPeriod;
    std::optional<double> baro;
    if (const auto h = slam_->baro_height()) {
      if (!baro_offset_) baro_offset_ = height - *h;
      baro = *h + *baro_offset_;
    }
    level_pub_->publish(views::level_line(floor, height, level_floor_, floors_found, baro,
                                          cfg_.robot.map_frame, stamp));
    level_floor_ = floor;
  }

  /// The robot's arrowhead's length for the building travelled so far (views::robot_mark_m).
  double view_mark_m() const {
    if (!paths_min_ || !paths_max_) return views::kRobotMarkM;
    return views::robot_mark_m((*paths_max_ - *paths_min_).maxCoeff());
  }

  /// The robot's marker (views::robot_markers) where the SLAM last put it: at most ten times a
  /// second (wall clock), only when someone listens.
  void publish_robot(bool force) {
    constexpr auto kRobotPeriod = std::chrono::milliseconds(100);
    const auto now = std::chrono::steady_clock::now();
    if (!owns_map_frame() || !last_robot_ || robot_pub_->get_subscription_count() == 0 ||
        (!force && now < next_robot_))
      return;
    const auto placed = view_placement().find(last_robot_->first);
    if (placed == view_placement().end()) return;
    next_robot_ = now + kRobotPeriod;
    const gtsam::Pose3 in_map = placed->second * last_robot_->second;
    const Eigen::Vector3d forward = in_map.rotation().matrix().col(0);
    robot_pub_->publish(views::robot_markers(
        in_map.translation(), Eigen::Vector2d(forward.x(), forward.y()), view_top_z(),
        cfg_.robot.map_frame, rclcpp::Time(last_stamp_, RCL_ROS_TIME), view_mark_m()));
  }

  void on_mark_floor_change(const strataslam_msgs::srv::MarkFloorChange::Request& req,
                            strataslam_msgs::srv::MarkFloorChange::Response& res) {
    if (!slam_) {
      res.success = false;
      res.message = "the pipeline has not started yet";
      return;
    }
    strataslam::TransitionType type = strataslam::TransitionType::Unknown;
    if (!req.transition_type.empty() &&
        !strataslam::parse_transition_type(req.transition_type, &type)) {
      res.success = false;
      res.message = "unknown transition type '" + req.transition_type + "'";
      return;
    }
    if (const auto r = slam_->mark_floor_change(type, req.target_floor, req.below); !r) {
      res.success = false;
      res.message = r.error().message;
      res.floor = slam_->floor_status().floor;
      return;
    }
    res.success = true;
    res.floor = slam_->floor_status().floor;
    res.message = "floor change recorded";
    publish_state(static_cast<Timestamp>(now().nanoseconds()));
  }

  using FloorIdLocal = int;
  using DepthSub = message_filters::Subscriber<sm::Image>;
  using InfoSub = message_filters::Subscriber<sm::CameraInfo>;
  using FeatSub = message_filters::Subscriber<strataslam_msgs::msg::FeatureFrame>;
  using FeatPolicy =
      message_filters::sync_policies::ApproximateTime<sm::Image, strataslam_msgs::msg::FeatureFrame,
                                                      sm::CameraInfo>;
  using RgbPolicy =
      message_filters::sync_policies::ApproximateTime<sm::Image, sm::Image, sm::CameraInfo>;

  std::string bag_path_;
  rclcpp::TimerBase::SharedPtr offline_timer_;
  strataslam_msgs::msg::Instance instance_;
  rclcpp::Publisher<strataslam_msgs::msg::Instance>::SharedPtr instance_pub_;
  rclcpp::Subscription<strataslam_msgs::msg::Instance>::SharedPtr instance_sub_;
  bool refused_ = false;
  std::optional<bool> robot_odom_tf_;
  strataslam::LiveFloorPlacement placement_;  ///< `map -> floor_<k>` (ADR-0075)
  size_t fused_version_ = 0;  ///< the SlamSystem::online_placement the placement took last
  strataslam::OutputContinuity continuity_;  ///< the published robot's jumps (ADR-0137)
  size_t camera_pairs_apart_ = 0;            ///< live colour/depth pairs dropped (ADR-0138)
  bool tf_mode_logged_ = false, odom_conflict_warned_ = false;
  std::atomic<size_t> keyframes_at_last_save_{0};  ///< of the pipeline, when a map was last saved
  rclcpp::TimerBase::SharedPtr startup_failed_timer_;
  std::string profile_path_, vocabulary_path_, features_topic_, profile_text_;
  bool visual_loops_off_ = false;  ///< loops would come from the camera, but there is no vocabulary
  bool use_sim_time_ = false;      ///< see check_sim_clock
  std::atomic<bool> sim_clock_checked_{false};
  std::atomic<int64_t> first_message_{0};  ///< steady-clock ticks of the first message (0: none)
  double cloud_period_s_ = 5.0;
  std::map<int, double> view_voxel_;  ///< voxel of each floor's published cloud (see publish_cloud)
  std::chrono::steady_clock::time_point cloud_not_before_{};  ///< see publish_cloud
  double wait_for_viewer_s_ = 0.0;
  strataslam::Extrinsics ext_;
  std::map<int, gtsam::Pose3> floor_from_odom_;  ///< every floor's anchor T_floor_odom (map ->
                                                 ///< floor_<k>, same-level checks)
  std::map<int, size_t> level_checked_kfs_;  ///< keyframes of a floor at its last same-level check
  std::set<std::pair<int, int>> level_reported_;
  std::future<std::vector<strataslam::LevelCandidate>> level_job_;
  rclcpp::Publisher<sm::PointCloud2>::SharedPtr scan_pub_, depth_cloud_pub_;
  rclcpp::Publisher<strataslam_msgs::msg::CameraView>::SharedPtr camera_view_pub_;
  std::chrono::steady_clock::time_point next_scan_pub_{}, next_depth_pub_{}, next_camera_view_{};
  strataslam::Config cfg_;
  strataslam::SystemTuning tuning_;
  std::unique_ptr<strataslam::FeatureExtractor> orb_;
  std::unique_ptr<strataslam::SlamSystem> slam_;
  std::unique_ptr<strataslam::MapData>
      map_to_load_;  ///< output.load_map, until the pipeline starts
  std::deque<strataslam::ImuSample> imu_backlog_;
  static constexpr int kTfUpSamples = 100;  // check_tf_up: half a second at 200 Hz
  Eigen::Vector3d tf_up_sum_ = Eigen::Vector3d::Zero();
  int tf_up_n_ = 0;
  bool tf_up_checked_ = false;
  std::deque<strataslam::BaroSample> baro_backlog_;
  std::string camera_frame_, lidar_frame_, imu_frame_;
  std::string camera_frame_pending_, lidar_frame_pending_, imu_frame_pending_;
  bool imu_seen_ = false;  ///< an IMU message arrived (its frame_id, maybe empty, is pending)
  int last_floor_ = 0, last_state_floor_ = -2;
  bool last_pending_ = false;
  bool last_localized_ = true;
  bool map_loaded_ = false;  ///< output.load_map: the run started on a saved map
  size_t loaded_keyframes_ = 0, outputs_ = 0, outputs_localized_ = 0;
  std::optional<Timestamp> first_output_;
  /// A run on a loaded map, at its end: when it was placed on the map, how much of the run it was
  /// localized, and what it added to the map's keyframes (ADR-0192).
  void say_localization() const {
    if (!map_loaded_ || !slam_ || outputs_ == 0) return;
    const auto at = slam_->first_localized();
    const size_t kfs = slam_->keyframes().size();
    RCLCPP_INFO(
        get_logger(),
        "on the map loaded: %s; localized at %.1f %% of %zu outputs; %zu keyframe(s) of "
        "the run beside the map's %zu, %zu scan(s) anchored on a keyframe instead",
        at && first_output_ ? strataslam::strprintf("placed %.1f s after the run's first output",
                                                    (*at - *first_output_) * 1e-9)
                                  .c_str()
                            : "never placed",
        100.0 * outputs_localized_ / outputs_, outputs_, kfs - std::min(kfs, loaded_keyframes_),
        loaded_keyframes_, slam_->revisit_keyframes_skipped());
  }
  size_t last_num_floors_ = 0, last_kf_count_ = 0, state_counter_ = 0;

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
  std::unique_ptr<tf2_ros::TransformListener> tf_static_listener_;  ///< offline: /tf_static only
  std::set<std::string> tf_waited_;  ///< offline: the frames already waited for (`lookup`)
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  rclcpp::Publisher<strataslam_msgs::msg::FloorState>::SharedPtr state_pub_;
  rclcpp::Publisher<sm::PointCloud2>::SharedPtr cloud_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr map_saved_pub_;
  rclcpp::Publisher<sm::Image>::SharedPtr keypoints_image_pub_, depth_used_pub_;
  rclcpp::Publisher<strataslam_msgs::msg::Transition>::SharedPtr transition_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr markers_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr robot_pub_;
  rclcpp::Publisher<sm::PointCloud2>::SharedPtr map_cloud_camera_pub_;
  rclcpp::Publisher<strataslam_msgs::msg::LevelLine>::SharedPtr level_pub_;
  rclcpp::Publisher<sm::Imu>::SharedPtr imu_pub_;
  std::optional<int> level_floor_;  ///< the floor of the last sample of the level line (-1: none)
  std::optional<double>
      baro_offset_;  ///< robot height minus barometric height, at its first reading
  std::chrono::steady_clock::time_point next_level_{};  ///< see publish_level
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr top_view_pub_;
  /// The floors as the fusion placed them, for the views at the end of a bag (view_placement).
  std::map<int, gtsam::Pose3> fused_from_floor_;
  /// Where the robot last was: its floor and its pose in that floor's frame.
  std::optional<std::pair<int, gtsam::Pose3>> last_robot_;
  std::chrono::steady_clock::time_point next_robot_{};  ///< see publish_robot
  std::optional<double> cloud_top_z_;  ///< the building's top in its last cloud (views::high_z)
  std::optional<double> paths_top_z_;  ///< the highest keyframe, in the map frame
  std::optional<Eigen::Vector2d> paths_min_, paths_max_;  ///< the keyframes' horizontal extent
  rclcpp::Publisher<sm::PointCloud2>::SharedPtr map_cloud_pub_;
  Timestamp last_stamp_ = 0;          ///< data time of the latest state published
  size_t transitions_published_ = 0;  ///< transitions of the map already sent (publish_transitions)
  std::chrono::steady_clock::time_point next_markers_{};  ///< see publish_markers
  std::map<int, views::FloorView> map_views_;  ///< every floor's view cloud (see publish_cloud)
  DepthSub depth_sub_, rgb_sub_;
  InfoSub info_sub_;
  FeatSub feat_sub_;
  std::unique_ptr<message_filters::Synchronizer<FeatPolicy>> feat_sync_;
  rclcpp::CallbackGroup::SharedPtr ingest_group_;
  rclcpp::executors::SingleThreadedExecutor::SharedPtr ingest_executor_;
  std::thread ingest_thread_;
  bool ext_child_settled_ = false;                 ///< its frame was looked at
  std::optional<gtsam::Pose3> ext_child_to_base_;  ///< the odometry's own frame to the base
  std::set<std::string> mounting_moved_;           ///< frames said to move on the base
  /// With bag:=, the services' own group and executor, spun between two messages of the bag; null
  /// live (the node's default group).
  rclcpp::CallbackGroup::SharedPtr bag_services_group_;
  rclcpp::Executor::SharedPtr bag_services_;
  rclcpp::CallbackGroup::SharedPtr small_group_;  ///< IMU, barometer, wheel odometry (C13)
  rclcpp::executors::SingleThreadedExecutor::SharedPtr small_executor_;
  std::thread small_thread_;
  std::mutex ingest_mutex_;
  /// A message waiting to be processed.
  struct Waiting {
    size_t channel;
    std::chrono::steady_clock::time_point arrival;
    std::function<void()> process;
  };
  std::deque<Waiting> ingest_queue_;  ///< guarded by ingest_mutex_
  /// By `channel`; guarded by ingest_mutex_.
  std::vector<InputStats> ingest_stats_ = std::vector<InputStats>(kInputs);
  strataslam_ros::LoadPolicy load_;  ///< guarded by ingest_mutex_
  bool shedding_ = false;            ///< what the SLAM was last told of it
  /// Stamp and arrival of the last frames, for the pose's delay; guarded by ingest_mutex_.
  std::deque<std::pair<Timestamp, std::chrono::steady_clock::time_point>> frame_arrivals_;
  strataslam::StageTime pose_delay_;  ///< since the last /diagnostics; guarded by ingest_mutex_
  Timestamp processing_frame_ = 0;    ///< stamp of the frame's message being processed
  struct Frames {
    size_t good = 0, degraded = 0, lost = 0;
  };
  Frames frames_;  ///< tracked since the last /diagnostics, by how
  std::chrono::steady_clock::time_point last_tracked_{};  ///< when some was, by those
  size_t reported_kf_refused_ = 0;  ///< keyframes the graph refused, at the last /diagnostics
  /// m/s and rad/s: the odometry's velocity over three frames (0.3 s of scans), with 1-2 cm and
  /// 0.1-0.2 deg of noise in each pose.
  static constexpr double kVelocitySigma = 0.05, kRateSigma = 0.01;
  rclcpp::TimerBase::SharedPtr drain_timer_, diagnostics_timer_;
  rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr odom_watch_sub_;
  std::vector<SensorTopic> sensor_topics_;         ///< the live sensor topics (match_reliability)
  std::unordered_set<Timestamp> own_odom_stamps_;  ///< guarded by ingest_mutex_: odom -> base sent
  std::deque<Timestamp> own_odom_order_;           ///< guarded by ingest_mutex_: the same, in order
  std::string foreign_odom_child_;                 ///< guarded by ingest_mutex_
  std::atomic<bool> foreign_odom_tf_{false};
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostics_pub_;
  std::unique_ptr<message_filters::Synchronizer<RgbPolicy>> rgb_sync_;
  rclcpp::Subscription<sm::PointCloud2>::SharedPtr lidar_sub_;
  rclcpp::Subscription<sm::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<sm::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<sm::Imu>::SharedPtr imu_backup_sub_;
  rclcpp::Subscription<sm::FluidPressure>::SharedPtr baro_sub_;
  rclcpp::Subscription<sm::FluidPressure>::SharedPtr baro_ref_sub_;
  rclcpp::Subscription<sm::NavSatFix>::SharedPtr gnss_sub_;
  std::map<std::string, Eigen::Vector3d> gnss_antenna_;  ///< antenna in the base, by fix frame
  bool gnss_antenna_warned_ = false;
  std::optional<strataslam::BaroSample> last_baro_reference_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr ext_odom_sub_;
  rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr ext_tf_sub_;
  struct Frame {
    Timestamp stamp, common;  ///< as sent, and on the common clock (`time_offset`)
    std::function<void()> process;
  };
  std::deque<Frame> frame_queue_;         ///< frames waiting for the external odometry or the IMU
  strataslam_ros::SweepHold sweep_hold_;  ///< scans waiting for the IMU to cover their sweep
  Timestamp newest_frame_ = 0, last_ext_stamp_ = 0, last_imu_stamp_ = 0;  ///< on the common clock
  bool ext_tf_reported_ = false, ext_odom_warned_ = false;
  std::optional<Timestamp> first_unodometered_;  ///< first frame without external odometry
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr save_srv_, session_srv_, discard_srv_;
  std::atomic<bool> discard_on_stop_{false};  ///< ~/discard_map: no save when the node stops
  rclcpp::TimerBase::SharedPtr autosave_timer_;
  std::string autosave_dir_;  ///< where this run autosaves, named by the first autosave
  size_t keyframes_at_autosave_ = 0;
  // Of the saves, one after the other (the saves' thread, or the node once `saves_` has waited).
  std::string saved_dir_;                      ///< the last ~/save_map's
  std::map<std::string, size_t> map_written_;  ///< times, by folder
  std::vector<float> frame_ms_;                ///< each frame's processing, for time_summary
  rclcpp::Service<strataslam_msgs::srv::MarkFloorChange>::SharedPtr mark_srv_;
  rclcpp::TimerBase::SharedPtr cloud_timer_;
  strataslam_ros::SaveQueue saves_;  ///< the last member: its saves end before the rest goes
};

}  // namespace strataslam_ros

RCLCPP_COMPONENTS_REGISTER_NODE(strataslam_ros::StrataslamNode)
