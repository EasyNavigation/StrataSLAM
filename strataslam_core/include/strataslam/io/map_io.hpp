#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <array>
#include <cmath>
#include <functional>
#include <limits>
#include <map>
#include <optional>
#include <string>
#include <vector>

#include "strataslam/common/result.hpp"
#include "strataslam/common/types.hpp"
#include "strataslam/floors/transition.hpp"
#include "strataslam/geo/geodesy.hpp"
#include "strataslam/io/payloads.hpp"
#include "strataslam/io/point_cloud.hpp"
#include "strataslam/sensors/measurements.hpp"

namespace strataslam {

/// A scan where the map already had a keyframe, placed by the keyframe it was anchored on
/// (ADR-0135): the route driven again, which added no keyframe, stays in the trajectory.
struct RevisitRecord {
  Timestamp stamp_ns = 0;
  KeyframeId anchor = 0;
  Eigen::Vector3d t = Eigen::Vector3d::Zero();            ///< in the floor frame
  Eigen::Quaterniond q = Eigen::Quaterniond::Identity();  ///< (x, y, z, w) on disk

  bool operator==(const RevisitRecord& o) const {
    return stamp_ns == o.stamp_ns && anchor == o.anchor && t == o.t && q.coeffs() == o.q.coeffs();
  }
};

struct KeyframeRecord {
  KeyframeId id = 0;
  Timestamp stamp_ns = 0;
  SessionId session = 0;
  Eigen::Vector3d t = Eigen::Vector3d::Zero();            ///< in the floor frame
  Eigen::Quaterniond q = Eigen::Quaterniond::Identity();  ///< (x, y, z, w) on disk

  bool operator==(const KeyframeRecord& o) const {
    return id == o.id && stamp_ns == o.stamp_ns && session == o.session && t == o.t &&
           q.coeffs() == o.q.coeffs();
  }
};

struct EdgeRecord {
  std::string type;  ///< e.g. "odometry", "loop", "baro"
  KeyframeId from = 0, to = 0;
  std::vector<double> measurement;
  uint32_t info_dim = 0;
  std::vector<double> information;  ///< upper triangle, row-major, info_dim*(info_dim+1)/2

  bool operator==(const EdgeRecord& o) const {
    return type == o.type && from == o.from && to == o.to && measurement == o.measurement &&
           info_dim == o.info_dim && information == o.information;
  }
};

struct FloorMetadata {
  FloorId id = 0;
  Eigen::Vector3d gravity = Eigen::Vector3d(0, 0, -1);  ///< unit vector, floor frame
  Eigen::Vector3d ground_normal = Eigen::Vector3d(0, 0, 1);
  std::optional<double> reference_pressure_pa;
  std::vector<std::string> sensors;
  std::vector<SessionId> sessions;
  double alignment_residual_rad = 0.0;  ///< gravity alignment residual at submap close
  std::optional<double> altitude_m;     ///< estimated height of the floor frame above floor 0
  /// Frame of the per-keyframe clouds (`clouds/<id>.pcd`): "base", the keyframe's base frame,
  /// placed in the floor by the keyframe's pose alone. Maps written before the field have
  /// "sensor": the frame of the sensor that took them, whose mounting the map does not record.
  std::string cloud_frame = "base";
  /// Where the odometry left the floor, as the live view draws it: T_map_floor as (yaw rad, x, y,
  /// z m) in the frame of the lowest floor of the map, gravity-aligned. `strataslam fuse` refines
  /// it (fused/floor_transforms.yaml). Absent in maps written before the field (ADR-0064).
  std::optional<Eigen::Vector4d> placement;
  /// False when the run did not place the floor: reached across a turn nothing measured, or from
  /// such a floor (ADR-0168), `placement` is where the odometry left it, its heading and place
  /// against the other floors unknown. Left out of the map frame (`global_cloud.pcd`) until the
  /// fusion or anchors place it (ADR-0170). Written only when false.
  bool placed = true;
  /// False when nothing measured the floor's height above floor 0: opened by a change nothing
  /// measured, a storey up by a guess (ADR-0167), or reached from such a floor. Its `altitude_m`
  /// and the height of its `placement` are that guess until anchors or the fusion measure it
  /// (ADR-0174). Written only when false.
  bool height_known = true;
  /// Keyframes of the floor that are no place: not candidates of its loops and relocalizations
  /// (taken in an elevator's cabin, ADR-0107, or mid-climb). A run that continues the map keeps
  /// them so (re-audit CIERRE-14, ADR-0179). Written only when some are.
  std::vector<KeyframeId> not_places;
  /// Where the sensor of `clouds/` and that of `depth_clouds/` sit in the base frame (m): the
  /// origin of their rays, for the free space of an occupancy grid (ADR-0068). Absent in maps
  /// written before the fields, and `depth_origin` when the floor has no depth clouds.
  std::optional<Eigen::Vector3d> cloud_origin, depth_origin;

  bool operator==(const FloorMetadata& o) const {
    return id == o.id && gravity == o.gravity && ground_normal == o.ground_normal &&
           reference_pressure_pa == o.reference_pressure_pa && sensors == o.sensors &&
           sessions == o.sessions && alignment_residual_rad == o.alignment_residual_rad &&
           altitude_m == o.altitude_m && cloud_frame == o.cloud_frame && placement == o.placement &&
           placed == o.placed && height_known == o.height_known && not_places == o.not_places &&
           cloud_origin == o.cloud_origin && depth_origin == o.depth_origin;
  }
};

/// A GNSS fix on a floor's trajectory (`gps.csv`, ADR-0191): the fix as received, the keyframe
/// nearest to it in time, where its antenna was in the floor frame (the trajectory interpolated at
/// its stamp), its residual against the georeference (m: horizontal, and vertical with its sign;
/// NaN when the map is not georeferenced) and whether the georeference used it.
struct GnssRecord {
  GnssFix fix;
  KeyframeId keyframe = 0;
  Eigen::Vector3d antenna_in_floor = Eigen::Vector3d::Zero();
  double residual_horizontal_m = std::numeric_limits<double>::quiet_NaN();
  double residual_vertical_m = std::numeric_limits<double>::quiet_NaN();
  bool used = false;

  bool operator==(const GnssRecord& o) const {
    const auto same = [](double a, double b) { return a == b || (std::isnan(a) && std::isnan(b)); };
    return fix == o.fix && keyframe == o.keyframe && antenna_in_floor == o.antenna_in_floor &&
           same(residual_horizontal_m, o.residual_horizontal_m) &&
           same(residual_vertical_m, o.residual_vertical_m) && used == o.used;
  }
};

struct FloorData {
  FloorMetadata metadata;
  std::vector<KeyframeRecord> keyframes;
  /// Written only when present (`revisits.csv`).
  std::vector<RevisitRecord> revisits;
  std::vector<EdgeRecord> edges;
  std::map<KeyframeId, PointCloud> clouds;
  /// A planar scanner's keyframes with a camera: the depth image's cloud in the keyframe's base
  /// frame, with its colours (ADR-0068). Empty otherwise; written only when present.
  std::map<KeyframeId, PointCloud> depth_clouds;
  std::map<KeyframeId, VisualPayload> visual;
  std::map<KeyframeId, LidarPayload> lidar;
  std::optional<PointCloud> floor_cloud;
  /// The GNSS fixes taken on the floor (`gps.csv`, ADR-0191). Written only when present.
  std::vector<GnssRecord> gnss;
  /// The keyframes the odometry did not track well (ADR-0193): "degraded" (a weak registration,
  /// or the robot's odometry carrying it) or "lost". Written only when there are some
  /// (`unreliable.csv`).
  std::map<KeyframeId, std::string> unreliable;

  bool operator==(const FloorData& o) const {
    return metadata == o.metadata && keyframes == o.keyframes && revisits == o.revisits &&
           edges == o.edges && clouds == o.clouds && depth_clouds == o.depth_clouds &&
           visual == o.visual && lidar == o.lidar && floor_cloud == o.floor_cloud &&
           gnss == o.gnss && unreliable == o.unreliable;
  }
};

/// Where the map is on the Earth (`georef.yaml`, ADR-0191), fitted to the GNSS fixes of its floors:
/// the map frame's origin on WGS84, and its x axis's heading, counterclockwise from east, in the
/// plane tangent there (east, north, up). A point (x, y, z) of the map is at east, north, up
/// (x cos h - y sin h, x sin h + y cos h, z) of the origin. `covariance` is that of (heading rad,
/// east m, north m, up m) of the origin, from the fixes' residuals. When the fixes do not place
/// it, `georeferenced` is false and `reason` says why; the rest is then not written.
struct Georeference {
  bool georeferenced = false;
  std::string reason;
  Geodetic origin;
  double heading_deg = 0.0;
  Eigen::Matrix4d covariance = Eigen::Matrix4d::Zero();
  /// The origin in its UTM zone, and the x axis's heading counterclockwise from the grid's east
  /// (the tangent plane's heading plus the grid convergence there).
  Utm utm;
  double utm_heading_deg = 0.0;
  /// Fixes received, placed on a floor's trajectory, and used (agreeing with the fit), the used
  /// ones by kind (plain fix, SBAS, GBAS such as RTK), and the span of the used ones on the map
  /// (m): what the fit rests on.
  size_t fixes_received = 0, fixes_on_trajectory = 0, fixes_used = 0;
  std::array<size_t, 3> used_by_status{};
  double span_m = 0.0;
  /// The used fixes' residuals (m): horizontal median, RMS and largest, and vertical RMS.
  double residual_horizontal_median_m = 0.0, residual_horizontal_rms_m = 0.0,
         residual_horizontal_max_m = 0.0, residual_vertical_rms_m = 0.0;
  /// Their correlation from one fix to the next (lag one, 0-1), horizontal and vertical: the
  /// covariance is widened by it.
  double residual_correlation_horizontal = 0.0, residual_correlation_vertical = 0.0;

  bool operator==(const Georeference& o) const {
    return georeferenced == o.georeferenced && reason == o.reason &&
           origin.latitude_deg == o.origin.latitude_deg &&
           origin.longitude_deg == o.origin.longitude_deg &&
           origin.altitude_m == o.origin.altitude_m && heading_deg == o.heading_deg &&
           covariance == o.covariance && utm.zone == o.utm.zone && utm.north == o.utm.north &&
           utm.epsg == o.utm.epsg && utm.easting == o.utm.easting &&
           utm.northing == o.utm.northing && utm_heading_deg == o.utm_heading_deg &&
           fixes_received == o.fixes_received && fixes_on_trajectory == o.fixes_on_trajectory &&
           fixes_used == o.fixes_used && used_by_status == o.used_by_status && span_m == o.span_m &&
           residual_horizontal_median_m == o.residual_horizontal_median_m &&
           residual_horizontal_rms_m == o.residual_horizontal_rms_m &&
           residual_horizontal_max_m == o.residual_horizontal_max_m &&
           residual_vertical_rms_m == o.residual_vertical_rms_m &&
           residual_correlation_horizontal == o.residual_correlation_horizontal &&
           residual_correlation_vertical == o.residual_correlation_vertical;
  }
};

struct MapData {
  std::string strataslam_version;
  uint32_t format_version = kMapFormatVersion;
  std::string profile_yaml;  ///< verbatim copy of the profile used for capture
  /// The calibration the run used, as it ended (`calibration.yaml`): the extrinsics, and what was
  /// learned of the IMU (mounting, sign, scale, offsets). Empty in maps written before it.
  std::string calibration_yaml;
  std::vector<TransitionRecord> transitions;
  std::vector<FloorData> floors;
  /// Written when the run had GNSS fixes (`georef.yaml`, ADR-0191).
  std::optional<Georeference> georef;
  /// Saved while the robot's floor was not known: on stairs, in an elevator, or lost since. The
  /// floor it went to may not be in the map (ADR-0283). Written only when true.
  bool floor_change_open = false;

  bool operator==(const MapData& o) const {
    return strataslam_version == o.strataslam_version && format_version == o.format_version &&
           profile_yaml == o.profile_yaml && calibration_yaml == o.calibration_yaml &&
           transitions == o.transitions && floors == o.floors && georef == o.georef &&
           floor_change_open == o.floor_change_open;
  }
};

namespace detail {
/// For tests: called by `write_map` once the new map is written and flushed, before it takes the
/// old one's place.
extern std::function<void()> write_map_before_swap;
/// For tests: the map's folder taken as a mount point.
extern bool write_map_mounted;
}  // namespace detail

/// Writes `map` into `dir` (created if needed). Floor ids must be >= 0 and unique. When every
/// floor with a cloud has a `placement`, also `global_cloud.pcd`: the floor clouds placed by it,
/// the building as the live view shows it at the end of the run. The map replaces a map already
/// in `dir` whole, or not at all (files of the user's there are kept); a directory that is not
/// empty and holds no map is refused.
Result<void> write_map(const std::string& dir, const MapData& map);
/// The folder of floor `id` in a map: "floor_007".
std::string floor_directory(FloorId id);
/// The floor clouds of `map` in the frame of its lowest floor, each placed by its `placement`;
/// nullopt when a floor with a cloud has none (a map written before the field).
std::optional<PointCloud> placed_global_cloud(const MapData& map);
/// `georef.yaml`'s text for `g` (ADR-0191): written with the map, and by `strataslam fuse` with the
/// floors it placed.
std::string georef_to_yaml(const Georeference& g);
/// Reads a map directory; unknown format versions are rejected with a clear error, and so is a map
/// that lacks something its manifest counts (an edge, a keyframe's cloud, a transition: ADR-0284).
Result<MapData> read_map(const std::string& dir);

}  // namespace strataslam
