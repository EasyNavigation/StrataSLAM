#include "strataslam/io/map_io.hpp"

#include <fcntl.h>
#include <sys/stat.h>
#include <unistd.h>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <atomic>
#include <charconv>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <functional>
#include <limits>
#include <optional>
#include <set>
#include <sstream>
#include <stdexcept>

namespace fs = std::filesystem;

namespace strataslam {
namespace {

// Exceptions are used only inside this file and converted to Result at the API boundary.
struct IoError : std::runtime_error {
  using std::runtime_error::runtime_error;
};

std::string fmt_double(double v) {
  char buf[64];
  const auto r = std::to_chars(buf, buf + sizeof(buf), v);  // shortest round-trip form
  return std::string(buf, r.ptr);
}

double parse_double(const std::string& s, const std::string& where) {
  double v = 0;
  const auto r = std::from_chars(s.data(), s.data() + s.size(), v);
  if (r.ec != std::errc() || r.ptr != s.data() + s.size()) {
    throw IoError(where + ": invalid number \"" + s + "\"");
  }
  // No writer writes one: a NaN pose made the evaluation's ATE NaN and the export drop the floor,
  // both without an error (audit ROB-07).
  if (!std::isfinite(v)) throw IoError(where + ": \"" + s + "\" is not a finite number");
  return v;
}

uint64_t parse_u64(const std::string& s, const std::string& where) {
  uint64_t v = 0;
  const auto r = std::from_chars(s.data(), s.data() + s.size(), v);
  if (r.ec != std::errc() || r.ptr != s.data() + s.size()) {
    throw IoError(where + ": invalid integer \"" + s + "\"");
  }
  return v;
}

int64_t parse_i64(const std::string& s, const std::string& where) {
  int64_t v = 0;
  const auto r = std::from_chars(s.data(), s.data() + s.size(), v);
  if (r.ec != std::errc() || r.ptr != s.data() + s.size()) {
    throw IoError(where + ": invalid integer \"" + s + "\"");
  }
  return v;
}

std::vector<std::string> split(const std::string& s, char sep) {
  std::vector<std::string> out;
  std::string cur;
  std::istringstream ss(s);
  while (std::getline(ss, cur, sep)) out.push_back(cur);
  if (!s.empty() && s.back() == sep) out.emplace_back();
  return out;
}

std::string join_doubles(const std::vector<double>& v) {
  std::string s;
  for (size_t i = 0; i < v.size(); ++i) s += (i ? ";" : "") + fmt_double(v[i]);
  return s;
}

std::string floor_dir_name(FloorId id) {
  char buf[32];
  std::snprintf(buf, sizeof(buf), "floor_%03d", id);
  return buf;
}

std::string read_text(const fs::path& p) {
  std::ifstream in(p, std::ios::binary);
  if (!in) throw IoError(p.string() + ": cannot open");
  std::stringstream ss;
  ss << in.rdbuf();
  return ss.str();
}

void write_text(const fs::path& p, const std::string& text) {
  std::ofstream out(p, std::ios::binary);
  if (!out) throw IoError(p.string() + ": cannot open for writing");
  out << text;
  out.close();  // what the buffer holds is written here: a full disk shows now or never
  if (!out) throw IoError(p.string() + ": write failed");
}

void check(const Result<void>& r) {
  if (!r) throw IoError(r.error().message);
}

template <typename T>
T unwrap(Result<T> r) {
  if (!r) throw IoError(r.error().message);
  return std::move(r.value());
}

void setup_emitter(YAML::Emitter& out) { out.SetDoublePrecision(17); }

void emit_vec3(YAML::Emitter& out, const Eigen::Vector3d& v) {
  out << YAML::Flow << YAML::BeginSeq << v.x() << v.y() << v.z() << YAML::EndSeq;
}

Eigen::Vector3d read_vec3(const YAML::Node& n, const std::string& where) {
  if (!n.IsSequence() || n.size() != 3) throw IoError(where + ": expected 3 numbers");
  return {n[0].as<double>(), n[1].as<double>(), n[2].as<double>()};
}

// ---- transitions.yaml ----

std::string transitions_to_yaml(const std::vector<TransitionRecord>& list) {
  YAML::Emitter out;
  setup_emitter(out);
  out << YAML::BeginMap << YAML::Key << "transitions" << YAML::Value << YAML::BeginSeq;
  for (const auto& t : list) {
    out << YAML::BeginMap;
    out << YAML::Key << "type" << YAML::Value << to_string(t.type);
    out << YAML::Key << "from" << YAML::Value << t.from;
    out << YAML::Key << "to" << YAML::Value << t.to;
    out << YAML::Key << "kf_before" << YAML::Value << t.kf_before;
    out << YAML::Key << "kf_after" << YAML::Value << t.kf_after;
    out << YAML::Key << "delta_z" << YAML::Value;
    if (t.delta_z)
      out << *t.delta_z;
    else
      out << YAML::Null;
    if (t.height_source != HeightSource::Unknown)
      out << YAML::Key << "height_source" << YAML::Value << to_string(t.height_source);
    out << YAML::Key << "covariance" << YAML::Value << YAML::Flow << YAML::BeginSeq;
    for (int r = 0; r < 4; ++r)
      for (int c = 0; c < 4; ++c) out << t.covariance(r, c);
    out << YAML::EndSeq;
    out << YAML::Key << "continuous_tracking" << YAML::Value << t.continuous_tracking;
    out << YAML::Key << "relative" << YAML::Value;
    if (t.relative) {
      out << YAML::Flow << YAML::BeginSeq;
      for (double v : *t.relative) out << v;
      out << YAML::EndSeq;
    } else {
      out << YAML::Null;
    }
    // Written only when known: a reader of an older map finds neither.
    if (t.blind_point) {
      out << YAML::Key << "blind_point" << YAML::Value << YAML::Flow << YAML::BeginSeq;
      for (double v : *t.blind_point) out << v;
      out << YAML::EndSeq;
      out << YAML::Key << "blind_reach_m" << YAML::Value << t.blind_reach_m;
    }
    // Where it is on the plan (ADR-0193), also only when known.
    for (const auto& [key, at] : {std::pair{"at_from", &t.at_from}, std::pair{"at_to", &t.at_to}}) {
      if (!*at) continue;
      out << YAML::Key << key << YAML::Value << YAML::Flow << YAML::BeginSeq;
      for (double v : **at) out << v;
      out << YAML::EndSeq;
    }
    if (!t.transit.empty()) {
      out << YAML::Key << "transit" << YAML::Value << YAML::Flow << YAML::BeginSeq;
      for (KeyframeId id : t.transit) out << id;
      out << YAML::EndSeq;
    }
    out << YAML::EndMap;
  }
  out << YAML::EndSeq << YAML::EndMap;
  return out.c_str();
}

std::vector<TransitionRecord> transitions_from_yaml(const std::string& text) {
  const YAML::Node root = YAML::Load(text);
  std::vector<TransitionRecord> list;
  for (const auto& n : root["transitions"]) {
    TransitionRecord t;
    if (!parse_transition_type(n["type"].as<std::string>(), &t.type)) {
      throw IoError("transitions.yaml: unknown transition type");
    }
    t.from = n["from"].as<FloorId>();
    t.to = n["to"].as<FloorId>();
    t.kf_before = n["kf_before"].as<KeyframeId>();
    t.kf_after = n["kf_after"].as<KeyframeId>();
    if (!n["delta_z"].IsNull()) t.delta_z = n["delta_z"].as<double>();
    // Only information: a source of a later version is read as unknown, not refused.
    if (const YAML::Node h = n["height_source"]; h.IsDefined() && !h.IsNull())
      parse_height_source(h.as<std::string>(), &t.height_source);
    const YAML::Node cov = n["covariance"];
    if (!cov.IsSequence() || cov.size() != 16)
      throw IoError("transitions.yaml: covariance needs 16 values");
    for (int i = 0; i < 16; ++i) t.covariance(i / 4, i % 4) = cov[i].as<double>();
    t.continuous_tracking = n["continuous_tracking"].as<bool>();
    if (n["relative"].IsDefined() && !n["relative"].IsNull()) {
      const YAML::Node r = n["relative"];
      if (!r.IsSequence() || r.size() != 4)
        throw IoError("transitions.yaml: relative needs 4 values");
      t.relative = std::array<double, 4>{r[0].as<double>(), r[1].as<double>(), r[2].as<double>(),
                                         r[3].as<double>()};
    }
    if (n["blind_point"].IsDefined() && !n["blind_point"].IsNull()) {
      const YAML::Node b = n["blind_point"];
      if (!b.IsSequence() || b.size() != 3)
        throw IoError("transitions.yaml: blind_point needs 3 values");
      t.blind_point =
          std::array<double, 3>{b[0].as<double>(), b[1].as<double>(), b[2].as<double>()};
      t.blind_reach_m = n["blind_reach_m"].IsDefined() ? n["blind_reach_m"].as<double>() : 0.0;
    }
    for (const auto& [key, at] : {std::pair{"at_from", &t.at_from}, std::pair{"at_to", &t.at_to}}) {
      const YAML::Node a = n[key];
      if (!a.IsDefined() || a.IsNull()) continue;
      if (!a.IsSequence() || a.size() != 3)
        throw IoError(std::string("transitions.yaml: ") + key + " needs 3 values");
      *at = std::array<double, 3>{a[0].as<double>(), a[1].as<double>(), a[2].as<double>()};
    }
    if (const YAML::Node tr = n["transit"]; tr.IsDefined() && !tr.IsNull()) {
      if (!tr.IsSequence()) throw IoError("transitions.yaml: transit is a list of keyframes");
      for (const auto& k : tr) t.transit.push_back(k.as<KeyframeId>());
    }
    list.push_back(t);
  }
  return list;
}

// ---- floor metadata ----

std::string metadata_to_yaml(const FloorMetadata& m) {
  YAML::Emitter out;
  setup_emitter(out);
  out << YAML::BeginMap;
  out << YAML::Key << "floor_id" << YAML::Value << m.id;
  out << YAML::Key << "gravity" << YAML::Value;
  emit_vec3(out, m.gravity);
  out << YAML::Key << "ground_normal" << YAML::Value;
  emit_vec3(out, m.ground_normal);
  out << YAML::Key << "reference_pressure_pa" << YAML::Value;
  if (m.reference_pressure_pa)
    out << *m.reference_pressure_pa;
  else
    out << YAML::Null;
  out << YAML::Key << "sensors" << YAML::Value << YAML::Flow << YAML::BeginSeq;
  for (const auto& s : m.sensors) out << s;
  out << YAML::EndSeq;
  out << YAML::Key << "sessions" << YAML::Value << YAML::Flow << YAML::BeginSeq;
  for (auto s : m.sessions) out << s;
  out << YAML::EndSeq;
  out << YAML::Key << "alignment_residual_rad" << YAML::Value << m.alignment_residual_rad;
  out << YAML::Key << "altitude_m" << YAML::Value;
  if (m.altitude_m)
    out << *m.altitude_m;
  else
    out << YAML::Null;
  out << YAML::Key << "cloud_frame" << YAML::Value << m.cloud_frame;
  out << YAML::Key << "placement" << YAML::Value;
  if (m.placement) {
    out << YAML::BeginMap << YAML::Key << "theta" << YAML::Value << (*m.placement)(0) << YAML::Key
        << "t" << YAML::Value;
    emit_vec3(out, m.placement->tail<3>());
    out << YAML::EndMap;
  } else {
    out << YAML::Null;
  }
  if (!m.placed) out << YAML::Key << "placed" << YAML::Value << false;
  if (!m.height_known) out << YAML::Key << "height_known" << YAML::Value << false;
  if (!m.not_places.empty()) {
    out << YAML::Key << "not_places" << YAML::Value << YAML::Flow << YAML::BeginSeq;
    for (const KeyframeId id : m.not_places) out << id;
    out << YAML::EndSeq;
  }
  // Written only when known: a reader of an older map finds neither.
  if (m.cloud_origin) {
    out << YAML::Key << "cloud_origin" << YAML::Value;
    emit_vec3(out, *m.cloud_origin);
  }
  if (m.depth_origin) {
    out << YAML::Key << "depth_origin" << YAML::Value;
    emit_vec3(out, *m.depth_origin);
  }
  out << YAML::EndMap;
  return out.c_str();
}

FloorMetadata metadata_from_yaml(const std::string& text) {
  const YAML::Node n = YAML::Load(text);
  FloorMetadata m;
  m.id = n["floor_id"].as<FloorId>();
  m.gravity = read_vec3(n["gravity"], "metadata.gravity");
  m.ground_normal = read_vec3(n["ground_normal"], "metadata.ground_normal");
  if (!n["reference_pressure_pa"].IsNull()) {
    m.reference_pressure_pa = n["reference_pressure_pa"].as<double>();
  }
  for (const auto& s : n["sensors"]) m.sensors.push_back(s.as<std::string>());
  for (const auto& s : n["sessions"]) m.sessions.push_back(s.as<SessionId>());
  m.alignment_residual_rad = n["alignment_residual_rad"].as<double>();
  if (n["altitude_m"].IsDefined() && !n["altitude_m"].IsNull())
    m.altitude_m = n["altitude_m"].as<double>();
  // Absent in maps written before the field: their clouds are in the sensor frame.
  m.cloud_frame = n["cloud_frame"].IsDefined() ? n["cloud_frame"].as<std::string>() : "sensor";
  if (m.cloud_frame != "base" && m.cloud_frame != "sensor")
    throw IoError("metadata.cloud_frame: expected base or sensor, not '" + m.cloud_frame + "'");
  // Absent in maps written before the field, null when the floor was not placed.
  if (n["placement"].IsDefined() && !n["placement"].IsNull()) {
    const YAML::Node pl = n["placement"];
    if (!pl.IsMap() || !pl["theta"].IsDefined())
      throw IoError("metadata.placement: expected {theta, t: [x, y, z]}");
    Eigen::Vector4d v;
    v << pl["theta"].as<double>(), read_vec3(pl["t"], "metadata.placement.t");
    if (!v.allFinite()) throw IoError("metadata.placement: not finite");
    m.placement = v;
  }
  if (!m.gravity.allFinite() || !m.ground_normal.allFinite() ||
      !std::isfinite(m.alignment_residual_rad) || (m.altitude_m && !std::isfinite(*m.altitude_m)) ||
      (m.reference_pressure_pa && !std::isfinite(*m.reference_pressure_pa)))
    throw IoError("metadata: a number that is not finite");
  m.placed = !n["placed"].IsDefined() || n["placed"].IsNull() || n["placed"].as<bool>();
  m.height_known =
      !n["height_known"].IsDefined() || n["height_known"].IsNull() || n["height_known"].as<bool>();
  if (n["not_places"].IsDefined() && !n["not_places"].IsNull())
    for (const auto& id : n["not_places"]) m.not_places.push_back(id.as<KeyframeId>());
  for (const auto& [key, field] :
       {std::pair{"cloud_origin", &m.cloud_origin}, std::pair{"depth_origin", &m.depth_origin}}) {
    if (!n[key].IsDefined() || n[key].IsNull()) continue;
    const Eigen::Vector3d v = read_vec3(n[key], std::string("metadata.") + key);
    if (!v.allFinite()) throw IoError(std::string("metadata.") + key + ": not finite");
    *field = v;
  }
  return m;
}

// ---- georef.yaml (ADR-0191) ----

std::string georef_yaml(const Georeference& g) {
  YAML::Emitter out;
  setup_emitter(out);
  out << YAML::BeginMap;
  out << YAML::Key << "georeferenced" << YAML::Value << g.georeferenced;
  if (!g.georeferenced) out << YAML::Key << "reason" << YAML::Value << g.reason;
  if (g.georeferenced) {
    out << YAML::Key << "origin" << YAML::Value << YAML::BeginMap;
    out << YAML::Key << "latitude_deg" << YAML::Value << g.origin.latitude_deg;
    out << YAML::Key << "longitude_deg" << YAML::Value << g.origin.longitude_deg;
    out << YAML::Key << "altitude_m" << YAML::Value << g.origin.altitude_m;
    out << YAML::EndMap;
    out << YAML::Key << "heading_deg" << YAML::Value << g.heading_deg;
    out << YAML::Key << "covariance" << YAML::Value << YAML::Flow << YAML::BeginSeq;
    for (int r = 0; r < 4; ++r)
      for (int c = 0; c < 4; ++c) out << g.covariance(r, c);
    out << YAML::EndSeq;
    const auto sd = [&](int i) { return std::sqrt(std::max(g.covariance(i, i), 0.0)); };
    out << YAML::Key << "sigma" << YAML::Value << YAML::BeginMap;
    out << YAML::Key << "heading_deg" << YAML::Value << sd(0) * 180.0 / 3.14159265358979323846;
    out << YAML::Key << "east_m" << YAML::Value << sd(1);
    out << YAML::Key << "north_m" << YAML::Value << sd(2);
    out << YAML::Key << "up_m" << YAML::Value << sd(3);
    out << YAML::EndMap;
    out << YAML::Key << "utm" << YAML::Value << YAML::BeginMap;
    out << YAML::Key << "zone" << YAML::Value << g.utm.zone;
    out << YAML::Key << "hemisphere" << YAML::Value << (g.utm.north ? "north" : "south");
    out << YAML::Key << "epsg" << YAML::Value << g.utm.epsg;
    out << YAML::Key << "easting" << YAML::Value << g.utm.easting;
    out << YAML::Key << "northing" << YAML::Value << g.utm.northing;
    out << YAML::Key << "heading_deg" << YAML::Value << g.utm_heading_deg;
    out << YAML::EndMap;
  }
  out << YAML::Key << "fixes" << YAML::Value << YAML::BeginMap;
  out << YAML::Key << "received" << YAML::Value << g.fixes_received;
  out << YAML::Key << "on_trajectory" << YAML::Value << g.fixes_on_trajectory;
  out << YAML::Key << "used" << YAML::Value << g.fixes_used;
  if (g.georeferenced) {
    out << YAML::Key << "used_fix" << YAML::Value << g.used_by_status[0];
    out << YAML::Key << "used_sbas" << YAML::Value << g.used_by_status[1];
    out << YAML::Key << "used_gbas" << YAML::Value << g.used_by_status[2];
  }
  out << YAML::EndMap;
  if (g.georeferenced) {
    out << YAML::Key << "span_m" << YAML::Value << g.span_m;
    out << YAML::Key << "residuals" << YAML::Value << YAML::BeginMap;
    out << YAML::Key << "horizontal_median_m" << YAML::Value << g.residual_horizontal_median_m;
    out << YAML::Key << "horizontal_rms_m" << YAML::Value << g.residual_horizontal_rms_m;
    out << YAML::Key << "horizontal_max_m" << YAML::Value << g.residual_horizontal_max_m;
    out << YAML::Key << "vertical_rms_m" << YAML::Value << g.residual_vertical_rms_m;
    out << YAML::Key << "horizontal_correlation" << YAML::Value
        << g.residual_correlation_horizontal;
    out << YAML::Key << "vertical_correlation" << YAML::Value << g.residual_correlation_vertical;
    out << YAML::EndMap;
  }
  out << YAML::EndMap;
  return out.c_str();
}

Georeference georef_from_yaml(const std::string& text) {
  const YAML::Node n = YAML::Load(text);
  if (!n.IsMap() || !n["georeferenced"].IsDefined())
    throw IoError("georef.yaml: expected a map with georeferenced");
  Georeference g;
  g.georeferenced = n["georeferenced"].as<bool>();
  const YAML::Node fx = n["fixes"];
  if (fx.IsDefined()) {
    g.fixes_received = fx["received"].as<size_t>();
    g.fixes_on_trajectory = fx["on_trajectory"].as<size_t>();
    g.fixes_used = fx["used"].as<size_t>();
  }
  if (!g.georeferenced) {
    if (n["reason"].IsDefined()) g.reason = n["reason"].as<std::string>();
    return g;
  }
  const YAML::Node o = n["origin"];
  g.origin = {o["latitude_deg"].as<double>(), o["longitude_deg"].as<double>(),
              o["altitude_m"].as<double>()};
  g.heading_deg = n["heading_deg"].as<double>();
  const YAML::Node c = n["covariance"];
  if (!c.IsSequence() || c.size() != 16) throw IoError("georef.yaml: covariance needs 16 numbers");
  for (int k = 0; k < 16; ++k) g.covariance(k / 4, k % 4) = c[k].as<double>();
  const YAML::Node u = n["utm"];
  g.utm.zone = u["zone"].as<int>();
  g.utm.north = u["hemisphere"].as<std::string>() == "north";
  g.utm.epsg = u["epsg"].as<int>();
  g.utm.easting = u["easting"].as<double>();
  g.utm.northing = u["northing"].as<double>();
  g.utm_heading_deg = u["heading_deg"].as<double>();
  g.used_by_status = {fx["used_fix"].as<size_t>(), fx["used_sbas"].as<size_t>(),
                      fx["used_gbas"].as<size_t>()};
  g.span_m = n["span_m"].as<double>();
  const YAML::Node r = n["residuals"];
  g.residual_horizontal_median_m = r["horizontal_median_m"].as<double>();
  g.residual_horizontal_rms_m = r["horizontal_rms_m"].as<double>();
  g.residual_horizontal_max_m = r["horizontal_max_m"].as<double>();
  g.residual_vertical_rms_m = r["vertical_rms_m"].as<double>();
  g.residual_correlation_horizontal = r["horizontal_correlation"].as<double>();
  g.residual_correlation_vertical = r["vertical_correlation"].as<double>();
  const bool finite = std::isfinite(g.origin.latitude_deg) &&
                      std::isfinite(g.origin.longitude_deg) && std::isfinite(g.origin.altitude_m) &&
                      std::isfinite(g.heading_deg) && g.covariance.allFinite();
  if (!finite) throw IoError("georef.yaml: a number that is not finite");
  return g;
}

// ---- CSV ----

constexpr const char* kKeyframesHeader = "id,stamp_ns,session,x,y,z,qx,qy,qz,qw";
constexpr const char* kEdgesHeader = "type,from,to,measurement,info_dim,information";

std::string keyframes_to_csv(const std::vector<KeyframeRecord>& kfs) {
  std::string s = std::string(kKeyframesHeader) + "\n";
  for (const auto& k : kfs) {
    s += std::to_string(k.id) + "," + std::to_string(k.stamp_ns) + "," + std::to_string(k.session);
    for (double v : {k.t.x(), k.t.y(), k.t.z(), k.q.x(), k.q.y(), k.q.z(), k.q.w()}) {
      s += "," + fmt_double(v);
    }
    s += "\n";
  }
  return s;
}

std::vector<KeyframeRecord> keyframes_from_csv(const std::string& text, const std::string& where) {
  std::istringstream in(text);
  std::string line;
  std::getline(in, line);
  if (line != kKeyframesHeader) throw IoError(where + ": unexpected header");
  std::vector<KeyframeRecord> out;
  while (std::getline(in, line)) {
    if (line.empty()) continue;
    const auto f = split(line, ',');
    if (f.size() != 10) throw IoError(where + ": expected 10 columns");
    KeyframeRecord k;
    k.id = parse_u64(f[0], where);
    k.stamp_ns = parse_i64(f[1], where);
    k.session = static_cast<SessionId>(parse_u64(f[2], where));
    k.t = {parse_double(f[3], where), parse_double(f[4], where), parse_double(f[5], where)};
    // Parsed before assigning: a parse error thrown inside Eigen's comma initializer would abort.
    const double qx = parse_double(f[6], where), qy = parse_double(f[7], where),
                 qz = parse_double(f[8], where), qw = parse_double(f[9], where);
    k.q = Eigen::Quaterniond(qw, qx, qy, qz);
    out.push_back(k);
  }
  return out;
}

constexpr const char* kRevisitsHeader = "stamp_ns,anchor,x,y,z,qx,qy,qz,qw";

std::string revisits_to_csv(const std::vector<RevisitRecord>& rs) {
  std::string s = std::string(kRevisitsHeader) + "\n";
  for (const auto& r : rs) {
    s += std::to_string(r.stamp_ns) + "," + std::to_string(r.anchor);
    for (double v : {r.t.x(), r.t.y(), r.t.z(), r.q.x(), r.q.y(), r.q.z(), r.q.w()})
      s += "," + fmt_double(v);
    s += "\n";
  }
  return s;
}

std::vector<RevisitRecord> revisits_from_csv(const std::string& text, const std::string& where) {
  std::istringstream in(text);
  std::string line;
  std::getline(in, line);
  if (line != kRevisitsHeader) throw IoError(where + ": unexpected header");
  std::vector<RevisitRecord> out;
  while (std::getline(in, line)) {
    if (line.empty()) continue;
    const auto f = split(line, ',');
    if (f.size() != 9) throw IoError(where + ": expected 9 columns");
    RevisitRecord r;
    r.stamp_ns = parse_i64(f[0], where);
    r.anchor = parse_u64(f[1], where);
    r.t = {parse_double(f[2], where), parse_double(f[3], where), parse_double(f[4], where)};
    const double qx = parse_double(f[5], where), qy = parse_double(f[6], where),
                 qz = parse_double(f[7], where), qw = parse_double(f[8], where);
    r.q = Eigen::Quaterniond(qw, qx, qy, qz);
    out.push_back(r);
  }
  return out;
}

constexpr const char* kGnssHeader =
    "stamp_ns,latitude_deg,longitude_deg,altitude_m,status,cov_ee,cov_en,cov_eu,cov_nn,cov_nu,"
    "cov_uu,covariance_known,antenna_x,antenna_y,antenna_z,keyframe,x,y,z,residual_horizontal_m,"
    "residual_vertical_m,used";

/// A residual: empty when there is none (the map not georeferenced).
std::string fmt_optional(double v) { return std::isfinite(v) ? fmt_double(v) : ""; }

std::string gnss_to_csv(const std::vector<GnssRecord>& rs) {
  std::string s = std::string(kGnssHeader) + "\n";
  for (const auto& r : rs) {
    const GnssFix& f = r.fix;
    const Eigen::Matrix3d& c = f.covariance;
    s += std::to_string(f.stamp);
    for (double v : {f.latitude_deg, f.longitude_deg, f.altitude_m}) s += "," + fmt_double(v);
    s += "," + std::to_string(static_cast<int>(f.status));
    for (double v : {c(0, 0), c(0, 1), c(0, 2), c(1, 1), c(1, 2), c(2, 2)})
      s += "," + fmt_double(v);
    s += std::string(",") + (f.covariance_known ? "1" : "0");
    for (double v : {f.antenna.x(), f.antenna.y(), f.antenna.z()}) s += "," + fmt_double(v);
    s += "," + std::to_string(r.keyframe);
    for (double v : {r.antenna_in_floor.x(), r.antenna_in_floor.y(), r.antenna_in_floor.z()})
      s += "," + fmt_double(v);
    s += "," + fmt_optional(r.residual_horizontal_m) + "," + fmt_optional(r.residual_vertical_m);
    s += std::string(",") + (r.used ? "1" : "0") + "\n";
  }
  return s;
}

std::vector<GnssRecord> gnss_from_csv(const std::string& text, const std::string& where) {
  std::istringstream in(text);
  std::string line;
  std::getline(in, line);
  if (line != kGnssHeader) throw IoError(where + ": unexpected header");
  std::vector<GnssRecord> out;
  const auto flag = [&](const std::string& v) {
    if (v != "0" && v != "1") throw IoError(where + ": expected 0 or 1, not \"" + v + "\"");
    return v == "1";
  };
  while (std::getline(in, line)) {
    if (line.empty()) continue;
    const auto f = split(line, ',');
    if (f.size() != 22) throw IoError(where + ": expected 22 columns");
    GnssRecord r;
    GnssFix& x = r.fix;
    x.stamp = parse_i64(f[0], where);
    x.latitude_deg = parse_double(f[1], where);
    x.longitude_deg = parse_double(f[2], where);
    x.altitude_m = parse_double(f[3], where);
    const int64_t st = parse_i64(f[4], where);
    if (st < -1 || st > 2) throw IoError(where + ": status " + f[4] + " is not -1, 0, 1 or 2");
    x.status = static_cast<GnssFix::Status>(st);
    double c[6];
    for (int k = 0; k < 6; ++k) c[k] = parse_double(f[5 + k], where);
    x.covariance << c[0], c[1], c[2], c[1], c[3], c[4], c[2], c[4], c[5];
    x.covariance_known = flag(f[11]);
    x.antenna = {parse_double(f[12], where), parse_double(f[13], where),
                 parse_double(f[14], where)};
    r.keyframe = parse_u64(f[15], where);
    r.antenna_in_floor = {parse_double(f[16], where), parse_double(f[17], where),
                          parse_double(f[18], where)};
    r.residual_horizontal_m =
        f[19].empty() ? std::numeric_limits<double>::quiet_NaN() : parse_double(f[19], where);
    r.residual_vertical_m =
        f[20].empty() ? std::numeric_limits<double>::quiet_NaN() : parse_double(f[20], where);
    r.used = flag(f[21]);
    out.push_back(r);
  }
  return out;
}

constexpr const char* kUnreliableHeader = "keyframe,state";

std::string unreliable_to_csv(const std::map<KeyframeId, std::string>& u) {
  std::string s = std::string(kUnreliableHeader) + "\n";
  for (const auto& [id, state] : u) s += std::to_string(id) + "," + state + "\n";
  return s;
}

std::map<KeyframeId, std::string> unreliable_from_csv(const std::string& text,
                                                      const std::string& where) {
  std::istringstream in(text);
  std::string line;
  std::getline(in, line);
  if (line != kUnreliableHeader) throw IoError(where + ": unexpected header");
  std::map<KeyframeId, std::string> out;
  while (std::getline(in, line)) {
    if (line.empty()) continue;
    const auto f = split(line, ',');
    if (f.size() != 2) throw IoError(where + ": expected 2 columns");
    if (f[1] != "degraded" && f[1] != "lost")
      throw IoError(where + ": state \"" + f[1] + "\" is neither degraded nor lost");
    if (!out.emplace(parse_u64(f[0], where), f[1]).second)
      throw IoError(where + ": keyframe " + f[0] + " listed twice");
  }
  return out;
}

std::string edges_to_csv(const std::vector<EdgeRecord>& edges) {
  std::string s = std::string(kEdgesHeader) + "\n";
  for (const auto& e : edges) {
    s += e.type + "," + std::to_string(e.from) + "," + std::to_string(e.to) + "," +
         join_doubles(e.measurement) + "," + std::to_string(e.info_dim) + "," +
         join_doubles(e.information) + "\n";
  }
  return s;
}

std::vector<EdgeRecord> edges_from_csv(const std::string& text, const std::string& where) {
  std::istringstream in(text);
  std::string line;
  std::getline(in, line);
  if (line != kEdgesHeader) throw IoError(where + ": unexpected header");
  std::vector<EdgeRecord> out;
  while (std::getline(in, line)) {
    if (line.empty()) continue;
    const auto f = split(line, ',');
    if (f.size() != 6) throw IoError(where + ": expected 6 columns");
    EdgeRecord e;
    e.type = f[0];
    e.from = parse_u64(f[1], where);
    e.to = parse_u64(f[2], where);
    for (const auto& v : split(f[3], ';')) e.measurement.push_back(parse_double(v, where));
    e.info_dim = static_cast<uint32_t>(parse_u64(f[4], where));
    for (const auto& v : split(f[5], ';')) e.information.push_back(parse_double(v, where));
    if (e.information.size() != size_t(e.info_dim) * (e.info_dim + 1) / 2) {
      throw IoError(where + ": information size does not match info_dim");
    }
    out.push_back(e);
  }
  return out;
}

// ---- floors ----

void write_floor(const fs::path& dir, const FloorData& f) {
  fs::create_directories(dir / "clouds");
  fs::create_directories(dir / "visual");
  fs::create_directories(dir / "lidar");
  write_text(dir / "metadata.yaml", metadata_to_yaml(f.metadata));
  write_text(dir / "keyframes.csv", keyframes_to_csv(f.keyframes));
  if (!f.revisits.empty()) write_text(dir / "revisits.csv", revisits_to_csv(f.revisits));
  if (!f.gnss.empty()) write_text(dir / "gps.csv", gnss_to_csv(f.gnss));
  if (!f.unreliable.empty()) write_text(dir / "unreliable.csv", unreliable_to_csv(f.unreliable));
  write_text(dir / "edges.csv", edges_to_csv(f.edges));
  for (const auto& [id, cloud] : f.clouds) {
    check(write_pcd((dir / "clouds" / (std::to_string(id) + ".pcd")).string(), cloud));
  }
  if (!f.depth_clouds.empty()) fs::create_directories(dir / "depth_clouds");
  for (const auto& [id, cloud] : f.depth_clouds) {
    check(write_pcd((dir / "depth_clouds" / (std::to_string(id) + ".pcd")).string(), cloud));
  }
  for (const auto& [id, p] : f.visual) {
    check(write_visual_payload((dir / "visual" / (std::to_string(id) + ".bin")).string(), p));
  }
  for (const auto& [id, p] : f.lidar) {
    check(write_lidar_payload((dir / "lidar" / (std::to_string(id) + ".bin")).string(), p));
  }
  if (f.floor_cloud) check(write_pcd((dir / "floor_cloud.pcd").string(), *f.floor_cloud));
}

/// What a floor holds, as the manifest counts it: a file or a row lost since does not show in the
/// files left (audit M3: half the clouds, the edges or the transitions gone, and the map read as a
/// whole one).
std::vector<std::pair<const char*, size_t>> counts_of(const FloorData& f) {
  return {{"keyframes", f.keyframes.size()},   {"edges", f.edges.size()},
          {"clouds", f.clouds.size()},         {"depth_clouds", f.depth_clouds.size()},
          {"visual", f.visual.size()},         {"lidar", f.lidar.size()},
          {"revisits", f.revisits.size()},     {"gps", f.gnss.size()},
          {"unreliable", f.unreliable.size()}, {"floor_cloud", f.floor_cloud ? 1u : 0u}};
}

KeyframeId id_from_stem(const fs::path& p) { return parse_u64(p.stem().string(), p.string()); }

/// A floor's files agree with each other: every keyframe once, with a unit quaternion, and no
/// cloud, payload or edge of a keyframe the floor does not have. A map truncated, mixed with
/// another or edited was read as a valid one, and the tools used it (audit ROB-07: a lost row, a
/// duplicate, 110 clouds of keyframes that were not there).
void check_floor(const FloorData& f, const fs::path& dir) {
  std::set<KeyframeId> ids;
  const std::string csv = (dir / "keyframes.csv").string();
  for (const auto& k : f.keyframes) {
    if (!ids.insert(k.id).second)
      throw IoError(csv + ": keyframe " + std::to_string(k.id) + " listed twice");
    if (std::abs(k.q.norm() - 1.0) > 1e-6)
      throw IoError(csv + ": keyframe " + std::to_string(k.id) + " has no unit quaternion");
  }
  const auto known = [&](KeyframeId id, const fs::path& file) {
    if (!ids.count(id))
      throw IoError(file.string() + ": keyframe " + std::to_string(id) +
                    " is not in keyframes.csv");
  };
  for (const auto& c : f.clouds)
    known(c.first, dir / "clouds" / (std::to_string(c.first) + ".pcd"));
  for (const auto& c : f.depth_clouds)
    known(c.first, dir / "depth_clouds" / (std::to_string(c.first) + ".pcd"));
  for (const auto& c : f.visual)
    known(c.first, dir / "visual" / (std::to_string(c.first) + ".bin"));
  for (const auto& c : f.lidar) known(c.first, dir / "lidar" / (std::to_string(c.first) + ".bin"));
  for (const auto& e : f.edges) {
    known(e.from, dir / "edges.csv");
    known(e.to, dir / "edges.csv");
    if (e.type != "odometry" && e.type != "bridge" && e.type != "loop")
      throw IoError((dir / "edges.csv").string() + ": \"" + e.type +
                    "\" is no type of edge (odometry, bridge or loop)");
  }
  for (const auto& g : f.gnss) known(g.keyframe, dir / "gps.csv");
  for (const auto& u : f.unreliable) known(u.first, dir / "unreliable.csv");
  for (const auto& r : f.revisits) {
    known(r.anchor, dir / "revisits.csv");
    if (std::abs(r.q.norm() - 1.0) > 1e-6)
      throw IoError((dir / "revisits.csv").string() + ": a revisit of keyframe " +
                    std::to_string(r.anchor) + " has no unit quaternion");
  }
}

/// `listed`: the floor's entry in the manifest. Its count of the keyframes is checked first: a row
/// lost leaves its cloud behind, and the count names what happened.
FloorData read_floor(const fs::path& dir, const std::string& name, const YAML::Node& listed) {
  FloorData f;
  f.metadata = metadata_from_yaml(read_text(dir / "metadata.yaml"));
  f.keyframes =
      keyframes_from_csv(read_text(dir / "keyframes.csv"), (dir / "keyframes.csv").string());
  // The manifest is written last, with the count of every floor's keyframes: a floor that has
  // another count was not written with it.
  if (const YAML::Node n = listed["keyframes"];
      n.IsDefined() && n.as<size_t>() != f.keyframes.size())
    throw IoError("floor " + name + ": the manifest lists " + n.Scalar() +
                  " keyframes, keyframes.csv has " + std::to_string(f.keyframes.size()));
  if (fs::exists(dir / "revisits.csv"))
    f.revisits =
        revisits_from_csv(read_text(dir / "revisits.csv"), (dir / "revisits.csv").string());
  if (fs::exists(dir / "unreliable.csv"))
    f.unreliable =
        unreliable_from_csv(read_text(dir / "unreliable.csv"), (dir / "unreliable.csv").string());
  f.edges = edges_from_csv(read_text(dir / "edges.csv"), (dir / "edges.csv").string());
  if (fs::exists(dir / "gps.csv"))
    f.gnss = gnss_from_csv(read_text(dir / "gps.csv"), (dir / "gps.csv").string());
  if (fs::exists(dir / "clouds")) {
    for (const auto& e : fs::directory_iterator(dir / "clouds")) {
      if (e.path().extension() == ".pcd")
        f.clouds[id_from_stem(e.path())] = unwrap(read_pcd(e.path().string()));
    }
  }
  if (fs::exists(dir / "depth_clouds")) {
    for (const auto& e : fs::directory_iterator(dir / "depth_clouds")) {
      if (e.path().extension() == ".pcd")
        f.depth_clouds[id_from_stem(e.path())] = unwrap(read_pcd(e.path().string()));
    }
  }
  if (fs::exists(dir / "visual")) {
    for (const auto& e : fs::directory_iterator(dir / "visual")) {
      if (e.path().extension() == ".bin")
        f.visual[id_from_stem(e.path())] = unwrap(read_visual_payload(e.path().string()));
    }
  }
  if (fs::exists(dir / "lidar")) {
    for (const auto& e : fs::directory_iterator(dir / "lidar")) {
      if (e.path().extension() == ".bin")
        f.lidar[id_from_stem(e.path())] = unwrap(read_lidar_payload(e.path().string()));
    }
  }
  if (fs::exists(dir / "floor_cloud.pcd")) {
    f.floor_cloud = unwrap(read_pcd((dir / "floor_cloud.pcd").string()));
  }
  check_floor(f, dir);
  for (const auto& [what, n] : counts_of(f)) {
    const YAML::Node l = listed[what];  // not in a map written before ADR-0284
    if (l.IsDefined() && l.as<size_t>() != n)
      throw IoError("floor " + name + ": the manifest lists " + l.Scalar() + " " + what +
                    ", the map has " + std::to_string(n) + ": it is not whole");
  }
  return f;
}

}  // namespace

namespace detail {
std::function<void()> write_map_before_swap;
bool write_map_mounted = false;
}  // namespace detail

namespace {

/// Flushes to the disk a directory's entries, or with `whole_fs` everything written to its file
/// system (one call for the thousands of files of a map).
void sync_path(const fs::path& p, bool whole_fs = false) {
  const int fd = ::open(p.c_str(), O_RDONLY | O_DIRECTORY);
  if (fd < 0) throw IoError("cannot open " + p.string() + " to flush it");
  const int r = whole_fs ? ::syncfs(fd) : ::fsync(fd);
  ::close(fd);
  if (r != 0) throw IoError("cannot flush " + p.string());
}

/// What a map directory holds of the map: what is written there, and what the tools make of it
/// (`fused/`, `export/`, `traversability/`: of the map it replaces). The rest, a user's anchors or
/// notes, is not the map's.
bool of_the_map(const std::string& name) {
  return name == "profile.yaml" || name == "calibration.yaml" || name == "transitions.yaml" ||
         name == "georef.yaml" || name == "manifest.yaml" || name == "global_cloud.pcd" ||
         name == "output_jumps.csv" || name == "fused" || name == "export" ||
         name == "traversability" || name.rfind("floor_", 0) == 0;
}

/// Whether `dir` is where a file system is mounted (a container's volume, a disk of its own), which
/// cannot be renamed or exchanged for another folder.
bool is_mount_point(const fs::path& dir) {
  if (detail::write_map_mounted) return true;
  struct statx s {};
  return ::statx(AT_FDCWD, dir.c_str(), 0, 0, &s) == 0 &&
         (s.stx_attributes_mask & STATX_ATTR_MOUNT_ROOT) != 0 &&
         (s.stx_attributes & STATX_ATTR_MOUNT_ROOT) != 0;
}

/// What a map's replacement moved to `old`, in its place again.
void put_back(const fs::path& old, const fs::path& root) {
  std::vector<fs::path> names;
  for (const auto& e : fs::directory_iterator(old)) names.push_back(e.path().filename());
  std::error_code ec;
  for (const auto& n : names) {
    fs::remove_all(root / n, ec);
    fs::rename(old / n, root / n, ec);
  }
  fs::remove(old, ec);  // empty, unless something could not be moved
}

/// The map in `tmp` takes the place of the one in `root` entry by entry: the replaced one is moved
/// to `old`, its manifest first, and the new one's manifest comes last: what a killed run leaves in
/// `root` does not read as a map, and the next write puts the map in `old` back.
void move_into(const fs::path& tmp, const fs::path& root, const fs::path& old) {
  const auto move = [](const fs::path& from, const fs::path& to, bool manifest_first) {
    std::vector<fs::path> names;
    for (const auto& e : fs::directory_iterator(from))
      if (of_the_map(e.path().filename().string())) names.push_back(e.path().filename());
    std::stable_partition(names.begin(), names.end(), [&](const fs::path& n) {
      return (n == "manifest.yaml") == manifest_first;
    });
    for (const auto& n : names) fs::rename(from / n, to / n);
  };
  fs::create_directories(old);
  try {
    move(root, old, true);
    move(tmp, root, false);
  } catch (const std::exception&) {
    put_back(old, root);
    throw;
  }
}

/// The map's files, written into `root` (a new, empty directory).
void write_map_files(const fs::path& root, const MapData& map) {
  write_text(root / "profile.yaml", map.profile_yaml);
  if (!map.calibration_yaml.empty()) write_text(root / "calibration.yaml", map.calibration_yaml);
  write_text(root / "transitions.yaml", transitions_to_yaml(map.transitions));
  if (map.georef) write_text(root / "georef.yaml", georef_yaml(*map.georef));
  for (const auto& f : map.floors) write_floor(root / floor_dir_name(f.metadata.id), f);
  // The building as the live view shows it.
  if (const auto global = placed_global_cloud(map))
    check(write_pcd((root / "global_cloud.pcd").string(), *global));

  YAML::Emitter out;
  setup_emitter(out);
  out << YAML::BeginMap;
  out << YAML::Key << "strataslam_version" << YAML::Value << map.strataslam_version;
  out << YAML::Key << "format_version" << YAML::Value << map.format_version;
  out << YAML::Key << "profile" << YAML::Value << "profile.yaml";
  if (!map.calibration_yaml.empty())
    out << YAML::Key << "calibration" << YAML::Value << "calibration.yaml";
  out << YAML::Key << "transitions" << YAML::Value << "transitions.yaml";
  out << YAML::Key << "transition_count" << YAML::Value << map.transitions.size();
  if (map.floor_change_open) out << YAML::Key << "floor_change_open" << YAML::Value << true;
  if (map.georef) out << YAML::Key << "georef" << YAML::Value << "georef.yaml";
  out << YAML::Key << "floor_count" << YAML::Value << map.floors.size();
  out << YAML::Key << "floors" << YAML::Value << YAML::BeginSeq;
  for (const auto& f : map.floors) {
    out << YAML::BeginMap << YAML::Key << "id" << YAML::Value << f.metadata.id << YAML::Key << "dir"
        << YAML::Value << floor_dir_name(f.metadata.id);
    for (const auto& [what, n] : counts_of(f)) out << YAML::Key << what << YAML::Value << n;
    out << YAML::EndMap;
  }
  out << YAML::EndSeq << YAML::EndMap;
  write_text(root / "manifest.yaml", out.c_str());  // written last: marks a complete map
}

std::atomic<unsigned> g_writes{0};

}  // namespace

std::string georef_to_yaml(const Georeference& g) { return georef_yaml(g); }

/// The map is written whole into a hidden directory beside `dir`, flushed, and only then put in
/// its place: a run killed while it writes leaves the map saved before, never a mix of the two or
/// half a map (audit ARQ-01: written in place, a map saved over another kept the other's floors,
/// clouds and fused/ folder, and read back as one map). A directory that holds no map and is not
/// empty is not overwritten.
std::string floor_directory(FloorId id) { return floor_dir_name(id); }

Result<void> write_map(const std::string& dir, const MapData& map) {
  if (map.format_version != kMapFormatVersion) {
    return Error{"cannot write format version " + std::to_string(map.format_version)};
  }
  std::set<FloorId> seen;
  for (const auto& f : map.floors) {
    if (f.metadata.id < 0) return Error{"floor ids must be >= 0"};
    if (!seen.insert(f.metadata.id).second) return Error{"duplicate floor id"};
  }
  fs::path root = fs::path(dir).lexically_normal();
  if (root.filename().empty()) root = root.parent_path();  // "map/"
  if (root.empty()) return Error{"no map directory given"};
  // Through a link, the folder it names is the map's: the link stays.
  std::error_code link;
  if (fs::is_symlink(root, link)) {
    const fs::path target = fs::canonical(root, link);
    if (!link) root = target;
  }
  const bool mounted = is_mount_point(root);
  // Beside the map, or inside it where the map's folder is a file system of its own.
  const fs::path beside =
      mounted ? root : (root.has_parent_path() ? root.parent_path() : fs::path("."));
  const std::string hidden = "." + root.filename().string() + ".writing-";
  const std::string number =
      std::to_string(::getpid()) + "-" + std::to_string(g_writes.fetch_add(1));
  const fs::path tmp = beside / (hidden + number);
  const auto ours = [&](const fs::path& p) { return p.filename().string().rfind(hidden, 0) == 0; };
  const std::string aside = "." + root.filename().string() + ".old-";
  try {
    const bool exists = fs::exists(root);
    if (mounted && exists && !fs::exists(root / "manifest.yaml")) {
      std::vector<fs::path> olds;  // left by a run killed while it replaced the map
      for (const auto& e : fs::directory_iterator(root))
        if (e.path().filename().string().rfind(aside, 0) == 0) olds.push_back(e.path());
      for (const auto& old : olds) put_back(old, root);
    }
    bool empty = true;  // but for what a file system or a killed run left there
    if (exists) {
      if (!fs::is_directory(root))
        empty = false;
      else
        for (const auto& e : fs::directory_iterator(root))
          empty = empty && (e.path().filename() == "lost+found" || ours(e.path()));
      if (!empty && !fs::exists(root / "manifest.yaml"))
        return Error{root.string() + " holds something that is not a map: not overwritten"};
    }
    fs::create_directories(beside);
    // Left by a run killed while it wrote.
    for (const auto& e : fs::directory_iterator(beside))
      if (ours(e.path())) fs::remove_all(e.path());
    fs::create_directories(tmp);
    write_map_files(tmp, map);
    if (exists && !mounted)
      for (const auto& e : fs::directory_iterator(root))
        if (!of_the_map(e.path().filename().string()))
          fs::copy(e.path(), tmp / e.path().filename(), fs::copy_options::recursive);
    sync_path(tmp, /*whole_fs=*/true);
    if (detail::write_map_before_swap) detail::write_map_before_swap();
    if (mounted) {
      const fs::path old = beside / (aside + number);
      move_into(tmp, root, old);
      fs::remove_all(old);
    } else if (!exists || fs::is_empty(root)) {
      fs::rename(tmp, root);
    } else if (::renameat2(AT_FDCWD, tmp.c_str(), AT_FDCWD, root.c_str(), RENAME_EXCHANGE) != 0) {
      // A file system without the exchange: the old map aside, the new one in its place.
      const fs::path old = beside / (aside + std::to_string(::getpid()));
      fs::remove_all(old);
      fs::rename(root, old);
      fs::rename(tmp, root);
      fs::remove_all(old);
    }
    fs::remove_all(tmp);  // after the exchange, the map replaced
    sync_path(beside);
    return {};
  } catch (const std::exception& e) {
    std::error_code ec;
    fs::remove_all(tmp, ec);
    return Error{e.what()};
  }
}

std::optional<PointCloud> placed_global_cloud(const MapData& map) {
  PointCloud global;
  bool any = false;
  for (const auto& f : map.floors) {
    // A floor the run did not place has no place in the map frame (ADR-0170).
    if (!f.floor_cloud || f.floor_cloud->points.empty() || !f.metadata.placed) continue;
    if (!f.metadata.placement) return std::nullopt;
    any = true;
    const Eigen::Vector4d& p = *f.metadata.placement;
    const Eigen::Matrix3f R =
        Eigen::AngleAxisf(static_cast<float>(p(0)), Eigen::Vector3f::UnitZ()).toRotationMatrix();
    const Eigen::Vector3f t = p.tail<3>().cast<float>();
    // The floor's points placed, with what the floor cloud says of each and its floor (ADR-0193).
    PointCloud placed = *f.floor_cloud;
    for (auto& q : placed.points) q = R * q + t;
    placed.floor.assign(placed.points.size(), static_cast<int32_t>(f.metadata.id));
    global.append(placed);
  }
  if (!any) return std::nullopt;
  return global;
}

/// More floors than any building has: a manifest listing more is corrupt or hostile.
constexpr size_t kMaxFloors = 1000;

Result<MapData> read_map(const std::string& dir) {
  try {
    const fs::path root(dir);
    const YAML::Node manifest = YAML::Load(read_text(root / "manifest.yaml"));
    if (!manifest.IsMap()) return Error{"manifest: not a YAML map"};
    const YAML::Node v = manifest["format_version"];
    if (!v.IsDefined() || !v.IsScalar()) return Error{"manifest: format_version is missing"};
    uint32_t version = 0;
    try {
      const long long n = std::stoll(v.Scalar());
      if (n < 0 || std::to_string(n) != v.Scalar()) throw std::invalid_argument("not a version");
      version = static_cast<uint32_t>(n);
    } catch (const std::exception&) {
      return Error{"manifest: format_version \"" + v.Scalar() + "\" is not a version number"};
    }
    if (version != kMapFormatVersion) {
      return Error{"unsupported map format version " + std::to_string(version) +
                   " (supported: " + std::to_string(kMapFormatVersion) + ")"};
    }
    MapData map;
    map.format_version = version;
    // Maps saved before the rename (0.2.x) carry `easyslam_version`; the format is otherwise the
    // same.
    const YAML::Node writer = manifest["strataslam_version"].IsDefined()
                                  ? manifest["strataslam_version"]
                                  : manifest["easyslam_version"];
    map.strataslam_version = writer.as<std::string>();
    map.profile_yaml = read_text(root / "profile.yaml");
    // Always the map's own file: a path from the manifest could point anywhere.
    if (manifest["calibration"].IsDefined())
      map.calibration_yaml = read_text(root / "calibration.yaml");
    map.transitions = transitions_from_yaml(read_text(root / "transitions.yaml"));
    if (const YAML::Node n = manifest["transition_count"];
        n.IsDefined() && n.as<size_t>() != map.transitions.size())
      return Error{"the manifest lists " + n.Scalar() + " transitions, transitions.yaml has " +
                   std::to_string(map.transitions.size()) + ": the map is not whole"};
    if (const YAML::Node open = manifest["floor_change_open"]; open.IsDefined())
      map.floor_change_open = open.as<bool>();
    if (manifest["georef"].IsDefined())
      map.georef = georef_from_yaml(read_text(root / "georef.yaml"));
    // A manifest is checked before any floor is read: a hostile or corrupt one listing the same
    // floor 100 000 times made the reader load it that many times (11.9 GB, then bad_alloc; audit
    // AUD-035).
    const YAML::Node floors = manifest["floors"];
    if (floors.IsDefined() && !floors.IsSequence()) return Error{"manifest: floors must be a list"};
    if (floors.size() > kMaxFloors)
      return Error{"manifest: " + std::to_string(floors.size()) + " floors (at most " +
                   std::to_string(kMaxFloors) + ")"};
    if (const YAML::Node n = manifest["floor_count"];
        n.IsDefined() && n.as<size_t>() != floors.size())
      return Error{"manifest: " + std::to_string(floors.size()) + " floors of " + n.Scalar() +
                   ": it is cut short"};
    std::set<std::string> dirs;
    for (const auto& f : floors) {
      const std::string name = f["dir"].as<std::string>();
      if (name.empty() || name.find('/') != std::string::npos ||
          name.find("..") != std::string::npos) {
        return Error{"manifest: invalid floor directory \"" + name + "\""};
      }
      if (!dirs.insert(name).second)
        return Error{"manifest: floor directory \"" + name + "\" listed twice"};
    }
    const auto finite3 = [](const std::optional<std::array<double, 3>>& a) {
      return !a || std::all_of(a->begin(), a->end(), [](double x) { return std::isfinite(x); });
    };
    for (const auto& t : map.transitions) {
      const bool finite =
          (!t.delta_z || std::isfinite(*t.delta_z)) && t.covariance.allFinite() &&
          (!t.relative || std::all_of(t.relative->begin(), t.relative->end(),
                                      [](double x) { return std::isfinite(x); })) &&
          (!t.blind_point || std::all_of(t.blind_point->begin(), t.blind_point->end(),
                                         [](double x) { return std::isfinite(x); })) &&
          std::isfinite(t.blind_reach_m) && finite3(t.at_from) && finite3(t.at_to);
      if (!finite) return Error{"transitions.yaml: a transition with a number that is not finite"};
    }
    std::set<FloorId> ids;
    for (const auto& f : floors) {
      const std::string name = f["dir"].as<std::string>();
      map.floors.push_back(read_floor(root / name, name, f));
      const FloorId id = map.floors.back().metadata.id;
      if (id < 0)
        return Error{"floor " + f["dir"].as<std::string>() + ": negative floor id " +
                     std::to_string(id)};
      if (!ids.insert(id).second)
        return Error{"floor " + f["dir"].as<std::string>() + ": floor id " + std::to_string(id) +
                     " used twice"};
    }
    // A transition ties a keyframe of each floor (re-audit ARQ-04). One to a floor that is not in
    // the map is right: a floor left without keyframes is not saved, and `mode: single` has one.
    std::set<KeyframeId> keyframes;
    for (const auto& f : map.floors)
      for (const auto& k : f.keyframes) keyframes.insert(k.id);
    for (const auto& t : map.transitions)
      for (const auto& [floor, k] : {std::pair{t.from, t.kf_before}, std::pair{t.to, t.kf_after}})
        if (ids.count(floor) && !keyframes.count(k))
          return Error{"transitions.yaml: keyframe " + std::to_string(k) + " is not in the map"};
    return map;
  } catch (const std::exception& e) {
    return Error{e.what()};
  }
}

}  // namespace strataslam
