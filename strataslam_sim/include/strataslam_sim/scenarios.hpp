#pragma once

#include <map>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "strataslam/evaluation/metrics.hpp"
#include "strataslam/fusion/fusion.hpp"
#include "strataslam/pipeline/live_output.hpp"
#include "strataslam/pipeline/slam_system.hpp"
#include "strataslam_sim/simulator.hpp"

namespace strataslam_sim {

/// One integration scenario (S01..S12): building, scripted trajectory, sensors, SLAM profile.
struct ScenarioSpec {
  std::string id;
  std::string description;
  std::shared_ptr<Building> building;
  std::shared_ptr<Trajectory> trajectory;
  SimConfig sim;
  strataslam::Config slam;
  strataslam::SystemTuning tuning;
  /// Optional per-scenario evaluation customisation (e.g. fusion with anchors).
  bool run_fusion = false;
  /// A map saved during the run every this many seconds of it (`SlamSystem::snapshot`), as
  /// `~/save_map` or an autosave would; 0: none. The run must be the same as without (ADR-0101).
  double save_every_s = 0;
  /// The run continues this saved map (`SlamSystem::load_map`, ADR-0146), from `start_floor` if
  /// given: a map made by an earlier run, updated by this one.
  std::shared_ptr<const strataslam::MapData> load_map;
  std::optional<strataslam::FloorId> start_floor;
  /// With `load_map`: the run only localizes on it, the map frozen (ADR-0192).
  bool localize_only = false;
  /// s of the trajectory: the sensors before `start_at_s` and after `stop_at_s` (0: none after) are
  /// not fed. A run that maps part of a trajectory, and one that continues its map later on.
  double start_at_s = 0;
  double stop_at_s = 0;
};

/// A change applied to every scenario's building before its trajectory is scripted (re-audit G0-4):
/// what a real building has and the scenarios assumed away. Empty: the scenario as written.
struct ScenarioVariation {
  /// m, floor top to floor top (the scenarios' 3 m otherwise). The profile's floor height prior is
  /// left at its value, as a user who did not measure the building would leave it.
  std::optional<double> floor_height;
  /// m/s, the walking speed, ramps and stairs included (1 m/s otherwise): a slow climb (MULTI-02).
  std::optional<double> walk_speed;
  /// m, s: the body stops for so long each time it has walked that far (letting people by).
  std::optional<std::pair<double, double>> stops;
  /// Every floor built alike, where the scenario's differ (S07: re-audit TEST-01).
  bool identical_floors = false;
};

/// Builds a scenario. Unknown ids throw std::invalid_argument.
ScenarioSpec make_scenario(const std::string& id, uint64_t seed = 42,
                           const ScenarioVariation& variation = {});

/// Gives a scenario's robot more cameras like its first one (ADR-0242), each looking `yaw_deg` to
/// the left of it from the other side of the base's axis: {90, -90, 180} is a camera a side.
void add_cameras(ScenarioSpec& spec, const std::vector<double>& yaw_deg);

struct ScenarioResult {
  strataslam::MapData map;
  std::vector<strataslam::KeyframeInfo> keyframes;
  std::vector<strataslam::AcceptedLoop> loops;
  std::vector<strataslam::TransitionRecord> transitions;
  strataslam::eval::Report report;
  std::optional<strataslam::FusionResult>
      fusion;  ///< offline floor fusion, for multi-floor scenarios that need it
  size_t cross_floor_candidates =
      0;             ///< candidates from another floor that layer 1 let through (must be 0)
  size_t saves = 0;  ///< maps saved during the run (`save_every_s`)
  /// The robot as the node would publish it in `map` after each frame (ADR-0137): its jumps.
  strataslam::OutputContinuity::Stats output;
  /// The most it turned at once on one floor, less what the body turned while it was held, lost.
  double output_turned_deg = 0;
  /// Where the node would publish each floor in `map` (T_map_floor) when the run ends (audit C-13).
  std::map<strataslam::FloorId, gtsam::Pose3> published_placement;
  /// The robot as the node would publish it in `map` after each frame while it is localized
  /// (T_map_base, with the frame's stamp), and when it was first placed on a loaded map.
  std::vector<std::pair<int64_t, gtsam::Pose3>> live_poses;
  std::optional<int64_t> first_localized;
  /// Keyframes the run added (those of a loaded map not counted).
  size_t keyframes_added = 0;
  std::vector<std::string> warnings;  ///< what the system warned of, in order
  std::vector<std::string> failures;  ///< acceptance criteria that were not met
  bool passed() const { return failures.empty(); }
};

/// Feeds the simulated sensor stream into a SlamSystem, evaluates, and applies the acceptance
/// criteria of the scenario (docs/decisions.md and the development spec, section 12.4).
ScenarioResult run_scenario(const ScenarioSpec& spec);

/// Measures a finished scenario against the ground truth and applies its acceptance criteria:
/// fills `result.report` and `result.failures` (cleared first). What run_scenario does after the
/// run; public so that a test can check that a map changed on purpose fails them.
void assess_scenario(const ScenarioSpec& spec, ScenarioResult& result);

/// Visual vocabulary for the simulator. The synthetic descriptors are random 256-bit codes, so the
/// vocabulary is trained on random descriptors with its own seed (never on the test building).
std::shared_ptr<const strataslam::BowVocabulary> sim_vocabulary();

/// Runs the offline fusion of a finished scenario map and measures it against the ground truth:
/// per-floor 4-DoF transform error and floor height error in the map frame.
struct FusedMetrics {
  std::map<strataslam::FloorId, strataslam::eval::FusionError> transform_error;
  std::map<strataslam::FloorId, double>
      height_error;  ///< |mean z of the floor's keyframes - truth| in the map frame
  double worst_translation = 0, worst_rotation_deg = 0, worst_height = 0;
};
FusedMetrics evaluate_fusion(const ScenarioSpec& spec, const Simulator& sim,
                             const ScenarioResult& result, const strataslam::FusionResult& fusion);
/// The same measures for the live map: each floor placed by its `metadata.placement` (relative to
/// the lowest floor), against where the floor's frame is in the building. A floor without a
/// placement is not measured.
FusedMetrics evaluate_live_placement(const Simulator& sim, const ScenarioResult& result);

/// Anchors as a user marks them on the estimated floor clouds (ADR-0034). Each structural corner is
/// placed where it appears in that floor's map: expressed relative to the keyframe of that floor
/// that saw it from closest (ground truth) and carried into the map by that keyframe's *estimated*
/// pose, so the map's own distortion is in the mark; then `sigma` of marking error. A corner no
/// keyframe saw within `max_view` m on some floor is not marked at all. The ground truth only tells
/// which physical corner is clicked (the user knows the building); no floor frame is fitted to it.
struct AnchorChoice {
  bool elevator = true;  ///< elevator door frame and shaft corners
  bool stairs = false;   ///< stairwell corners
  bool building = true;  ///< inner corners of the outer walls
};
std::vector<strataslam::AnchorSet> make_anchors(const Simulator& sim, const ScenarioResult& result,
                                                uint64_t seed, double sigma = 0.05,
                                                AnchorChoice choice = AnchorChoice(),
                                                double max_view = 6.0);

/// Ground-truth trajectory samples of the base (every `step` s), for evaluation.
std::vector<strataslam::eval::TimedPose> ground_truth(const Simulator& sim, double step = 0.05);

}  // namespace strataslam_sim
