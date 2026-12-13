// PERF-08: the memory the map's save takes on top of the run's. Every allocation of this binary is
// counted (operator new and delete replaced), so it has a binary of its own.
#include <gtest/gtest.h>

#include <atomic>
#include <cstdlib>
#include <iostream>
#include <memory>
#include <new>

#include "strataslam/common/logging.hpp"
#include "strataslam/pipeline/slam_system.hpp"
#include "strataslam_sim/scenarios.hpp"
#include "strataslam_sim/simulator.hpp"

namespace {

std::atomic<long long> live{0}, peak{0};

void* counted(std::size_t n) {
  // The size in front of the block, for the delete that is not told it.
  auto* p = static_cast<std::size_t*>(std::malloc(n + sizeof(std::max_align_t)));
  if (!p) throw std::bad_alloc();
  *p = n;
  const long long now = live += static_cast<long long>(n);
  long long seen = peak.load();
  while (now > seen && !peak.compare_exchange_weak(seen, now)) {
  }
  return reinterpret_cast<char*>(p) + sizeof(std::max_align_t);
}

void uncounted(void* q) noexcept {
  if (!q) return;
  auto* p = reinterpret_cast<std::size_t*>(static_cast<char*>(q) - sizeof(std::max_align_t));
  live -= static_cast<long long>(*p);
  std::free(p);
}

}  // namespace

void* operator new(std::size_t n) { return counted(n); }
void* operator new[](std::size_t n) { return counted(n); }
void operator delete(void* p) noexcept { uncounted(p); }
void operator delete[](void* p) noexcept { uncounted(p); }
void operator delete(void* p, std::size_t) noexcept { uncounted(p); }
void operator delete[](void* p, std::size_t) noexcept { uncounted(p); }

using namespace strataslam_sim;

// S02's ring driven twice, every keyframe kept (`revisit_distance` 0, as before ADR-0135). Beyond
// the map it returns, the save held all the floor's points again, in a hash map node a voxel, to
// downsample the floor cloud: 110 bytes a voxel of it. The floor cloud is now built voxel by voxel
// as the keyframes come, each voxel's sums in a compact table.
TEST(SaveMemory, TheSaveHoldsLittleMoreThanTheMapItReturns) {
  ScenarioSpec spec = make_scenario("S02");
  spec.tuning.revisit_distance = 0.0;
  TrajectoryConfig tc;
  tc.seed = spec.sim.seed;
  TrajectoryBuilder tb(*spec.building, tc, 0, {3, 3}, 0.0);
  for (int lap = 0; lap < 2; ++lap) tb.walk({{29, 3}, {29, 19}, {3, 19}, {3, 3}});
  spec.trajectory = std::make_shared<Trajectory>(tb.build());
  Simulator sim(spec.building, spec.trajectory, spec.sim);
  strataslam::SlamSystem slam(spec.slam, spec.sim.extrinsics, spec.tuning,
                              std::make_shared<strataslam::NullLogger>());
  using T = SensorEvent::Type;
  for (const auto& ev : sim.events()) {
    if (ev.type == T::Lidar) slam.add_lidar(sim.lidar(ev.index));
    if (ev.type == T::Imu) slam.add_imu(sim.imu(ev.index));
    if (ev.type == T::Baro) slam.add_baro(sim.baro(ev.index));
    if (ev.type == T::Odom) slam.add_odom(sim.odom(ev.index));
  }
  const long long before = live.load();
  peak = before;
  const strataslam::MapData map = slam.finalize();
  const long long extra = peak.load() - before, held = live.load() - before;
  ASSERT_EQ(map.floors.size(), 1u);
  ASSERT_TRUE(map.floors[0].floor_cloud);
  const auto voxels = static_cast<double>(map.floors[0].floor_cloud->points.size());
  std::cout << map.floors[0].keyframes.size() << " keyframes, a floor cloud of " << voxels
            << " points; the run held " << before / 1024 << " kB, the map " << held / 1024
            << " kB, the save took " << extra / 1024
            << " kB at its peak: " << static_cast<double>(extra - held) / voxels
            << " bytes a voxel beyond the map" << std::endl;
  ASSERT_GT(voxels, 1e5);
  EXPECT_LT(static_cast<double>(extra - held), 80.0 * voxels);
}
