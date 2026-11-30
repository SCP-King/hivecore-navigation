#include <path_searching/planner_policies.hpp>

#include <cassert>
#include <chrono>
#include <cmath>
#include <iostream>
#include <thread>
#include <vector>

namespace {

void test_start_escape_finds_open_corridor_even_when_goal_axis_blocked() {
  // Narrow corridor scenario: robot at (10,10) is grazed by an inflated wall
  // along x <= 10 (behind it) AND an obstacle straight ahead at (11..15, 10),
  // while open corridor exists laterally at y = 12..16!
  // Old -start_to_end backoff backed straight into x < 10 wall and failed!
  path_searching::StartEscapePolicy policy;
  policy.max_escape_cells = 10;

  auto is_occ = [](int x, int y) -> int {
    // Wall behind robot (x <= 10) for y <= 11, and blocker ahead at y == 10
    if (x <= 10 && y <= 11) return 1;
    if (y == 10 && x >= 10 && x <= 15) return 1;
    // Narrow 1-cell crack at (10, 12) vs wide open space at (11, 12..15)
    if (x <= 9 && y == 12) return 1;
    return 0;
  };

  auto res = policy.find_escape_cell(10, 10, 18, 10, 0, 30, 0, 30, is_occ);
  assert(res.found);
  assert(res.escaped);
  assert(is_occ(res.gx, res.gy) == 0);
  // Should escape laterally into open space (y >= 11) with high neighbor clearance
  assert(res.gy >= 11);
  assert(res.free_neighbors >= 5);
  std::cout << "PASS StartEscapePolicy: 360-deg escape to (" << res.gx << "," << res.gy
            << ") free_neighbors=" << res.free_neighbors << "\n";
}

void test_homotopy_side_lock_prevents_symmetric_left_right_flipflop() {
  path_searching::HomotopySideLock lock;
  // Path curving left (+y) around a centered obstacle from (0,0) to (4,0)
  std::vector<std::array<double, 2>> left_path = {
      {0.0, 0.0}, {1.0, 0.45}, {2.0, 0.65}, {3.0, 0.45}, {4.0, 0.0}};
  std::vector<std::array<double, 2>> right_path = {
      {0.0, 0.0}, {1.0, -0.45}, {2.0, -0.65}, {3.0, -0.45}, {4.0, 0.0}};
  std::vector<std::array<double, 2>> straight_path = {
      {0.0, 0.0}, {1.0, 0.02}, {2.0, -0.01}, {3.0, 0.01}, {4.0, 0.0}};

  assert(lock.classify_path(0, 0, 4, 0, left_path) == path_searching::DetourSide::kLeft);
  assert(lock.classify_path(0, 0, 4, 0, right_path) == path_searching::DetourSide::kRight);
  assert(lock.classify_path(0, 0, 4, 0, straight_path) == path_searching::DetourSide::kNeutral);

  lock.observe_committed_path(0, 0, 4, 0, left_path, 10.0);
  assert(lock.committed_side() == path_searching::DetourSide::kLeft);

  // Opposite-side (right, y=-0.5) edge gets gentle hysteresis penalty; left side gets 0
  assert(lock.edge_side_penalty(2.0, 0.5, 0, 0, 4, 0, 1.0) == 0.0);
  assert(lock.edge_side_penalty(2.0, -0.5, 0, 0, 4, 0, 1.0) > 0.10);

  // Symmetric right gap that is only 10% shorter must NOT flip the side
  assert(!lock.should_accept_side_switch(5.0, 4.5, path_searching::DetourSide::kRight, false));
  // Much shorter (>=25% better) OR current side blocked DOES allow switching
  assert(lock.should_accept_side_switch(5.0, 3.6, path_searching::DetourSide::kRight, false));
  assert(lock.should_accept_side_switch(5.0, 6.0, path_searching::DetourSide::kRight, true));

  // Deterministic detour seeds try committed side (+y) on attempts 0 and 1 before probing -y
  assert(lock.deterministic_lateral_offset(0, 3.0) > 0.0);
  assert(lock.deterministic_lateral_offset(1, 3.0) > 0.0);
  assert(lock.deterministic_lateral_offset(2, 3.0) < 0.0);

  // Brief straight segment (0.5 s) keeps lock; sustained straight (>=1.5 s) releases lock
  lock.observe_committed_path(0, 0, 4, 0, straight_path, 10.5);
  assert(lock.committed_side() == path_searching::DetourSide::kLeft);
  lock.observe_committed_path(0, 0, 4, 0, straight_path, 12.1);
  assert(lock.committed_side() == path_searching::DetourSide::kNeutral);
  std::cout << "PASS HomotopySideLock: side commitment, 25% hysteresis, deterministic seeds\n";
}

void test_search_budget_guard_bounds_runtime() {
  path_searching::SearchBudgetGuard guard;
  guard.max_time_ms = 10.0;
  guard.max_expansions = 1000;
  const auto t0 = std::chrono::steady_clock::now();
  assert(!guard.exhausted(1, t0));
  assert(guard.exhausted(1000, t0));
  std::this_thread::sleep_for(std::chrono::milliseconds(15));
  assert(guard.exhausted(32, t0));
  std::cout << "PASS SearchBudgetGuard: hard expansion & wall-clock caps enforced\n";
}

void test_global_local_alignment_monotonic_and_deadband() {
  path_searching::GlobalLocalAlignmentPolicy aligner;
  // Straight global path from x=0..8 along y=0
  std::vector<std::array<double, 3>> global_pts;
  for (int i = 0; i <= 16; ++i) {
    global_pts.push_back({i * 0.5, 0.0, 0.0});
  }

  // 1. Straight cruise (< 0.12 m deviation) must NOT trigger unnecessary global updates
  std::vector<std::array<double, 3>> tiny_wiggle = {
      {1.0, 0.0, 0.0}, {2.0, 0.04, 0.0}, {3.0, 0.05, 0.0}, {4.0, 0.02, 0.0}, {5.0, 0.0, 0.0}};
  auto r0 = aligner.align(global_pts, tiny_wiggle, {1.0, 0.0, 0.0}, 10.0);
  assert(!r0.should_update);

  // 2. Real local detour (+0.60 m left around dynamic human at x=2..4) aligns global prefix smoothly
  std::vector<std::array<double, 3>> local_detour = {
      {1.0, 0.0, 0.0}, {2.0, 0.45, 0.0}, {3.0, 0.65, 0.0}, {4.0, 0.35, 0.0}, {5.0, 0.0, 0.0}};
  auto r1 = aligner.align(global_pts, local_detour, {1.0, 0.0, 0.0}, 10.0);
  assert(r1.should_update);
  assert(r1.max_deviation_m >= 0.60);
  assert(r1.rejoin_idx == 10);  // x=5.0
  // Verify strictly monotonic x progress (no backwards jump) and intact final goal (8.0, 0.0)
  double prev_x = 1.0;
  for (const auto& pt : r1.aligned_waypoints) {
    assert(pt[0] >= prev_x - 1e-6);
    prev_x = pt[0];
  }
  assert(std::abs(r1.aligned_waypoints.back()[0] - 8.0) < 1e-6);
  assert(std::abs(r1.aligned_waypoints.back()[1] - 0.0) < 1e-6);

  // 3. Throttle suppresses immediate re-alignment within 0.40 s
  auto r2 = aligner.align(global_pts, local_detour, {1.0, 0.0, 0.0}, 10.2);
  assert(!r2.should_update);
  auto r3 = aligner.align(global_pts, local_detour, {1.0, 0.0, 0.0}, 10.5);
  assert(r3.should_update);
  std::cout << "PASS GlobalLocalAlignmentPolicy: monotonic splice, deadband, throttle & goal preserved\n";
}

}  // namespace

int main() {
  test_start_escape_finds_open_corridor_even_when_goal_axis_blocked();
  test_homotopy_side_lock_prevents_symmetric_left_right_flipflop();
  test_search_budget_guard_bounds_runtime();
  test_global_local_alignment_monotonic_and_deadband();
  std::cout << "ALL 4 PLANNER POLICY TESTS PASSED\n";
  return 0;
}
