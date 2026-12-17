#include <plan_env/grid_fusion.h>
#include <cassert>
#include <chrono>
#include <cmath>
#include <iostream>
#include <vector>

int main(){
  for (double offset : {0.0, 0.013}) {
    const double origin = -5.03, resolution = 0.1;
    for (int i = 0; i < 300; ++i) {
      const double center = gridCellCenter(origin, i, resolution);
      assert(static_cast<int>(std::floor((center - (origin - offset)) / resolution)) == i);
    }
  }
  assert(fuseOccupancy2D(100,0)==100);
  assert(fuseOccupancy2D(100,100)==100);
  assert(fuseOccupancy2D(0,100)==0);
  assert(fuseOccupancy2D(0,0)==0);
  assert(fuseOccupancy2D(-1,100)==100);
  assert(fuseOccupancy2D(-1,0)==0);
  assert(fuseOccupancy2D(-1,-1)==-1);

  // Static-vs-dynamic persistence gate tests:
  StaticPersistenceConfig cfg;
  assert(!shouldPromoteStationaryObstacle(LiveOccTrack{10.0, 20}, 12.0, 2.5, false, cfg));
  assert(!shouldPromoteStationaryObstacle(LiveOccTrack{10.0, 4}, 20.0, 2.5, false, cfg));
  assert(!shouldPromoteStationaryObstacle(LiveOccTrack{10.0, 30}, 20.0, 0.25, false, cfg)); // near-body blind zone rejected!
  assert(!shouldPromoteStationaryObstacle(LiveOccTrack{10.0, 30}, 20.0, 8.0, false, cfg));
  assert(!shouldPromoteStationaryObstacle(LiveOccTrack{10.0, 50}, 25.0, 2.0, true, cfg));
  assert(shouldPromoteStationaryObstacle(LiveOccTrack{10.0, 12}, 16.6, 3.0, false, cfg));

  // Latest-scan-wins eviction tests (crowded environments / moved-away objects):
  // 1. Live free ray always evicts immediately (0 ms)
  assert(shouldEvictSessionOccupied(20.0, 19.9, 2.0, true, true, cfg));
  // 2. Ghost inside near-body core (<0.45 m) with zero live hits >= 0.8 s evicts fast
  assert(!shouldEvictSessionOccupied(20.5, 20.0, 0.24, false, false, cfg));
  assert(shouldEvictSessionOccupied(20.9, 20.0, 0.24, false, false, cfg));
  // 3. Previously stationary cart/person in visible FOV (<=4.5 m) moves away -> evicts in 1.8 s
  assert(!shouldEvictSessionOccupied(21.0, 20.0, 2.5, false, true, cfg));
  assert(shouldEvictSessionOccupied(21.9, 20.0, 2.5, false, true, cfg));
  // 4. Genuine static obstacle far away (>4.5 m) or unobserved is preserved
  assert(!shouldEvictSessionOccupied(40.0, 20.0, 6.0, false, true, cfg));
  assert(!shouldEvictSessionOccupied(40.0, 20.0, 2.5, false, false, cfg));

  // PoseDriftGuard: rotation smear lock + stationary drift lock (19:53-19:55 repro!)
  PoseDriftGuard dg;
  dg.update(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 10.0);
  assert(!dg.writeBlocked(10.0));
  // Rotating at 0.22 rad/s -> blocked during rotation + 0.65 s settle cooldown
  dg.update(0.0, 0.0, 0.02, 0.0, 0.0, 0.22, 10.1);
  assert(dg.rotationBlocked(10.1));
  assert(dg.writeBlocked(10.5));
  assert(!dg.rotationBlocked(10.8));

  // Stationary SLAM drift (0.15 m / 4 deg while wheel odom is zero): MUST freeze!
  dg.reset();
  dg.update(11.47, 1.71, 0.03, -0.014, 0.008, 0.0, 20.0);
  assert(!dg.driftFrozen());
  dg.update(11.30, 1.80, 0.10, -0.014, 0.007, 0.0, 21.0);
  assert(dg.driftFrozen());
  assert(dg.writeBlocked(21.0));
  assert(dg.reason(21.0) == "stationary_pose_drift");

  // FastScanToPriorAligner: synthetic 10m x 10m room with walls at x=1,9 and y=1,9
  const int W = 120, H = 120;
  const double res = 0.10, ox = -1.0, oy = -1.0;
  std::vector<int8_t> prior(W * H, 0);
  auto mark = [&](double x, double y) {
    int ix = static_cast<int>(std::floor((x - ox) / res));
    int iy = static_cast<int>(std::floor((y - oy) / res));
    if (ix >= 0 && ix < W && iy >= 0 && iy < H) prior[iy * W + ix] = 100;
  };
  std::vector<std::array<double, 2>> true_walls;
  for (double s = 1.0; s <= 9.0; s += 0.15) {
    mark(s, 1.0); mark(s, 9.0); mark(1.0, s); mark(9.0, s);
    true_walls.push_back({s, 1.0}); true_walls.push_back({s, 9.0});
    true_walls.push_back({1.0, s}); true_walls.push_back({9.0, s});
  }
  FastScanToPriorAligner aligner;
  aligner.buildDistanceField(prior, W, H, ox, oy, res);
  assert(aligner.ready());

  // Case 1: Aligned room + genuinely new desk in center -> MUST stay aligned (not drift!)
  auto with_new_desk = true_walls;
  for (double dx = 4.5; dx <= 5.5; dx += 0.15) with_new_desk.push_back({dx, 5.0});
  auto r_ok = aligner.evaluate(with_new_desk, 5.0, 5.0);
  assert(r_ok.valid && !r_ok.misaligned && r_ok.raw_inlier_ratio > 0.85);

  // Half the returns lie on a wall. Sliding along it fits only one new object.
  std::vector<std::array<double, 2>> clutter;
  for (int i = 0; i < 30; ++i) {
    clutter.push_back({3.0 + 0.15 * i, 1.0});
    clutter.push_back({i < 10 ? 2.0 : 5.0, 3.0 + 0.15 * i});
  }
  const auto masked = aligner.evaluate(clutter, 5.0, 5.0);
  assert(masked.valid && masked.raw_inlier_ratio == 0.50);
  assert(masked.aligned_inlier_ratio >= 0.65 && masked.aligned_inlier_ratio < 0.72);
  assert(!masked.misaligned && !masked.suggestion_ready);

  // Case 2: Localization drifted by (-0.60 m, +0.40 m, -9 deg) -> aligner MUST recover (+0.60, -0.40, +9 deg)!
  const double err_dx = -0.60, err_dy = 0.40, err_yaw = -9.0 * 3.14159265358979323846 / 180.0;
  const double c = std::cos(err_yaw), s = std::sin(err_yaw);
  const double rx = 5.0, ry = 5.0;
  std::vector<std::array<double, 2>> drifted;
  for (const auto& p : true_walls) {
    double lx = p[0] - rx, ly = p[1] - ry;
    drifted.push_back({rx + err_dx + c * lx - s * ly, ry + err_dy + s * lx + c * ly});
  }
  const auto t0 = std::chrono::steady_clock::now();
  auto r_drift = aligner.evaluate(drifted, rx + err_dx, ry + err_dy);
  const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
  assert(r_drift.valid && r_drift.misaligned && r_drift.suggestion_ready);
  assert(r_drift.raw_inlier_ratio < 0.30 && r_drift.aligned_inlier_ratio > 0.90);
  assert(std::abs(r_drift.dx - (-err_dx)) <= 0.10);
  assert(std::abs(r_drift.dy - (-err_dy)) <= 0.10);
  assert(std::abs(r_drift.dyaw - (-err_yaw)) <= 0.035);
  std::cout << "PASS FastScanToPriorAligner: recovered (" << r_drift.dx << "," << r_drift.dy
            << "," << (r_drift.dyaw * 180.0 / 3.14159265) << "deg) inlier "
            << r_drift.raw_inlier_ratio << "->" << r_drift.aligned_inlier_ratio
            << " in " << ms << " ms\n";
  return 0;
}
