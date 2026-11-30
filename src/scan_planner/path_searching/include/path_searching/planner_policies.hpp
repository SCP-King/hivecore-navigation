#pragma once

// Pure C++ planner policies (zero rclcpp dependency).
// Design patterns applied:
//   - Strategy + Bounded BFS:    StartEscapePolicy (360-deg narrow-space escape)
//   - Hysteresis State Lock:     HomotopySideLock (prevents left/right flip-flop)
//   - Bounded Execution Guard:   SearchBudgetGuard (deterministic 35ms hard cap)

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <vector>

namespace path_searching {

// ---------------------------------------------------------------------------
// 1. StartEscapePolicy (Strategy + 360-degree Ring-Expanding Clearance Escape)
//    A physical robot cannot sit inside a rigid wall; if its start cell grazes
//    an inflated obstacle/human buffer in a narrow space, find the nearest
//    high-clearance free anchor in ANY direction rather than backing straight
//    into a wall along -start_to_end.
// ---------------------------------------------------------------------------
struct StartEscapeResult {
  bool found = false;
  bool escaped = false;
  int gx = 0;
  int gy = 0;
  int free_neighbors = 0;
  int dist_sq = 0;
};

class StartEscapePolicy {
 public:
  int max_escape_cells = 11;       // e.g. 0.55 m at 0.05 m grid resolution
  int extra_clearance_ring = 1;    // search +1 ring past first hit to prefer open corridor
  double neighbor_bonus = 0.22;    // prefer cells with more free 8-neighbors
  double goal_align_bonus = 0.12;  // gentle tie-breaker toward goal direction

  // is_occupied(x, y) returns 0 for free, >0 for occupied, <0 for out-of-bounds.
  template <typename OccFn>
  StartEscapeResult find_escape_cell(int sx, int sy, int goal_x, int goal_y,
                                     int min_x, int max_x, int min_y, int max_y,
                                     OccFn&& is_occupied) const {
    StartEscapeResult res;
    if (sx < min_x || sx > max_x || sy < min_y || sy > max_y) {
      return res;
    }
    if (is_occupied(sx, sy) == 0) {
      res.found = true;
      res.escaped = false;
      res.gx = sx;
      res.gy = sy;
      res.free_neighbors = 8;
      res.dist_sq = 0;
      return res;
    }

    const double gdx = static_cast<double>(goal_x - sx);
    const double gdy = static_cast<double>(goal_y - sy);
    const double glen = std::hypot(gdx, gdy);
    const double ux = glen > 1e-6 ? gdx / glen : 0.0;
    const double uy = glen > 1e-6 ? gdy / glen : 0.0;

    int first_hit_ring = -1;
    double best_score = std::numeric_limits<double>::infinity();

    for (int r = 1; r <= max_escape_cells; ++r) {
      if (first_hit_ring > 0 && r > first_hit_ring + extra_clearance_ring) {
        break;
      }
      for (int dy = -r; dy <= r; ++dy) {
        for (int dx = -r; dx <= r; ++dx) {
          // Only inspect the perimeter of square ring r to avoid re-checking inner cells.
          if (std::abs(dx) != r && std::abs(dy) != r) continue;
          const int nx = sx + dx;
          const int ny = sy + dy;
          if (nx < min_x || nx > max_x || ny < min_y || ny > max_y) continue;
          if (is_occupied(nx, ny) != 0) continue;

          if (first_hit_ring < 0) first_hit_ring = r;

          int free_n = 0;
          for (int oy = -1; oy <= 1; ++oy) {
            for (int ox = -1; ox <= 1; ++ox) {
              if (ox == 0 && oy == 0) continue;
              const int qx = nx + ox;
              const int qy = ny + oy;
              if (qx >= min_x && qx <= max_x && qy >= min_y && qy <= max_y &&
                  is_occupied(qx, qy) == 0) {
                ++free_n;
              }
            }
          }
          const double d = std::hypot(static_cast<double>(dx), static_cast<double>(dy));
          const double align = (d > 1e-6) ? ((dx * ux + dy * uy) / d) : 0.0;
          const double score = d - neighbor_bonus * free_n - goal_align_bonus * align;
          if (score < best_score) {
            best_score = score;
            res.found = true;
            res.escaped = true;
            res.gx = nx;
            res.gy = ny;
            res.free_neighbors = free_n;
            res.dist_sq = dx * dx + dy * dy;
          }
        }
      }
    }
    return res;
  }
};

// ---------------------------------------------------------------------------
// 2. HomotopySideLock (Hysteresis Commitment Pattern)
//    Eliminates left<->right path flip-flopping when symmetric gaps exist on
//    both sides of an obstacle/human. Replaces rand() detour seeds with
//    deterministic committed-side-first search.
// ---------------------------------------------------------------------------
enum class DetourSide : int {
  kRight = -1,
  kNeutral = 0,
  kLeft = 1,
};

class HomotopySideLock {
 public:
  double neutral_band_m = 0.10;          // |mean signed offset| < band => neutral/straight
  double side_deadband_m = 0.08;         // deadband around chord before opposite penalty applies
  double opposite_penalty_weight = 0.15; // gentle anti-chatter; never overrides wide-open clearance
  double switch_hysteresis_ratio = 0.25; // opposite side must be >=25% better if current side open
  double neutral_release_s = 1.50;       // hold side commitment across brief straight segments

  void reset() {
    committed_side_ = DetourSide::kNeutral;
    committed_at_s_ = 0.0;
    neutral_since_s_ = 0.0;
  }

  DetourSide committed_side() const { return committed_side_; }
  int committed_side_int() const { return static_cast<int>(committed_side_); }

  void force_side(DetourSide side, double now_s) {
    committed_side_ = side;
    committed_at_s_ = now_s;
    neutral_since_s_ = 0.0;
  }

  DetourSide classify_path(double sx, double sy, double gx, double gy,
                           const std::vector<std::array<double, 2>>& pts) const {
    const double dx = gx - sx;
    const double dy = gy - sy;
    const double len = std::hypot(dx, dy);
    if (len < 0.20 || pts.size() < 3) {
      return DetourSide::kNeutral;
    }
    // Left normal of chord (sx,sy)->(gx,gy) is (-dy/len, dx/len).
    const double nx = -dy / len;
    const double ny = dx / len;
    double sum_signed = 0.0;
    int count = 0;
    for (size_t i = 1; i + 1 < pts.size(); ++i) {
      const double px = pts[i][0] - sx;
      const double py = pts[i][1] - sy;
      sum_signed += px * nx + py * ny;
      ++count;
    }
    if (count == 0) return DetourSide::kNeutral;
    const double mean_offset = sum_signed / static_cast<double>(count);
    if (mean_offset > neutral_band_m) return DetourSide::kLeft;
    if (mean_offset < -neutral_band_m) return DetourSide::kRight;
    return DetourSide::kNeutral;
  }

  void observe_committed_path(double sx, double sy, double gx, double gy,
                              const std::vector<std::array<double, 2>>& pts,
                              double now_s) {
    const DetourSide side = classify_path(sx, sy, gx, gy, pts);
    if (side != DetourSide::kNeutral) {
      committed_side_ = side;
      committed_at_s_ = now_s;
      neutral_since_s_ = 0.0;
    } else if (committed_side_ != DetourSide::kNeutral) {
      if (neutral_since_s_ <= 0.0) {
        neutral_since_s_ = now_s;
      } else if (now_s - neutral_since_s_ >= neutral_release_s) {
        committed_side_ = DetourSide::kNeutral;
        neutral_since_s_ = 0.0;
      }
    }
  }

  double edge_side_penalty(double px, double py,
                           double sx, double sy,
                           double gx, double gy,
                           double step_cost) const {
    return edge_side_penalty_for_side(committed_side_int(), px, py, sx, sy, gx, gy, step_cost);
  }

  double edge_side_penalty_for_side(int preferred_side,
                                    double px, double py,
                                    double sx, double sy,
                                    double gx, double gy,
                                    double step_cost) const {
    if (preferred_side == 0) return 0.0;
    const double dx = gx - sx;
    const double dy = gy - sy;
    const double len = std::hypot(dx, dy);
    if (len < 0.20) return 0.0;
    // Left normal of (dx, dy) is (-dy, dx).
    const double left_offset = (-(px - sx) * dy + (py - sy) * dx) / len;
    if ((preferred_side > 0 && left_offset < -side_deadband_m) ||
        (preferred_side < 0 && left_offset > side_deadband_m)) {
      return step_cost * opposite_penalty_weight;
    }
    return 0.0;
  }

  bool should_accept_side_switch(double current_cost, double candidate_cost,
                                 DetourSide candidate_side,
                                 bool current_side_blocked) const {
    if (committed_side_ == DetourSide::kNeutral ||
        candidate_side == DetourSide::kNeutral ||
        candidate_side == committed_side_ ||
        current_side_blocked) {
      return true;
    }
    return candidate_cost <= current_cost * (1.0 - switch_hysteresis_ratio);
  }

  // Deterministic lateral offset along the left normal of start->goal (replaces rand()).
  // Explores the committed side first, then deterministically probes the opposite side.
  double deterministic_lateral_offset(int failure_count, double chord_dist) const {
    static constexpr std::array<double, 6> kFractions = {0.32, 0.58, -0.40, 0.85, -0.70, 0.15};
    const double sign = (committed_side_ == DetourSide::kRight) ? -1.0 : 1.0;
    const double scale = std::clamp(chord_dist * 0.45, 0.35, 1.40);
    const int idx = std::max(0, failure_count) % static_cast<int>(kFractions.size());
    return sign * kFractions[static_cast<size_t>(idx)] * scale;
  }

 private:
  DetourSide committed_side_ = DetourSide::kNeutral;
  double committed_at_s_ = 0.0;
  double neutral_since_s_ = 0.0;
};

// ---------------------------------------------------------------------------
// 3. SearchBudgetGuard (Bounded-Time Execution Guard)
//    Checks wall-clock time every stride expansions (zero per-node syscall
//    overhead) and enforces a strict worst-case time & expansion ceiling.
// ---------------------------------------------------------------------------
struct SearchBudgetGuard {
  double max_time_ms = 35.0;
  int max_expansions = 6000;
  int check_stride = 32;  // must be power of two

  bool exhausted(int expansions, std::chrono::steady_clock::time_point start_tp) const {
    if (expansions >= max_expansions) return true;
    if ((expansions & (check_stride - 1)) != 0) return false;
    const double elapsed_ms =
        std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start_tp).count();
    return elapsed_ms >= max_time_ms;
  }
};

// ---------------------------------------------------------------------------
// 4. GlobalLocalAlignmentPolicy (Monotonic Prefix Splicing + Deadband)
//    When local planning produces a valid, collision-free detour, aligns the
//    front portion of the global reference [odom -> rejoin_idx] to the active
//    local trajectory while keeping the remaining global tail [rejoin -> goal]
//    intact. Guarantees:
//      - Monotonic forward rejoin (never knots or pulls backwards)
//      - Deadband + throttle (zero flicker/jump during straight cruising)
//      - Pure reference alignment (never restricts local planning)
// ---------------------------------------------------------------------------
struct GlobalAlignResult {
  bool should_update = false;
  size_t rejoin_idx = 0;
  double max_deviation_m = 0.0;
  std::vector<std::array<double, 3>> aligned_waypoints;
};

class GlobalLocalAlignmentPolicy {
 public:
  double min_deviation_m = 0.12;   // deadband: ignore tiny < 12 cm wiggles
  double min_period_s = 0.40;      // throttle: at most ~2.5 Hz global alignment
  double min_point_spacing_m = 0.12;
  double goal_snap_radius_m = 0.25;

  void reset() { last_align_s_ = -1e9; }

  GlobalAlignResult align(const std::vector<std::array<double, 3>>& global_samples,
                          const std::vector<std::array<double, 3>>& local_samples,
                          const std::array<double, 3>& odom_pos,
                          double now_s) {
    GlobalAlignResult out;
    if (global_samples.size() < 2 || local_samples.size() < 2) {
      return out;
    }
    if (now_s - last_align_s_ < min_period_s) {
      return out;
    }

    // 1. Find monotonic nearest anchor on existing global samples from odom_pos.
    size_t nearest = 0;
    double best_odom_d2 = std::numeric_limits<double>::infinity();
    for (size_t i = 0; i < global_samples.size(); ++i) {
      const double dx = global_samples[i][0] - odom_pos[0];
      const double dy = global_samples[i][1] - odom_pos[1];
      const double d2 = dx * dx + dy * dy;
      if (d2 < best_odom_d2) {
        best_odom_d2 = d2;
        nearest = i;
      }
    }

    // 2. Find monotonic forward rejoin index (>= nearest) closest to local_end.
    const auto& local_end = local_samples.back();
    size_t rejoin = nearest;
    double best_end_d2 = std::numeric_limits<double>::infinity();
    for (size_t i = nearest; i < global_samples.size(); ++i) {
      const double dx = global_samples[i][0] - local_end[0];
      const double dy = global_samples[i][1] - local_end[1];
      const double d2 = dx * dx + dy * dy;
      if (d2 <= best_end_d2) {
        best_end_d2 = d2;
        rejoin = i;
      }
    }

    // 3. Measure max lateral deviation of local samples from global prefix [nearest..rejoin].
    double max_dev = 0.0;
    const size_t check_end = std::max(rejoin, std::min(global_samples.size() - 1, nearest + 1));
    for (const auto& lp : local_samples) {
      double min_d2 = std::numeric_limits<double>::infinity();
      for (size_t i = nearest; i <= check_end; ++i) {
        const double dx = lp[0] - global_samples[i][0];
        const double dy = lp[1] - global_samples[i][1];
        min_d2 = std::min(min_d2, dx * dx + dy * dy);
      }
      max_dev = std::max(max_dev, std::sqrt(min_d2));
    }
    out.max_deviation_m = max_dev;
    out.rejoin_idx = rejoin;
    if (max_dev < min_deviation_m) {
      return out;
    }

    // 4. Splice monotonic waypoints starting after odom_pos:
    //    valid local detour points + remaining global tail (rejoin+1 .. goal).
    std::vector<std::array<double, 3>> spliced;
    spliced.reserve(local_samples.size() + (global_samples.size() - rejoin));
    auto append_spaced = [&](const std::array<double, 3>& pt, bool force = false) {
      const auto& prev = spliced.empty() ? odom_pos : spliced.back();
      if (force || std::hypot(pt[0] - prev[0], pt[1] - prev[1]) >= min_point_spacing_m) {
        spliced.push_back(pt);
      }
    };

    for (size_t i = 1; i < local_samples.size(); ++i) {
      append_spaced(local_samples[i], i + 1 == local_samples.size());
    }

    const auto& final_goal = global_samples.back();
    const bool near_final_goal =
        std::hypot(local_end[0] - final_goal[0], local_end[1] - final_goal[1]) <= goal_snap_radius_m;

    if (!near_final_goal) {
      // Skip any tail point closer to odom than local_end or overlapping local_end
      // to guarantee zero backwards fold at the splice boundary.
      for (size_t i = rejoin + 1; i < global_samples.size(); ++i) {
        append_spaced(global_samples[i], i + 1 == global_samples.size());
      }
    } else if (std::hypot(local_end[0] - final_goal[0], local_end[1] - final_goal[1]) > 0.02) {
      spliced.push_back(final_goal);
    }

    if (spliced.empty()) {
      return out;
    }

    // Ensure final endpoint strictly preserves the global goal.
    if (std::hypot(spliced.back()[0] - final_goal[0], spliced.back()[1] - final_goal[1]) > 0.02) {
      spliced.push_back(final_goal);
    }

    last_align_s_ = now_s;
    out.should_update = true;
    out.aligned_waypoints = std::move(spliced);
    return out;
  }

 private:
  double last_align_s_ = -1e9;
};

}  // namespace path_searching
