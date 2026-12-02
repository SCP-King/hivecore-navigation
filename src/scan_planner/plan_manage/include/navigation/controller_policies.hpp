#pragma once

// Pure C++ navigation controller & replan policies (zero rclcpp dependency).
// Design patterns applied:
//   - Flyweight / Immutable Snapshot: SceneSnapshot (flat CSR 2-D spatial grid)
//   - Schmitt Trigger State Policy:   PivotHysteresisPolicy (enter/exit bands)
//   - Strategy Pattern:               ForwardSafetyEvaluator (hybrid arc + curve)
//   - Debounced Non-Blocking Gate:    CorridorClearanceGate
//   - Chain of Responsibility + Sliding-Window Quota: ObstructionRecoveryPolicy
//   - Exponential Backoff:            ReplanBackoffPolicy

#include <navigation/tracking.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <deque>
#include <limits>
#include <string>
#include <vector>

namespace navigation {

struct ClearanceFailure {
  const char* cause = nullptr;
  std::array<double, 2> checked_pose{};
  std::array<double, 2> hit{};
};

// ---------------------------------------------------------------------------
// 1. Flyweight / Precomputed Spatial Index: SceneSnapshot
//    Replaces per-tick std::vector hull allocations and unordered_map lookups
//    with a contiguous CSR 2-D cell grid built once per scene packet.
// ---------------------------------------------------------------------------
class SceneSnapshot {
 public:
  static constexpr double kCellSize = 0.25;

  void clear_snapshot() {
    valid_ = false;
    hull_.clear();
    rho_ = 0.0;
    points_.clear();
    cell_offsets_.clear();
    grid_w_ = grid_h_ = 0;
    require_observed_ = false;
    obs_cells_.clear();
    obs_w_ = obs_h_ = 0;
  }

  void build(const std::vector<std::array<double, 2>>& footprint_hull,
             const std::array<double, 4>& window_bounds,
             const std::array<double, 2>& scene_center,
             double scene_radius,
             double environment_margin,
             const std::vector<std::array<double, 2>>& obstacle_xy,
             bool require_observed_space = false,
             double observed_resolution = 0.10,
             const std::vector<std::array<double, 2>>& observed_free_xy = {}) {
    clear_snapshot();
    hull_ = footprint_hull;
    rho_ = 0.0;
    for (const auto& pt : hull_) {
      rho_ = std::max(rho_, std::hypot(pt[0], pt[1]));
    }
    window_bounds_ = window_bounds;
    scene_center_ = scene_center;
    scene_radius_ = scene_radius;
    env_margin_ = environment_margin;
    require_observed_ = require_observed_space;
    obs_res_ = std::max(0.04, observed_resolution);

    // Build flat CSR 2-D grid over obstacle points within bounding box.
    if (!obstacle_xy.empty()) {
      double min_x = std::numeric_limits<double>::infinity();
      double min_y = std::numeric_limits<double>::infinity();
      double max_x = -std::numeric_limits<double>::infinity();
      double max_y = -std::numeric_limits<double>::infinity();
      for (const auto& p : obstacle_xy) {
        min_x = std::min(min_x, p[0]);
        min_y = std::min(min_y, p[1]);
        max_x = std::max(max_x, p[0]);
        max_y = std::max(max_y, p[1]);
      }
      grid_ox_ = std::floor(min_x / kCellSize) * kCellSize;
      grid_oy_ = std::floor(min_y / kCellSize) * kCellSize;
      const int max_gx = static_cast<int>(std::floor((max_x - grid_ox_) / kCellSize));
      const int max_gy = static_cast<int>(std::floor((max_y - grid_oy_) / kCellSize));
      // Guard against pathological outlier coordinates blowing up grid memory.
      if (max_gx >= 0 && max_gy >= 0 && max_gx < 4096 && max_gy < 4096) {
        grid_w_ = max_gx + 1;
        grid_h_ = max_gy + 1;
        const size_t n_cells = static_cast<size_t>(grid_w_) * static_cast<size_t>(grid_h_);
        cell_offsets_.assign(n_cells + 1, 0);
        for (const auto& p : obstacle_xy) {
          const int gx = static_cast<int>(std::floor((p[0] - grid_ox_) / kCellSize));
          const int gy = static_cast<int>(std::floor((p[1] - grid_oy_) / kCellSize));
          if (gx >= 0 && gx < grid_w_ && gy >= 0 && gy < grid_h_) {
            ++cell_offsets_[static_cast<size_t>(gy) * grid_w_ + gx + 1];
          }
        }
        for (size_t i = 1; i <= n_cells; ++i) {
          cell_offsets_[i] += cell_offsets_[i - 1];
        }
        points_.resize(cell_offsets_[n_cells]);
        std::vector<uint32_t> write_pos = cell_offsets_;
        for (const auto& p : obstacle_xy) {
          const int gx = static_cast<int>(std::floor((p[0] - grid_ox_) / kCellSize));
          const int gy = static_cast<int>(std::floor((p[1] - grid_oy_) / kCellSize));
          if (gx >= 0 && gx < grid_w_ && gy >= 0 && gy < grid_h_) {
            const size_t idx = static_cast<size_t>(gy) * grid_w_ + gx;
            points_[write_pos[idx]++] = p;
          }
        }
      }
    }

    // Build flat observed_free byte grid when required.
    if (require_observed_ && !observed_free_xy.empty()) {
      double min_x = std::numeric_limits<double>::infinity();
      double min_y = std::numeric_limits<double>::infinity();
      double max_x = -std::numeric_limits<double>::infinity();
      double max_y = -std::numeric_limits<double>::infinity();
      for (const auto& p : observed_free_xy) {
        min_x = std::min(min_x, p[0]);
        min_y = std::min(min_y, p[1]);
        max_x = std::max(max_x, p[0]);
        max_y = std::max(max_y, p[1]);
      }
      obs_ox_ = std::floor(min_x / obs_res_) * obs_res_;
      obs_oy_ = std::floor(min_y / obs_res_) * obs_res_;
      const int mx = static_cast<int>(std::floor((max_x - obs_ox_) / obs_res_));
      const int my = static_cast<int>(std::floor((max_y - obs_oy_) / obs_res_));
      if (mx >= 0 && my >= 0 && mx < 4096 && my < 4096) {
        obs_w_ = mx + 1;
        obs_h_ = my + 1;
        obs_cells_.assign(static_cast<size_t>(obs_w_) * static_cast<size_t>(obs_h_), 0);
        for (const auto& p : observed_free_xy) {
          const int gx = static_cast<int>(std::floor((p[0] - obs_ox_) / obs_res_));
          const int gy = static_cast<int>(std::floor((p[1] - obs_oy_) / obs_res_));
          if (gx >= 0 && gx < obs_w_ && gy >= 0 && gy < obs_h_) {
            obs_cells_[static_cast<size_t>(gy) * obs_w_ + gx] = 1;
          }
        }
      }
    }

    valid_ = !hull_.empty();
  }

  bool valid() const { return valid_; }
  double footprint_radius() const { return rho_; }
  double environment_margin() const { return env_margin_; }
  bool has_observed_free() const { return !obs_cells_.empty(); }
  size_t obstacle_count() const { return points_.size(); }

  struct NearbyObstacle {
    double bx = 0.0;        // obstacle x in robot body frame
    double by = 0.0;        // obstacle y in robot body frame
    double cx = 0.0;        // closest hull point x in robot body frame
    double cy = 0.0;        // closest hull point y in robot body frame
    double clearance = 0.0; // signed distance from hull edge (>0 outside, <=0 inside)
    double nx = 0.0;        // unit outward normal in body frame (hull -> obstacle)
    double ny = 0.0;
  };

  // Allocation-light O(local_cells) query returning at most 1 closest obstacle
  // per 30-deg angular sector within influence_dist_m of the robot hull.
  std::vector<NearbyObstacle> nearest_obstacles(double x, double y, double yaw,
                                                double influence_dist_m) const {
    std::vector<NearbyObstacle> out;
    if (!valid_ || hull_.size() < 3 || grid_w_ <= 0 || grid_h_ <= 0) return out;
    constexpr int kSectors = 12;
    std::array<bool, kSectors> has_sec{};
    std::array<NearbyObstacle, kSectors> best_sec{};
    const double c = std::cos(yaw);
    const double s = std::sin(yaw);
    const double range = rho_ + env_margin_ + influence_dist_m;
    const double range_sq = range * range;
    const int gx0 = std::max(0, static_cast<int>(std::floor((x - range - grid_ox_) / kCellSize)));
    const int gx1 = std::min(grid_w_ - 1, static_cast<int>(std::floor((x + range - grid_ox_) / kCellSize)));
    const int gy0 = std::max(0, static_cast<int>(std::floor((y - range - grid_oy_) / kCellSize)));
    const int gy1 = std::min(grid_h_ - 1, static_cast<int>(std::floor((y + range - grid_oy_) / kCellSize)));
    const size_t n_edges = hull_.size();
    for (int gy = gy0; gy <= gy1; ++gy) {
      const size_t row_base = static_cast<size_t>(gy) * grid_w_;
      for (int gx = gx0; gx <= gx1; ++gx) {
        const size_t cell_idx = row_base + gx;
        const uint32_t begin = cell_offsets_[cell_idx];
        const uint32_t end = cell_offsets_[cell_idx + 1];
        for (uint32_t k = begin; k < end; ++k) {
          const auto& p = points_[k];
          const double dx = p[0] - x;
          const double dy = p[1] - y;
          if (dx * dx + dy * dy > range_sq) continue;
          const double bx = c * dx + s * dy;
          const double by = -s * dx + c * dy;
          // Signed distance from CCW convex polygon hull_ to (bx, by).
          double max_signed = -1e18;
          double min_dist_sq = 1e18;
          double best_qx = 0.0, best_qy = 0.0;
          double inside_nx = 1.0, inside_ny = 0.0;
          for (size_t i = 0; i < n_edges; ++i) {
            const auto& a = hull_[i];
            const auto& b = hull_[(i + 1) % n_edges];
            const double ex = b[0] - a[0];
            const double ey = b[1] - a[1];
            const double len_sq = ex * ex + ey * ey;
            if (len_sq < 1e-12) continue;
            const double inv_len = 1.0 / std::sqrt(len_sq);
            // Outward normal for CCW polygon is (ey, -ex) / |e|.
            const double enx = ey * inv_len;
            const double eny = -ex * inv_len;
            const double sd = (bx - a[0]) * enx + (by - a[1]) * eny;
            if (sd > max_signed) {
              max_signed = sd;
              inside_nx = enx;
              inside_ny = eny;
            }
            const double t = std::clamp(((bx - a[0]) * ex + (by - a[1]) * ey) / len_sq, 0.0, 1.0);
            const double qx = a[0] + t * ex;
            const double qy = a[1] + t * ey;
            const double dsq = (bx - qx) * (bx - qx) + (by - qy) * (by - qy);
            if (dsq < min_dist_sq) {
              min_dist_sq = dsq;
              best_qx = qx;
              best_qy = qy;
            }
          }
          NearbyObstacle obs;
          obs.bx = bx;
          obs.by = by;
          obs.cx = best_qx;
          obs.cy = best_qy;
          if (max_signed <= 0.0) {
            obs.clearance = max_signed;
            obs.nx = inside_nx;
            obs.ny = inside_ny;
          } else {
            const double dist = std::sqrt(min_dist_sq);
            if (dist > env_margin_ + influence_dist_m) continue;
            obs.clearance = dist;
            if (dist > 1e-6) {
              obs.nx = (bx - best_qx) / dist;
              obs.ny = (by - best_qy) / dist;
            } else {
              obs.nx = inside_nx;
              obs.ny = inside_ny;
            }
          }
          double ang = std::atan2(by, bx);
          if (ang < 0.0) ang += 2.0 * M_PI;
          const int sec = std::clamp(static_cast<int>(ang / (2.0 * M_PI / kSectors)), 0, kSectors - 1);
          if (!has_sec[sec] || obs.clearance < best_sec[sec].clearance) {
            has_sec[sec] = true;
            best_sec[sec] = obs;
          }
        }
      }
    }
    out.reserve(kSectors);
    for (int i = 0; i < kSectors; ++i) {
      if (has_sec[i]) out.push_back(best_sec[i]);
    }
    return out;
  }

  bool is_observed_free(double x, double y) const {
    if (obs_cells_.empty()) return false;
    const int gx = static_cast<int>(std::floor((x - obs_ox_) / obs_res_));
    const int gy = static_cast<int>(std::floor((y - obs_oy_) / obs_res_));
    if (gx < 0 || gx >= obs_w_ || gy < 0 || gy >= obs_h_) return false;
    return obs_cells_[static_cast<size_t>(gy) * obs_w_ + gx] != 0;
  }

  // Allocation-free O(local_cells) collision query.
  bool clear(double x, double y, double yaw, double extra = 0.0,
             ClearanceFailure* failure = nullptr) const {
    const auto reject = [&](const char* cause, double hit_x, double hit_y) {
      if (failure) *failure = {cause, {x, y}, {hit_x, hit_y}};
      return false;
    };
    if (!valid_) return reject("scene_missing", x, y);
    if (require_observed_ && !is_observed_free(x, y)) {
      return reject("center_unobserved", x, y);
    }

    const double c = std::cos(yaw);
    const double s = std::sin(yaw);
    const double margin = env_margin_ + extra;

    for (const auto& p : hull_) {
      const double wx = x + c * p[0] - s * p[1];
      const double wy = y + s * p[0] + c * p[1];
      if (wx - env_margin_ < window_bounds_[0] || wy - env_margin_ < window_bounds_[1] ||
          wx + env_margin_ > window_bounds_[2] || wy + env_margin_ > window_bounds_[3]) {
        return reject("outside_map_window", wx, wy);
      }
    }

    if (require_observed_) {
      const double step = obs_res_;
      const int gx0 = static_cast<int>(std::floor((x - rho_ - margin - obs_ox_) / step));
      const int gx1 = static_cast<int>(std::floor((x + rho_ + margin - obs_ox_) / step));
      const int gy0 = static_cast<int>(std::floor((y - rho_ - margin - obs_oy_) / step));
      const int gy1 = static_cast<int>(std::floor((y + rho_ + margin - obs_oy_) / step));
      for (int gx = gx0; gx <= gx1; ++gx) {
        for (int gy = gy0; gy <= gy1; ++gy) {
          const double wx = obs_ox_ + (gx + 0.5) * step;
          const double wy = obs_oy_ + (gy + 0.5) * step;
          const double dx = wx - x;
          const double dy = wy - y;
          if (navigation::hits(c * dx + s * dy, -s * dx + c * dy, hull_, margin)) {
            if (gx < 0 || gx >= obs_w_ || gy < 0 || gy >= obs_h_ ||
                obs_cells_[static_cast<size_t>(gy) * obs_w_ + gx] == 0) {
              return reject("footprint_unobserved", wx, wy);
            }
          }
        }
      }
    }

    if (std::hypot(x - scene_center_[0], y - scene_center_[1]) + rho_ + margin > scene_radius_) {
      return reject("outside_scene_radius", x, y);
    }

    if (grid_w_ > 0 && grid_h_ > 0) {
      const double range = rho_ + margin;
      const double range_sq = range * range;
      const int gx0 = std::max(0, static_cast<int>(std::floor((x - range - grid_ox_) / kCellSize)));
      const int gx1 = std::min(grid_w_ - 1, static_cast<int>(std::floor((x + range - grid_ox_) / kCellSize)));
      const int gy0 = std::max(0, static_cast<int>(std::floor((y - range - grid_oy_) / kCellSize)));
      const int gy1 = std::min(grid_h_ - 1, static_cast<int>(std::floor((y + range - grid_oy_) / kCellSize)));
      for (int gy = gy0; gy <= gy1; ++gy) {
        const size_t row_base = static_cast<size_t>(gy) * grid_w_;
        for (int gx = gx0; gx <= gx1; ++gx) {
          const size_t cell_idx = row_base + gx;
          const uint32_t begin = cell_offsets_[cell_idx];
          const uint32_t end = cell_offsets_[cell_idx + 1];
          for (uint32_t k = begin; k < end; ++k) {
            const auto& p = points_[k];
            const double dx = p[0] - x;
            const double dy = p[1] - y;
            if (dx * dx + dy * dy > range_sq) continue;
            if (navigation::hits(c * dx + s * dy, -s * dx + c * dy, hull_, margin)) {
              // Distinguish a real body hit from a point that is only inside
              // the safety-margin band. The latter may be escaped if it is at
              // the current start pose; it must not silently authorize a full
              // path through the buffer.
              const bool physical = navigation::hits(c * dx + s * dy, -s * dx + c * dy, hull_, 0.0);
              return reject(physical ? "obstacle_point" : "obstacle_point_in_margin", p[0], p[1]);
            }
          }
        }
      }
    }
    return true;
  }

  // Safe reverse-escape query: strictly enforces full-footprint collision checking
  // against ALL rear/side obstacles (body_x <= front_exempt_x) and against ALL
  // obstacles once backed away > front_exempt_dist_m, while not letting a human
  // already standing in front of the nose (body_x > front_exempt_x) veto backing
  // strictly AWAY from them.
  bool clear_for_reverse(double x, double y, double yaw, double backed_m,
                         double extra = 0.01,
                         ClearanceFailure* failure = nullptr) const {
    const auto reject = [&](const char* cause, double hit_x, double hit_y) {
      if (failure) *failure = {cause, {x, y}, {hit_x, hit_y}};
      return false;
    };
    if (!valid_) return reject("scene_missing", x, y);

    const double c = std::cos(yaw);
    const double s = std::sin(yaw);
    const double margin = env_margin_ + extra;

    for (const auto& p : hull_) {
      const double wx = x + c * p[0] - s * p[1];
      const double wy = y + s * p[0] + c * p[1];
      if (wx - env_margin_ < window_bounds_[0] || wy - env_margin_ < window_bounds_[1] ||
          wx + env_margin_ > window_bounds_[2] || wy + env_margin_ > window_bounds_[3]) {
        return reject("outside_map_window", wx, wy);
      }
    }

    if (std::hypot(x - scene_center_[0], y - scene_center_[1]) + rho_ + margin > scene_radius_) {
      return reject("outside_scene_radius", x, y);
    }

    if (grid_w_ > 0 && grid_h_ > 0) {
      const double range = rho_ + margin;
      const double range_sq = range * range;
      const bool allow_front_pullaway = (backed_m <= 0.25);
      constexpr double kFrontExemptBodyX = 0.20;
      const int gx0 = std::max(0, static_cast<int>(std::floor((x - range - grid_ox_) / kCellSize)));
      const int gx1 = std::min(grid_w_ - 1, static_cast<int>(std::floor((x + range - grid_ox_) / kCellSize)));
      const int gy0 = std::max(0, static_cast<int>(std::floor((y - range - grid_oy_) / kCellSize)));
      const int gy1 = std::min(grid_h_ - 1, static_cast<int>(std::floor((y + range - grid_oy_) / kCellSize)));
      for (int gy = gy0; gy <= gy1; ++gy) {
        const size_t row_base = static_cast<size_t>(gy) * grid_w_;
        for (int gx = gx0; gx <= gx1; ++gx) {
          const size_t cell_idx = row_base + gx;
          const uint32_t begin = cell_offsets_[cell_idx];
          const uint32_t end = cell_offsets_[cell_idx + 1];
          for (uint32_t k = begin; k < end; ++k) {
            const auto& p = points_[k];
            const double dx = p[0] - x;
            const double dy = p[1] - y;
            if (dx * dx + dy * dy > range_sq) continue;
            const double bx = c * dx + s * dy;
            const double by = -s * dx + c * dy;
            if (allow_front_pullaway && bx > kFrontExemptBodyX) continue;
            if (navigation::hits(bx, by, hull_, margin)) {
              return reject("obstacle_point", p[0], p[1]);
            }
          }
        }
      }
    }
    return true;
  }

 private:
  bool valid_ = false;
  std::vector<std::array<double, 2>> hull_;
  double rho_ = 0.0;
  std::array<double, 4> window_bounds_{};
  std::array<double, 2> scene_center_{};
  double scene_radius_ = 0.0;
  double env_margin_ = 0.0;

  double grid_ox_ = 0.0, grid_oy_ = 0.0;
  int grid_w_ = 0, grid_h_ = 0;
  std::vector<uint32_t> cell_offsets_;
  std::vector<std::array<double, 2>> points_;

  bool require_observed_ = false;
  double obs_res_ = 0.10, obs_ox_ = 0.0, obs_oy_ = 0.0;
  int obs_w_ = 0, obs_h_ = 0;
  std::vector<uint8_t> obs_cells_;
};

// ---------------------------------------------------------------------------
// 2. Schmitt Trigger State Policy: PivotHysteresisPolicy
//    Prevents ALIGN/ROTATING <-> MOVING chattering across the enter threshold:
//    once pivoting begins, it stays locked until |yaw_error| <= exit_tol.
// ---------------------------------------------------------------------------
struct PivotHysteresisPolicy {
  double enter_yaw_rad = 1.15;          // ~66 deg: 4WS turns <66 deg smoothly in Ackermann arc
  double start_align_progress_m = 0.20;

  bool should_pivot(bool currently_pivoting,
                    bool can_pivot,
                    bool at_goal,
                    bool near_goal,
                    bool goal_yaw_align,
                    bool approach_pivot,
                    bool start_aligned,
                    double progress_s,
                    double yaw_error,
                    double align_tol,
                    double projected_forward_v,
                    double spin_v_threshold) const {
    if (!can_pivot) return false;
    if (goal_yaw_align || approach_pivot) return true;
    if (at_goal || near_goal) return false;

    const double abs_err = std::abs(yaw_error);
    // Schmitt trigger latch: once in ALIGN/ROTATING, finish turning down to align_tol!
    if (currently_pivoting && abs_err > align_tol) {
      return true;
    }
    const bool start_align = !start_aligned && progress_s < start_align_progress_m && abs_err > align_tol;
    // Never force an X-shape in-place pivot on small/medium bypass turns (<= 60 deg)
    // just because admitted_speed briefly dipped; 4WS Ackermann + FourWsSmoothFilter
    // smoothly drives < 60 deg arcs while keeping v >= min_start_v > spin_v_threshold.
    const bool below_spin =
        (projected_forward_v <= spin_v_threshold + 0.001) && (abs_err > std::max(align_tol, 1.05));
    return abs_err > enter_yaw_rad || start_align || below_spin;
  }
};

// ---------------------------------------------------------------------------
// 3. Strategy Pattern: ForwardSafetyEvaluator
//    Hybrid immediate feedback arc (0..arc_window_s) + planned curve following
//    for the remaining braking horizon so tight S-curves & doorways do not
//    false-alarm by shooting an open-loop constant-w arc into corridor walls.
// ---------------------------------------------------------------------------
struct ForwardSafetyConfig {
  // Low-speed creep must be checked at its actual speed. A fixed 0.22 m/s
  // lookahead made a 0.01 m/s turn look like a high-speed collision and caused
  // stop/GO near corners. The braking horizon still uses reaction_s below.
  double min_check_v_mps = 0.05;
  double reaction_s = 0.60;
  double arc_window_s = 0.30;
  double max_horizon_s = 1.60;
  double step_s = 0.04;
  double clearance_extra_m = 0.0;
  double arc_decay_tau_s = 0.35;
};

struct ForwardSafetyEvaluator {
  ForwardSafetyConfig cfg{};

  bool check_motion(const SceneSnapshot& scene,
                    const Curve* curve,
                    double progress_s,
                    double x, double y, double yaw,
                    double cmd_v, double cmd_w,
                    double decel,
                    ClearanceFailure* out_failure = nullptr,
                    double* out_check_v = nullptr) const {
    const double check_v = std::max(cmd_v, cfg.min_check_v_mps);
    if (out_check_v) *out_check_v = check_v;
    const double safe_decel = std::max(0.05, decel);
    const double horizon = std::min(cfg.max_horizon_s, cfg.reaction_s + check_v / safe_decel);

    double px = x, py = y, a = yaw;
    double arc_end_s = progress_s;
    double curve_dx = 0.0, curve_dy = 0.0;
    bool curve_attached = false;

    bool start_margin_grace_used = false;
    for (double t = 0.0; t <= horizon + 1e-9; t += cfg.step_s) {
      if (!scene.clear(px, py, a, cfg.clearance_extra_m, out_failure)) {
        // A point at the current start pose that is outside the physical hull
        // but inside the safety margin is not a reason to reject the entire
        // path. Allow a very short escape window; a real body hit still fails
        // immediately.
        if (!start_margin_grace_used && t <= cfg.step_s + 1e-9 &&
            out_failure && out_failure->cause &&
            std::string(out_failure->cause) == "obstacle_point_in_margin") {
          start_margin_grace_used = true;
        } else {
          return false;
        }
      }
      if (t < cfg.arc_window_s || curve == nullptr) {
        const double w_t = (t <= cfg.arc_window_s)
                               ? cmd_w
                               : cmd_w * std::exp(-(t - cfg.arc_window_s) / cfg.arc_decay_tau_s);
        a += w_t * cfg.step_s;
        px += check_v * std::cos(a) * cfg.step_s;
        py += check_v * std::sin(a) * cfg.step_s;
      } else {
        if (!curve_attached) {
          arc_end_s = curve->nearest(px, py);
          const auto anchor = curve->at(arc_end_s);
          curve_dx = px - anchor.x;
          curve_dy = py - anchor.y;
          curve_attached = true;
        }
        const double ds = check_v * (t - cfg.arc_window_s + cfg.step_s);
        const double target_s = std::min(curve->length, arc_end_s + ds);
        const auto sample = curve->at(target_s);
        // Smoothly decay lateral offset onto the planned B-spline.
        const double blend = std::exp(-(t - cfg.arc_window_s) / 0.40);
        px = sample.x + curve_dx * blend;
        py = sample.y + curve_dy * blend;
        a = sample.yaw;
        if (target_s >= curve->length - 1e-4) break;
      }
    }
    return true;
  }
};

// ---------------------------------------------------------------------------
// 4. Debounced Non-Blocking Gate: CorridorClearanceGate
//    - Absorbs 1-frame lidar noise via debounce_frames (2 frames)
//    - Never silences replanning or reverse recovery!
//    - Resumes cleanly after confirm_frames distinct fresh scans >= settle_s.
// ---------------------------------------------------------------------------
class CorridorClearanceGate {
 public:
  int debounce_frames = 2;
  int confirm_frames = 2;
  double settle_s = 0.50;

  void reset() {
    consecutive_blocks_ = 0;
    blocked_ = false;
    clear_frames_ = 0;
    clear_since_s_ = 0.0;
    first_scene_ns_ = 0;
    first_scan_ns_ = 0;
    last_scene_ns_ = 0;
    last_scan_ns_ = 0;
  }

  void reset_clear_progress(int64_t scene_ns, int64_t scan_ns) {
    clear_frames_ = 0;
    last_scene_ns_ = scene_ns;
    last_scan_ns_ = scan_ns;
  }

  // Returns true if the blockage is confirmed (debounced) and motion must stop.
  bool on_blocked_tick(int64_t scene_ns, int64_t scan_ns) {
    ++consecutive_blocks_;
    clear_frames_ = 0;
    last_scene_ns_ = scene_ns;
    last_scan_ns_ = scan_ns;
    if (consecutive_blocks_ >= debounce_frames) {
      blocked_ = true;
    }
    return blocked_;
  }

  void on_clear_tick_when_unblocked() {
    consecutive_blocks_ = 0;
  }

  bool is_blocked() const { return blocked_; }
  int consecutive_blocks() const { return consecutive_blocks_; }

  // Called while blocked when a candidate forward/turn motion passes safety.
  // Returns true once distinct fresh scans confirm the corridor is clear.
  bool confirm_clear(bool rotation_observed, bool scan_fresh,
                     int64_t scene_ns, int64_t scan_ns, double now_s) {
    if (!blocked_) return true;
    if (!rotation_observed || !scan_fresh) {
      clear_frames_ = 0;
      last_scene_ns_ = scene_ns;
      last_scan_ns_ = scan_ns;
      return false;
    }
    if (scene_ns > last_scene_ns_ && scan_ns > last_scan_ns_) {
      if (clear_frames_ == 0) {
        clear_since_s_ = now_s;
        first_scene_ns_ = scene_ns;
        first_scan_ns_ = scan_ns;
      }
      ++clear_frames_;
      last_scene_ns_ = scene_ns;
      last_scan_ns_ = scan_ns;
    }
    const int64_t settle_ns = static_cast<int64_t>(settle_s * 1e9);
    const bool span_ok = (last_scene_ns_ - first_scene_ns_ >= settle_ns) &&
                         (last_scan_ns_ - first_scan_ns_ >= settle_ns);
    if (clear_frames_ >= confirm_frames && (now_s - clear_since_s_ >= settle_s) && span_ok) {
      reset();
      return true;
    }
    return false;
  }

 private:
  int consecutive_blocks_ = 0;
  bool blocked_ = false;
  int clear_frames_ = 0;
  double clear_since_s_ = 0.0;
  int64_t first_scene_ns_ = 0, first_scan_ns_ = 0;
  int64_t last_scene_ns_ = 0, last_scan_ns_ = 0;
};

// ---------------------------------------------------------------------------
// 5. Chain of Responsibility + Sliding-Window Quota: ObstructionRecoveryPolicy
//    Handles continuous close-range human blocking cleanly:
//      L1 Dynamic Yield (1.8 s / 8.0 s corridor) -> L2 Detour Replan ->
//      L3 Bounded Reverse (with sliding-window quota replenishment!) -> L4 Safe Standby.
// ---------------------------------------------------------------------------
enum class RecoveryDecision {
  kNone,
  kYieldWait,
  kStartReverse,
  kRearLookScan,
  kSafeHoldWait,
};

class ObstructionRecoveryPolicy {
 public:
  double yield_wait_s = 1.5;
  double corridor_yield_wait_s = 1.5;
  double close_intrusion_yield_wait_s = 1.5;
  double retry_cooldown_s = 2.0;
  double rear_look_cooldown_s = 30.0;
  double rear_look_fail_cooldown_s = 8.0;
  double quota_window_s = 25.0;
  double progress_reset_m = 1.50;
  int max_attempts_per_window = 3;
  int session_max_attempts = 8;

  void reset() {
    window_attempts_.clear();
    total_attempts_ = 0;
    blocked_since_s_ = 0.0;
    cooldown_until_s_ = 0.0;
    rear_look_cooldown_until_s_ = 0.0;
    has_anchor_ = false;
  }

  void note_moving_clear() {
    blocked_since_s_ = 0.0;
  }

  void update_forward_progress(double x, double y) {
    if (!has_anchor_) return;
    const double along = (x - anchor_x_) * std::cos(anchor_yaw_) +
                         (y - anchor_y_) * std::sin(anchor_yaw_);
    if (along >= progress_reset_m) {
      // Genuine forward escape into a new corridor: reset both window and session counters
      // so long multi-pedestrian runs never permanently exhaust reverse recovery.
      window_attempts_.clear();
      total_attempts_ = 0;
      rear_look_cooldown_until_s_ = 0.0;
      has_anchor_ = false;
    }
  }

  int recent_attempts(double now_s) {
    prune(now_s);
    return static_cast<int>(window_attempts_.size());
  }

  int total_attempts() const { return total_attempts_; }

  bool can_reverse(double now_s) {
    prune(now_s);
    return now_s >= cooldown_until_s_ &&
           static_cast<int>(window_attempts_.size()) < max_attempts_per_window &&
           total_attempts_ < session_max_attempts;
  }

  bool can_rear_look(double now_s) const {
    return now_s >= rear_look_cooldown_until_s_;
  }

  void record_reverse_started(double x, double y, double yaw, double now_s) {
    if (!has_anchor_) {
      anchor_x_ = x;
      anchor_y_ = y;
      anchor_yaw_ = yaw;
      has_anchor_ = true;
    }
    prune(now_s);
    window_attempts_.push_back(now_s);
    ++total_attempts_;
    blocked_since_s_ = 0.0;
  }

  void record_reverse_finished(double travelled_m, double min_travel_m, double now_s) {
    // Do not burn a reverse quota slot if aborted at < 2 cm (zero movement).
    if (travelled_m < 0.02 && !window_attempts_.empty()) {
      window_attempts_.pop_back();
      if (total_attempts_ > 0) --total_attempts_;
      cooldown_until_s_ = now_s + std::min(retry_cooldown_s, 1.5);
    } else if (travelled_m < min_travel_m) {
      cooldown_until_s_ = now_s + retry_cooldown_s;
    } else {
      cooldown_until_s_ = now_s + 0.8;
    }
  }

  void record_rear_look_started(double now_s) {
    blocked_since_s_ = 0.0;
    rear_look_cooldown_until_s_ = now_s + rear_look_cooldown_s;
  }

  void record_rear_look_completed(double now_s, bool success) {
    blocked_since_s_ = 0.0;
    if (success) {
      // Rear environment has just been visually confirmed by forward LiDAR:
      // refresh the reverse quota so the robot can safely back up or detour.
      window_attempts_.clear();
      if (total_attempts_ >= session_max_attempts) {
        total_attempts_ = std::max(0, session_max_attempts - 1);
      }
      cooldown_until_s_ = now_s + 0.3;
      rear_look_cooldown_until_s_ = now_s + rear_look_cooldown_s;
    } else {
      rear_look_cooldown_until_s_ = now_s + rear_look_fail_cooldown_s;
    }
  }

  RecoveryDecision evaluate(bool blocked, bool reverse_enabled,
                            bool rear_potentially_clear, double now_s,
                            bool corridor_blocked = false,
                            bool close_front_intrusion = false,
                            bool can_pivot_for_rear_look = true) {
    if (!blocked) {
      blocked_since_s_ = 0.0;
      return RecoveryDecision::kNone;
    }
    if (blocked_since_s_ <= 0.0) {
      blocked_since_s_ = now_s;
    }
    const double wait_s = close_front_intrusion
                              ? close_intrusion_yield_wait_s
                              : (corridor_blocked ? corridor_yield_wait_s : yield_wait_s);
    if (now_s - blocked_since_s_ < wait_s) {
      return RecoveryDecision::kYieldWait;
    }
    if (reverse_enabled && rear_potentially_clear && can_reverse(now_s)) {
      return RecoveryDecision::kStartReverse;
    }
    // If reverse quota is exhausted OR rear space is unobserved, instead of passively
    // waiting forever, rotate in place to scan the rear with the forward LiDAR and
    // refresh the map + reverse budget.
    // Rotate in place to look behind ONLY when the rear is genuinely unobserved.
    // A merely exhausted reverse quota (rear already known clear) must not trigger a
    // ~20 s 180-deg look-and-return; wait for the sliding window to refill instead.
    if (reverse_enabled && can_pivot_for_rear_look && can_rear_look(now_s) && !rear_potentially_clear) {
      return RecoveryDecision::kRearLookScan;
    }
    return RecoveryDecision::kSafeHoldWait;
  }

 private:
  void prune(double now_s) {
    while (!window_attempts_.empty() && now_s - window_attempts_.front() > quota_window_s) {
      window_attempts_.pop_front();
    }
  }

  std::deque<double> window_attempts_;
  int total_attempts_ = 0;
  double blocked_since_s_ = 0.0;
  double cooldown_until_s_ = 0.0;
  double rear_look_cooldown_until_s_ = 0.0;
  bool has_anchor_ = false;
  double anchor_x_ = 0.0, anchor_y_ = 0.0, anchor_yaw_ = 0.0;
};

// ---------------------------------------------------------------------------
// 6. Exponential Backoff: ReplanBackoffPolicy
//    Stops scan_planner_node from burning 77% CPU spinning on repeated
//    a_star_init_zero_paths at the exact same blocked robot pose.
// ---------------------------------------------------------------------------
class ReplanBackoffPolicy {
 public:
  double base_delay_s = 0.25;
  double max_delay_s = 1.00;
  double pose_move_reset_m = 0.12;
  double target_move_reset_m = 0.12;

  void reset() {
    consecutive_fails_ = 0;
    last_attempt_s_ = 0.0;
    has_pose_ = false;
  }

  bool should_skip(double x, double y, double gx, double gy, double now_s) {
    if (consecutive_fails_ <= 0) return false;
    if (has_pose_) {
      if (std::hypot(x - last_x_, y - last_y_) >= pose_move_reset_m ||
          std::hypot(gx - last_gx_, gy - last_gy_) >= target_move_reset_m) {
        reset();
        return false;
      }
    }
    const double delay = std::min(max_delay_s, base_delay_s * std::pow(2.0, std::min(consecutive_fails_ - 1, 3)));
    return (now_s - last_attempt_s_) < delay;
  }

  void record_failure(double x, double y, double gx, double gy, double now_s) {
    if (has_pose_ &&
        (std::hypot(x - last_x_, y - last_y_) >= pose_move_reset_m ||
         std::hypot(gx - last_gx_, gy - last_gy_) >= target_move_reset_m)) {
      consecutive_fails_ = 0;
    }
    ++consecutive_fails_;
    last_x_ = x;
    last_y_ = y;
    last_gx_ = gx;
    last_gy_ = gy;
    last_attempt_s_ = now_s;
    has_pose_ = true;
  }

  void record_success() { reset(); }
  int consecutive_failures() const { return consecutive_fails_; }

 private:
  int consecutive_fails_ = 0;
  double last_attempt_s_ = 0.0;
  bool has_pose_ = false;
  double last_x_ = 0.0, last_y_ = 0.0, last_gx_ = 0.0, last_gy_ = 0.0;
};

// ---------------------------------------------------------------------------
// 7. Universal 4WS Curvature & Anti-Scrub Output Filter: FourWsSmoothFilter
//    Guarantees smooth, continuous wheel angles across ALL routes & states
//    (straights, S-curves, replan switches, FINAL_APPROACH, REVERSING):
//      - Seeds curvature from actual physical 4WS wheel angles on resume
//      - Low-pass + curvature-rate clamp (|dkappa/dt| <= max_dkappa_dt)
//      - Zero-crossing micro-deadzone to prevent left<->right wheel chatter
//      - Pre-alignment anti-scrub speed taper when wheels lag target > 22 deg
// ---------------------------------------------------------------------------
struct FourWsSmoothConfig {
  double wheel_base_x_m = 0.56;
  double max_curvature = 2.22;            // ~0.45 m min Ackermann turn radius
  double kappa_lpf_tau_s = 0.22;          // smooth curvature time constant
  double max_dkappa_dt = 0.80;            // max curvature rate (m^-1/s -> ~13 deg/s wheel steer)
  double zero_deadzone_kappa = 0.04;      // < 0.7 deg wheel angle snaps cleanly to 0
  double prealign_taper_rad = 0.24;       // ~14 deg: start tapering forward speed
  double prealign_crawl_rad = 0.38;       // ~22 deg: hold crawl speed until wheels align
};

class FourWsSmoothFilter {
 public:
  FourWsSmoothConfig cfg{};

  void reset(double initial_kappa = 0.0) {
    kappa_ = std::clamp(initial_kappa, -cfg.max_curvature, cfg.max_curvature);
    initialized_ = true;
  }

  void invalidate() { initialized_ = false; }

  // Estimate current physical Ackermann curvature from measured 4WS steer angles
  // (fl, fr, rl, rr). Returns 0 if wheels are currently in X-shape pivot pose.
  static double measured_wheel_kappa(const std::array<double, 4>& q, double wheel_base_x_m) {
    if (wheel_base_x_m <= 1e-3) return 0.0;
    // Detect X-shape in-place pivot (fl and fr strongly opposite signs).
    if (q[0] * q[1] < -0.08 && std::abs(q[0]) > 0.35 && std::abs(q[1]) > 0.35) {
      return 0.0;
    }
    const double df = std::clamp(0.5 * (q[0] + q[1]), -1.25, 1.25);
    const double dr = std::clamp(0.5 * (q[2] + q[3]), -1.25, 1.25);
    return std::clamp((std::tan(df) - std::tan(dr)) / wheel_base_x_m, -2.22, 2.22);
  }

  // Smoothly shape (v, w) for ANY translating state (MOVING / FINAL_APPROACH / REVERSING).
  // Preserves emergency stops (v == 0) immediately and never violates spin threshold.
  void filter_translating(double& v, double& w, double dt,
                          const std::array<double, 4>& measured_q,
                          double min_start_v, double wmax) {
    if (std::abs(v) < 1e-6) {
      w = 0.0;
      return;
    }
    if (!initialized_) {
      kappa_ = std::clamp(measured_wheel_kappa(measured_q, cfg.wheel_base_x_m),
                          -cfg.max_curvature, cfg.max_curvature);
      initialized_ = true;
    }
    const double safe_dt = std::clamp(dt, 0.005, 0.10);
    double target_kappa = std::clamp(w / v, -cfg.max_curvature, cfg.max_curvature);
    if (std::abs(target_kappa) < cfg.zero_deadzone_kappa) {
      target_kappa = 0.0;
    }
    const double alpha = safe_dt / (cfg.kappa_lpf_tau_s + safe_dt);
    const double lpf = kappa_ + alpha * (target_kappa - kappa_);
    kappa_ = std::clamp(lpf,
                        kappa_ - cfg.max_dkappa_dt * safe_dt,
                        kappa_ + cfg.max_dkappa_dt * safe_dt);
    if (std::abs(kappa_) < 0.015 && target_kappa == 0.0) {
      kappa_ = 0.0;
    }
    // Ensure |v| never dips below min_start_v while w != 0 (prevents accidental X-pivot snap).
    if (std::abs(v) < min_start_v) {
      v = (v >= 0.0 ? min_start_v : -min_start_v);
    }
    w = v * kappa_;
    if (wmax > 1e-3 && std::abs(w) > wmax) {
      const double scale = wmax / std::abs(w);
      v *= scale;
      if (std::abs(v) < min_start_v) {
        v = (v >= 0.0 ? min_start_v : -min_start_v);
      }
      w = navigation::limit(w, wmax);
    }
  }

  // Anti-scrub pre-alignment taper: scales |v| down while preserving exact curvature (w/v)
  // whenever any wheel's target angle lags its real measured angle by > prealign_taper_rad.
  bool apply_prealign_taper(double& v, double& w, double max_steer_err_rad,
                            double min_start_v) const {
    const double abs_v = std::abs(v);
    if (abs_v <= min_start_v + 1e-6) return max_steer_err_rad > cfg.prealign_taper_rad;
    if (max_steer_err_rad > cfg.prealign_crawl_rad) {
      const double ratio = min_start_v / abs_v;
      v = (v >= 0.0 ? min_start_v : -min_start_v);
      w *= ratio;
      return true;
    }
    if (max_steer_err_rad > cfg.prealign_taper_rad) {
      const double frac = (max_steer_err_rad - cfg.prealign_taper_rad) /
                          std::max(1e-3, cfg.prealign_crawl_rad - cfg.prealign_taper_rad);
      const double scale = 1.0 - 0.78 * std::clamp(frac, 0.0, 1.0);
      const double v_mag = std::max(min_start_v, abs_v * scale);
      const double ratio = v_mag / abs_v;
      v = (v >= 0.0 ? v_mag : -v_mag);
      w *= ratio;
      return true;
    }
    return false;
  }

  void sync_actual(double v, double w) {
    if (std::abs(v) > 0.015) {
      kappa_ = std::clamp(w / v, -cfg.max_curvature, cfg.max_curvature);
      initialized_ = true;
    }
  }

  double kappa() const { return kappa_; }

 private:
  double kappa_ = 0.0;
  bool initialized_ = false;
};

struct PlanarCbfConfig {
  double influence_dist_m = 0.45;   // Only obstacles within env_margin + 0.45 m engage CBF
  double extra_safe_m = 0.0;        // Share exact env_margin SSOT with planner & ForwardSafetyEvaluator
  double gamma = 1.6;               // Class-K decay rate: h_dot + gamma * h >= 0
  double weight_v = 1.0;            // QP weight on (v - v_ref)^2
  double weight_w = 0.65;           // QP weight on (w - w_ref)^2 (slightly prefers gentle steer)
  int iterations = 12;              // Weighted alternating half-space projections
};

struct PlanarCbfResult {
  double v = 0.0;
  double w = 0.0;
  bool active = false;
  double min_clearance_m = 1e9;
};

// 50 Hz 2D rigid-body Control Barrier Function (CBF) safety filter for (v, w).
// Smoothly decelerates and deflects steering away from nearby obstacles using
// the exact polygon closest-point Jacobian, without external QP dependencies.
class PlanarCbfFilter {
 public:
  PlanarCbfConfig cfg;

  PlanarCbfResult filter(const SceneSnapshot& scene, double x, double y, double yaw,
                         double v_ref, double w_ref, double wmax) const {
    PlanarCbfResult res{v_ref, w_ref, false, 1e9};
    if (!scene.valid() || v_ref <= 1e-4) return res;
    const auto nearby = scene.nearest_obstacles(x, y, yaw, cfg.influence_dist_m);
    if (nearby.empty()) return res;

    const double d_safe = scene.environment_margin() + cfg.extra_safe_m;
    struct Halfspace {
      double av;
      double aw;
      double rhs;
    };
    std::vector<Halfspace> constraints;
    constraints.reserve(nearby.size());
    bool any_violated = false;
    for (const auto& obs : nearby) {
      res.min_clearance_m = std::min(res.min_clearance_m, obs.clearance);
      // Closest hull point (cx, cy) has body velocity (v - w*cy, w*cx).
      // Closing rate toward obstacle along outward normal (nx, ny):
      //   -h_dot = nx * v + (cx * ny - cy * nx) * w <= gamma * (clearance - d_safe).
      const double av = obs.nx;
      const double aw = obs.cx * obs.ny - obs.cy * obs.nx;
      // Ignore obstacles strictly behind that moving forward pulls away from unless
      // rotational swing is closing in.
      if (av <= 1e-4 && std::abs(aw) <= 1e-4) continue;
      const double h = obs.clearance - d_safe;
      const double rhs = cfg.gamma * h;
      if (av * v_ref + aw * w_ref > rhs + 1e-6) {
        any_violated = true;
      }
      constraints.push_back({av, aw, rhs});
    }
    if (!any_violated) return res;

    // Weighted projection onto intersection of CBF halfspaces + box [0, v_ref] x [-wmax, wmax].
    // In weighted metric W = diag(wv, ww), projection of (v, w) onto av*v + aw*w <= rhs is:
    //   delta = (av*v + aw*w - rhs) / (av^2/wv + aw^2/ww)
    //   v -= delta * av / wv,  w -= delta * aw / ww.
    const double inv_wv = 1.0 / std::max(1e-6, cfg.weight_v);
    const double inv_ww = 1.0 / std::max(1e-6, cfg.weight_w);
    double v = v_ref;
    double w = std::clamp(w_ref, -wmax, wmax);
    for (int iter = 0; iter < cfg.iterations; ++iter) {
      bool changed = false;
      for (const auto& c : constraints) {
        const double viol = c.av * v + c.aw * w - c.rhs;
        if (viol > 1e-6) {
          const double denom = c.av * c.av * inv_wv + c.aw * c.aw * inv_ww;
          if (denom > 1e-9) {
            const double step = viol / denom;
            v -= step * c.av * inv_wv;
            w -= step * c.aw * inv_ww;
            changed = true;
          }
        }
      }
      // Never accelerate above v_ref or reverse via forward CBF; respect yaw-rate cap.
      v = std::clamp(v, 0.0, v_ref);
      w = std::clamp(w, -wmax, wmax);
      if (!changed) break;
    }
    res.v = v;
    res.w = w;
    res.active = (std::abs(v - v_ref) > 1e-4 || std::abs(w - w_ref) > 1e-4);
    return res;
  }
};

struct FourWsArcRolloutConfig {
  double base_horizon_m = 1.35;      // Minimum lookahead rollout distance (m)
  double horizon_vel_gain_s = 1.4;   // Extra horizon per m/s of speed
  double max_horizon_m = 1.85;       // Max lookahead rollout distance (m)
  double step_m = 0.10;              // Collision check spacing along each arc (m)
  double max_curvature = 2.0;        // Max 4WS curvature (rad/m, R >= 0.50 m)
  double goal_weight = 1.0;          // Weight on endpoint distance to lookahead goal
  double clear_bonus = 1.35;         // Bonus for full-horizon collision-free travel
  double dev_weight = 0.22;          // Penalty on curvature deviation from nominal
  double side_hysteresis = 0.35;     // Penalty for flipping dodge side mid-maneuver
  double speed_weight = 0.25;        // Penalty for dropping speed below v_nom
};

struct FourWsArcRolloutResult {
  double v = 0.0;
  double w = 0.0;
  bool active = false;
  double nominal_clear_m = 0.0;
  double selected_clear_m = 0.0;
};

// 50 Hz 4WS kinematic multi-arc local rollout selector (Phase A smooth avoidance).
// Evaluates the nominal trajectory arc over 1.35..1.85 m using the exact shared
// SceneSnapshot (URDF polygon + env_margin). In open space, passes (v_nom, w_nom)
// untouched. When an obstacle appears ahead on the nominal arc, samples 15 4WS
// curvature arcs in < 0.05 ms and smoothly steers onto the best collision-free arc
// before the hard braking safety evaluator ever needs to slam v = 0.
class FourWsArcRollout {
 public:
  FourWsArcRolloutConfig cfg;

  void reset() {
    committed_side_ = 0;
    clear_nominal_streak_ = 0;
  }

  FourWsArcRolloutResult select(const SceneSnapshot& scene,
                                double x, double y, double yaw,
                                double v_nom, double w_nom,
                                double goal_x, double goal_y,
                                double min_v, double wmax, double decel) {
    FourWsArcRolloutResult out{v_nom, w_nom, false, 0.0, 0.0};
    if (!scene.valid() || v_nom <= 1e-3 || wmax <= 1e-3) return out;

    const double horizon = std::clamp(
        cfg.base_horizon_m + cfg.horizon_vel_gain_s * v_nom,
        cfg.base_horizon_m, cfg.max_horizon_m);
    const double safe_decel = std::max(0.10, decel);

    auto rollout_arc = [&](double vc, double wc, double& end_x, double& end_y) -> double {
      double px = x, py = y, pyaw = yaw;
      const double ds = cfg.step_m;
      const double dt_s = ds / std::max(0.05, vc);
      double cleared = 0.0;
      const int steps = std::max(1, static_cast<int>(std::ceil(horizon / ds)));
      for (int i = 1; i <= steps; ++i) {
        pyaw += wc * dt_s;
        px += vc * std::cos(pyaw) * dt_s;
        py += vc * std::sin(pyaw) * dt_s;
        if (!scene.clear(px, py, pyaw, 0.0)) break;
        cleared = i * ds;
        end_x = px;
        end_y = py;
      }
      return std::min(cleared, horizon);
    };

    double nom_ex = x, nom_ey = y;
    const double nom_clear = rollout_arc(v_nom, w_nom, nom_ex, nom_ey);
    out.nominal_clear_m = nom_clear;
    out.selected_clear_m = nom_clear;

    // Fast path: nominal 1.35..1.85 m arc is completely clear -> zero weaving.
    if (nom_clear >= horizon - 1e-3) {
      if (++clear_nominal_streak_ >= 20) {
        committed_side_ = 0;
      }
      return out;
    }
    clear_nominal_streak_ = 0;

    // Obstacle detected ahead on nominal arc: sample 15 4WS-feasible curvature arcs.
    const double kappa_nom = std::clamp(w_nom / std::max(0.03, v_nom), -cfg.max_curvature, cfg.max_curvature);
    static constexpr double kOffsets[15] = {
        0.0,
        +0.18, -0.18,
        +0.36, -0.36,
        +0.56, -0.56,
        +0.78, -0.78,
        +1.05, -1.05,
        +1.35, -1.35,
        +1.70, -1.70,
    };

    double best_score = 1e18;
    double best_v = v_nom;
    double best_w = w_nom;
    double best_clear = nom_clear;
    double best_dk = 0.0;
    bool found = false;

    for (double dk : kOffsets) {
      const double kc = std::clamp(kappa_nom + dk, -cfg.max_curvature, cfg.max_curvature);
      double vc = v_nom;
      if (std::abs(vc * kc) > wmax) {
        vc = std::max(min_v, wmax / std::max(1e-6, std::abs(kc)));
      }
      vc = std::min(vc, v_nom);
      const double wc = std::clamp(vc * kc, -wmax, wmax);
      const double eff_k = wc / std::max(0.03, vc);

      double ex = x, ey = y;
      const double clear_m = rollout_arc(vc, wc, ex, ey);
      const double stop_dist = (vc * vc) / (2.0 * safe_decel);
      const double min_safe_m = std::max(0.50, stop_dist + 0.22);
      // Candidate must beat braking distance AND offer meaningfully more clearance than nominal.
      if (clear_m < min_safe_m) continue;
      if (clear_m <= nom_clear + 0.15 && clear_m < horizon - 1e-3) continue;

      const double dist_goal = std::hypot(ex - goal_x, ey - goal_y);
      const double eff_dk = eff_k - kappa_nom;
      double side_pen = 0.0;
      if (committed_side_ != 0 && std::abs(eff_dk) > 0.08) {
        const int cand_side = (eff_dk > 0.0) ? 1 : -1;
        if (cand_side != committed_side_) side_pen = cfg.side_hysteresis;
      }
      const double score =
          cfg.goal_weight * dist_goal
          - cfg.clear_bonus * (clear_m / horizon)
          + cfg.dev_weight * std::abs(eff_dk)
          + side_pen
          + cfg.speed_weight * std::max(0.0, v_nom - vc);
      if (score < best_score) {
        best_score = score;
        best_v = vc;
        best_w = wc;
        best_clear = clear_m;
        best_dk = eff_dk;
        found = true;
      }
    }

    if (found && (std::abs(best_w - w_nom) > 1e-3 || std::abs(best_v - v_nom) > 1e-3)) {
      if (std::abs(best_dk) > 0.08) {
        committed_side_ = (best_dk > 0.0) ? 1 : -1;
      }
      out.v = best_v;
      out.w = best_w;
      out.active = true;
      out.selected_clear_m = best_clear;
    }
    return out;
  }

 private:
  int committed_side_ = 0;
  int clear_nominal_streak_ = 0;
};

}  // namespace navigation
