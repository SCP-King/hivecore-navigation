#pragma once

#include "navigation/scene_snapshot.hpp"

namespace navigation {

// Keep the turn radius clear of the inner wheel's ICR singularity.
inline double max_ackermann_curvature(double wheel_base_y, double delta_y) {
  return 1.0 / (2.05 * std::max(0.05, 0.5 * wheel_base_y + delta_y));
}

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
  double max_curvature = max_ackermann_curvature(0.27, 0.085);
  double kappa_lpf_tau_s = 0.22;          // smooth curvature time constant
  double max_dkappa_dt = 0.80;            // max curvature rate (m^-1/s -> ~13 deg/s wheel steer)
  double zero_deadzone_kappa = 0.04;      // < 0.7 deg wheel angle snaps cleanly to 0
  double prealign_taper_rad = 0.18;       // ~10 deg: start tapering forward speed before chassis 17 deg mode-switch
  double prealign_crawl_rad = 0.27;       // ~15.5 deg (< 17 deg mode_switch_psi_rad): hold crawl until wheels align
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
                          double min_start_v, double wmax,
                          double curvature_rate_scale = 1.0) {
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
    const double max_step = cfg.max_dkappa_dt * curvature_rate_scale * safe_dt;
    kappa_ = std::clamp(lpf,
                        kappa_ - max_step,
                        kappa_ + max_step);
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

struct DynamicObstacleTrack {
  double x = 0.0;        // centroid x in map frame (m)
  double y = 0.0;        // centroid y in map frame (m)
  double vx = 0.0;       // velocity x in map frame (m/s)
  double vy = 0.0;       // velocity y in map frame (m/s)
  double radius = 0.25;  // half-extent radius (m)
  int64_t id = -1;       // tracker identity, when available
};

// Signed perpendicular distance from the track's velocity line.
inline double track_lateral_offset(double x, double y, const DynamicObstacleTrack& track) {
  return (track.vx * (y - track.y) - track.vy * (x - track.x)) /
         std::hypot(track.vx, track.vy);
}

inline const DynamicObstacleTrack* nearest_oncoming_dynamic_threat(
    double x, double y, double yaw, const std::vector<DynamicObstacleTrack>& tracks,
    double forward_speed = 0.0) {
  const DynamicObstacleTrack* nearest = nullptr;
  double nearest_dist = 5.8;
  const double c = std::cos(yaw);
  const double s = std::sin(yaw);
  for (const auto& track : tracks) {
    const double speed = std::hypot(track.vx, track.vy);
    const double dx = track.x - x, dy = track.y - y;
    const double dist = std::hypot(dx, dy);
    if (!(speed >= 0.20 && dist > 1e-6 && dist <= nearest_dist)) continue;
    const double closing = -(dx * track.vx + dy * track.vy) / dist;
    const double track_forward = track.vx * c + track.vy * s;
    const double forward_along_ray = -forward_speed * track_forward / speed;
    const double t_closest = (closing * dist / speed) / (speed + std::max(0.0, forward_along_ray));
    if (closing >= 0.18 && t_closest <= 7.0 &&
        std::abs(track_lateral_offset(x, y, track)) <= 1.25) {
      nearest = &track;
      nearest_dist = dist;
    }
  }
  return nearest;
}

inline bool has_oncoming_dynamic_threat(
    double x, double y, double yaw, const std::vector<DynamicObstacleTrack>& tracks) {
  return nearest_oncoming_dynamic_threat(x, y, yaw, tracks) != nullptr;
}

// Look a short distance along the commanded arc so an initial turn from the
// velocity line can qualify even when the instantaneous lateral velocity is zero.
inline bool increases_track_lateral_separation(double x, double y, double yaw, double v, double w,
                                               const DynamicObstacleTrack& track) {
  if (std::hypot(track.vx, track.vy) < 0.20) return false;
  const double offset = track_lateral_offset(x, y, track);
  const double heading = yaw + 0.25 * w;
  const double next_offset = track_lateral_offset(
      x + 0.5 * v * std::cos(heading), y + 0.5 * v * std::sin(heading), track);
  return offset * next_offset >= 0.0 && std::abs(next_offset) > std::abs(offset) + 0.005;
}

// Evaluate clearance between robot hull at (x, y, yaw) and moving tracks predicted to future time t_s.
// Returns false if any predicted moving obstacle intersects hull + env_margin + r_eff; also outputs
// the minimum extra separation (> 0 when clear) for smooth social-passing scoring.
inline bool dynamic_tracks_clear_at(const SceneSnapshot& scene,
                                    double x, double y, double yaw, double t_s,
                                    const std::vector<DynamicObstacleTrack>& tracks,
                                    double* min_extra_sep_out = nullptr,
                                    double prediction_horizon_s = 3.0) {
  if (tracks.empty() || !scene.valid()) {
    if (min_extra_sep_out) *min_extra_sep_out = 1e9;
    return true;
  }
  const double tc = std::clamp(t_s, 0.0, prediction_horizon_s);
  const double c = std::cos(yaw);
  const double s = std::sin(yaw);
  const auto& hull = scene.hull();
  const double env_m = scene.environment_margin();
  const double rho = scene.footprint_radius();
  double min_sep = 1e9;
  for (const auto& tr : tracks) {
    const double ox = tr.x + tr.vx * tc;
    const double oy = tr.y + tr.vy * tc;
    const double dx = ox - x;
    const double dy = oy - y;
    const double r_eff = std::clamp(tr.radius, 0.14, 0.70) + 0.06 * tc;
    const double dist_center = std::hypot(dx, dy);
    if (dist_center > rho + env_m + r_eff + 0.80) continue;
    const double bx = c * dx + s * dy;
    const double by = -s * dx + c * dy;
    if (navigation::hits(bx, by, hull, env_m + r_eff)) {
      if (min_extra_sep_out) *min_extra_sep_out = 0.0;
      return false;
    }
    const double approx_sep = std::max(0.0, dist_center - (rho + env_m + r_eff));
    min_sep = std::min(min_sep, approx_sep);
  }
  if (min_extra_sep_out) *min_extra_sep_out = min_sep;
  return true;
}

struct PlanarCbfConfig {
  double influence_dist_m = 0.45;   // Only obstacles within env_margin + 0.45 m engage CBF
  double extra_safe_m = 0.0;        // Share exact env_margin SSOT with planner & ForwardSafetyEvaluator
  double gamma = 2.4;               // Class-K decay rate: h_dot + gamma * h >= 0
  double dynamic_gamma = 1.6;       // Preserve braking for approaching tracks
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
// Smoothly decelerates and deflects steering away from nearby static & moving
// obstacles using the exact polygon closest-point Jacobian + relative velocity.
class PlanarCbfFilter {
 public:
  PlanarCbfConfig cfg;

  PlanarCbfResult filter(const SceneSnapshot& scene, double x, double y, double yaw,
                         double v_ref, double w_ref, double wmax,
                         const std::vector<DynamicObstacleTrack>* dynamic_tracks = nullptr,
                         const SceneSnapshot* fast_scene = nullptr,
                         bool certified_dynamic_escape = false) const {
    PlanarCbfResult res{v_ref, w_ref, false, 1e9};
    if (!scene.valid() || v_ref <= 1e-4) return res;
    const bool has_dyn = (dynamic_tracks != nullptr && !dynamic_tracks->empty());
    const double c = std::cos(yaw);
    const double s = std::sin(yaw);
    std::function<bool(const SceneSnapshot::NearbyObstacle&)> exclude_track_point;
    if (certified_dynamic_escape && has_dyn) {
      exclude_track_point = [&](const SceneSnapshot::NearbyObstacle& obs) {
        if (obs.clearance < 0.22) return false;
        const double ox = x + c * obs.bx - s * obs.by;
        const double oy = y + s * obs.bx + c * obs.by;
        for (const auto& tr : *dynamic_tracks) {
          const double r_eff = std::clamp(tr.radius, 0.14, 0.70);
          if (std::hypot(ox - tr.x, oy - tr.y) <= r_eff + 0.40 &&
              increases_track_lateral_separation(x, y, yaw, v_ref, w_ref, tr)) {
            res.min_clearance_m = std::min(res.min_clearance_m, obs.clearance);
            return true;
          }
        }
        return false;
      };
    }
    // Exclude duplicate track returns before selecting the closest point in each
    // sector so a wall behind those returns still contributes its own constraint.
    auto nearby = scene.nearest_obstacles(x, y, yaw, cfg.influence_dist_m, exclude_track_point);
    if (fast_scene != nullptr && fast_scene->valid()) {
      const auto fast_nearby =
          fast_scene->nearest_obstacles(x, y, yaw, cfg.influence_dist_m, exclude_track_point);
      nearby.insert(nearby.end(), fast_nearby.begin(), fast_nearby.end());
    }
    if (nearby.empty() && !has_dyn) return res;

    const double d_safe = scene.environment_margin() + cfg.extra_safe_m;
    struct Halfspace {
      double av;
      double aw;
      double rhs;
    };
    std::vector<Halfspace> constraints;
    constraints.reserve(nearby.size() + (has_dyn ? dynamic_tracks->size() : 0));
    bool any_violated = false;
    for (const auto& obs : nearby) {
      res.min_clearance_m = std::min(res.min_clearance_m, obs.clearance);
      // Closest hull point (cx, cy) has body velocity (v - w*cy, w*cx).
      // Closing rate toward obstacle along outward normal (nx, ny):
      //   -h_dot = nx * v + (cx * ny - cy * nx) * w <= gamma * (clearance - d_safe).
      const double av = obs.nx;
      const double aw = obs.cx * obs.ny - obs.cy * obs.nx;
      if (av <= 1e-4 && std::abs(aw) <= 1e-4) continue;
      const double h = obs.clearance - d_safe;
      const double rhs = cfg.gamma * h;
      if (av * v_ref + aw * w_ref > rhs + 1e-6) {
        any_violated = true;
      }
      constraints.push_back({av, aw, rhs});
    }

    // Relative-velocity dynamic obstacle CBF constraints (4.5C):
    //   h_dot = -nx*(v - bvx) - (cx*ny - cy*nx)*w + ny*bvy >= -gamma*h
    //   <=> nx*v + (cx*ny - cy*nx)*w <= gamma*h + (nx*bvx + ny*bvy).
    if (has_dyn) {
      const double rho = scene.footprint_radius();
      const double dyn_influence = cfg.influence_dist_m + 0.90;  // 1.35 m early dynamic CBF
      for (const auto& tr : *dynamic_tracks) {
        const double dx = tr.x - x;
        const double dy = tr.y - y;
        const double dist = std::hypot(dx, dy);
        const double r_eff = std::clamp(tr.radius, 0.14, 0.70);
        const double clearance = dist - rho - r_eff;
        if (clearance > d_safe + dyn_influence) continue;
        res.min_clearance_m = std::min(res.min_clearance_m, clearance);
        if (dist < 1e-4) continue;
        const double bx = c * dx + s * dy;
        const double by = -s * dx + c * dy;
        const double nx = bx / dist;
        const double ny = by / dist;
        const double bvx = c * tr.vx + s * tr.vy;
        const double bvy = -s * tr.vx + c * tr.vy;
        // Effective front lever arm for steering deflection away from oncoming track.
        const double cx = rho * 0.65 * nx;
        const double cy = rho * 0.65 * ny;
        const double av = nx;
        const double aw = (nx > 0.0 ? (0.35 * ny) : (cx * ny - cy * nx));
        const double h = clearance - d_safe;
        const double obs_recede = nx * bvx + ny * bvy;  // negative when approaching robot!
        // Use exact rectangular hull clearance (not circumscribed circle rho) so a
        // certified lateral escape at 0.5..0.9 m real clearance isn't falsely choked.
        const bool hull_critical =
            navigation::hits(bx, by, scene.hull(), d_safe + r_eff + 0.20);
        const bool critically_closing = hull_critical && (av * v_ref + aw * w_ref > 0.05);
        if (certified_dynamic_escape && !critically_closing &&
            increases_track_lateral_separation(x, y, yaw, v_ref, w_ref, tr)) continue;
        const double rhs = cfg.dynamic_gamma * h + obs_recede;
        if (av * v_ref + aw * w_ref > rhs + 1e-6) {
          any_violated = true;
        }
        constraints.push_back({av, aw, rhs});
      }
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

struct FourWsLatticeConfig {
  double stage1_len_m = 0.90;        // Compact Stage-1 obstacle avoidance arc length (m)
  double stage2_len_m = 1.00;        // Compact Stage-2 return-to-route S-curve length (m)
  double blend_len_m = 0.20;         // Smooth curvature transition length between k1 and k2 (m)
  double step_m = 0.08;              // Exact URDF polygon collision check spacing (m)
  double max_curvature = 1.75;       // Max 4WS curvature (rad/m, R >= 0.57 m)
  double max_delta_kappa = 2.80;     // Max |k2 - k1| for crisp close-range S-curve counter-steer
  double goal_weight = 1.35;         // Strong pull back to SCAN reference route
  double heading_weight = 0.30;      // Terminal heading alignment toward target
  double clear_bonus = 1.15;         // Balanced reward for collision-free travel (no wide-swing bias)
  double smooth_weight = 0.55;       // Prefer minimal steering deflection around obstacles
  double cross_track_weight = 0.45;  // Penalize Stage-1 midpoint lateral swing off reference chord
  double side_hysteresis = 0.35;     // Penalty for flipping dodge side mid-maneuver
  double speed_weight = 0.25;        // Penalty for dropping speed below v_nom
  double soft_clear_target_m = 0.22;
  double soft_clear_weight = 3.2;
};

struct FourWsLatticePathResult {
  bool ok = false;
  std::vector<std::array<double, 3>> points;  // (x, y, yaw) at ~step_m spacing
  double k1 = 0.0;
  double k2 = 0.0;
  double length_m = 0.0;
  int dodge_side = 0;  // +1 left, -1 right, 0 straight
};

struct LatticeCandidateSummary {
  bool valid;
  int side;  // +1 left, -1 right, 0 center
  double v, w, k1, k2, clear_m, min_clear_m, dist_goal_m;
  double end_x, end_y, end_yaw, score, side_penalty;
  bool stage1_full;
};

struct LatticeDecisionTelemetry {
  bool evaluated;
  int committed_side_before, committed_side_after;
  double goal_x, goal_y, horizon_m, nom_v, nom_w, nom_clear_m;
  bool old_nominal_feasible, committed_side_feasible, oncoming_active;
  int evaluated_candidates, feasible_candidates;
  LatticeCandidateSummary best_left, best_right, best_committed, selected;

  void record(const LatticeCandidateSummary& candidate, bool wins) {
    ++feasible_candidates;
    auto update = [&](LatticeCandidateSummary& best) {
      if (!best.valid || candidate.score < best.score) best = candidate;
    };
    if (candidate.side > 0) update(best_left);
    if (candidate.side < 0) update(best_right);
    if (committed_side_before && candidate.side == committed_side_before) update(best_committed);
    if (wins) selected = candidate;
  }
};

struct FourWsLatticeCmdResult {
  double v = 0.0;
  double w = 0.0;
  bool active = false;
  bool dynamic_triggered = false;
  bool fast_triggered = false;
  bool speed_yielded = false;
  double nominal_clear_m = 0.0;
  double selected_clear_m = 0.0;
  double k1 = 0.0;
  double k2 = 0.0;
  bool certified_dynamic_escape = false;
};

// Phase B Unified 4WS Two-Stage Kinematic S-Curve Lattice Planner.
// Shared identically by BOTH scan_planner (planner_manager) and navigation_controller (50 Hz):
// generates continuous-curvature two-stage S-curves (dodge out with k1 -> smoothly
// blend -> re-align onto global route with k2, including analytical target-homing k2_aim)
// verified directly against SceneSnapshot (URDF polygon + shared environment_margin).
class FourWsLatticePlanner {
 public:
  FourWsLatticeConfig cfg;

  void reset() {
    committed_side_ = 0;
    clear_nominal_streak_ = 0;
  }

  static double wrap_angle(double a) {
    while (a > M_PI) a -= 2.0 * M_PI;
    while (a < -M_PI) a += 2.0 * M_PI;
    return a;
  }

  // Generate a collision-certified 4WS S-curve path from (sx, sy, syaw) toward (gx, gy).
  // Used by SCANPlannerManager when drone B-spline fails, gets rejected by the controller
  // collision model, or during active local detouring.
  FourWsLatticePathResult plan_path(const SceneSnapshot& scene,
                                    double sx, double sy, double syaw,
                                    double gx, double gy,
                                    int preferred_side = 0) const {
    FourWsLatticePathResult best;
    if (!scene.valid()) return best;
    const double dist_goal = std::hypot(gx - sx, gy - sy);
    if (dist_goal < 0.20) return best;

    const bool start_clear = scene.clear(sx, sy, syaw, 0.0);
    const double start_c0 = start_clear ? 1.0 : scene.min_signed_clearance(sx, sy, syaw);
    if (!start_clear && start_c0 < -0.045) return best;

    const double total_len = std::clamp(dist_goal, 0.70, 2.40);
    // When escaping a close front/corner obstacle (!start_clear), use a short 0.32 m
    // Stage-1 peel-out followed immediately by Stage-2 counter-steer so the rear corner
    // glides past the obstacle instead of swinging outward into it!
    const double l1 = start_clear ? (0.50 * total_len) : std::min(0.32, 0.35 * total_len);
    const double l2 = total_len - l1;
    const double ds = cfg.step_m;
    const int n1 = std::max(3, static_cast<int>(std::round(l1 / ds)));
    const int n2 = std::max(3, static_cast<int>(std::round(l2 / ds)));
    const int n_blend = std::max(1, static_cast<int>(std::round((start_clear ? cfg.blend_len_m : 0.16) / ds)));

    static constexpr double kStage1[11] = {
        0.0, +0.25, -0.25, +0.55, -0.55, +0.90, -0.90, +1.25, -1.25, +1.70, -1.70,
    };
    static constexpr double kStage2Base[7] = {
        0.0, +0.25, -0.25, +0.60, -0.60, +1.00, -1.00,
    };

    double best_score = 1e18;
    std::vector<std::array<double, 3>> stage1_pts;
    std::vector<std::array<double, 3>> cand_pts;
    stage1_pts.reserve(static_cast<size_t>(n1 + 1));
    cand_pts.reserve(static_cast<size_t>(n1 + n2 + 1));

    for (double k1_raw : kStage1) {
      const double k1 = std::clamp(k1_raw, -cfg.max_curvature, cfg.max_curvature);
      stage1_pts.clear();
      double px = sx, py = sy, pyaw = syaw;
      stage1_pts.push_back({px, py, pyaw});
      bool s1_ok = true;
      bool escaping = !start_clear;
      double prev_c = start_c0;
      for (int i = 1; i <= n1; ++i) {
        const double dth = k1 * ds;
        px += ds * std::cos(pyaw + 0.5 * dth);
        py += ds * std::sin(pyaw + 0.5 * dth);
        pyaw = wrap_angle(pyaw + dth);
        if (!scene.clear(px, py, pyaw, 0.0)) {
          if (escaping && i * ds <= 0.32) {
            const double cur_c = scene.min_signed_clearance(px, py, pyaw);
            if (cur_c >= prev_c + 0.003 && cur_c >= -0.045) {
              prev_c = cur_c;
              stage1_pts.push_back({px, py, pyaw});
              continue;
            }
          }
          s1_ok = false;
          break;
        }
        escaping = false;
        stage1_pts.push_back({px, py, pyaw});
      }
      if (!s1_ok || escaping) continue;

      // Analytical Stage-2 target-homing curvature from Stage-1 midpoint straight to (gx, gy).
      const double mx = px, my = py, myaw = pyaw;
      const double rem_d = std::hypot(gx - mx, gy - my);
      const double aim_err = wrap_angle(std::atan2(gy - my, gx - mx) - myaw);
      const double k2_aim = std::clamp(
          2.0 * std::sin(aim_err) / std::max(0.35, rem_d),
          -cfg.max_curvature, cfg.max_curvature);

      std::array<double, 8> k2_list{};
      k2_list[0] = k2_aim;
      for (int j = 0; j < 7; ++j) k2_list[j + 1] = kStage2Base[j];

      for (double k2_raw : k2_list) {
        const double k2 = std::clamp(k2_raw, -cfg.max_curvature, cfg.max_curvature);
        if (std::abs(k2 - k1) > cfg.max_delta_kappa) continue;

        cand_pts = stage1_pts;
        double qx = mx, qy = my, qyaw = myaw;
        bool s2_ok = true;
        double min_goal_d = std::hypot(gx - qx, gy - qy);
        int reached_idx = static_cast<int>(cand_pts.size()) - 1;
        for (int i = 1; i <= n2; ++i) {
          const double alpha = std::min(1.0, static_cast<double>(i) / static_cast<double>(n_blend));
          const double k_cur = (1.0 - alpha) * k1 + alpha * k2;
          const double dth = k_cur * ds;
          qx += ds * std::cos(qyaw + 0.5 * dth);
          qy += ds * std::sin(qyaw + 0.5 * dth);
          qyaw = wrap_angle(qyaw + dth);
          if (!scene.clear(qx, qy, qyaw, 0.0)) {
            s2_ok = false;
            break;
          }
          cand_pts.push_back({qx, qy, qyaw});
          const double gd = std::hypot(gx - qx, gy - qy);
          if (gd < min_goal_d) {
            min_goal_d = gd;
            reached_idx = static_cast<int>(cand_pts.size()) - 1;
          }
          if (gd < 0.12) break;
        }
        if (!s2_ok) continue;

        // Trim tail if the path already passed closest approach to goal.
        if (reached_idx + 1 < static_cast<int>(cand_pts.size()) && reached_idx >= n1) {
          cand_pts.resize(static_cast<size_t>(reached_idx + 1));
        }
        const auto& end_pt = cand_pts.back();
        const double end_d = std::hypot(gx - end_pt[0], gy - end_pt[1]);
        // Must make meaningful forward progress toward goal.
        if (end_d > dist_goal - 0.15 && dist_goal > 0.60) continue;

        const double end_aim = std::abs(wrap_angle(std::atan2(gy - end_pt[1], gx - end_pt[0]) - end_pt[2]));
        double side_pen = 0.0;
        const int cand_side = (k1 > 0.08) ? 1 : ((k1 < -0.08) ? -1 : 0);
        if (preferred_side != 0 && cand_side != 0 && cand_side != preferred_side) {
          side_pen = cfg.side_hysteresis;
        }
        const double score =
            cfg.goal_weight * end_d
            + cfg.heading_weight * (end_d > 0.20 ? end_aim : 0.0)
            + cfg.smooth_weight * (std::abs(k1) + 0.6 * std::abs(k2) + 0.35 * std::abs(k2 - k1))
            + side_pen;
        if (score < best_score) {
          best_score = score;
          best.ok = true;
          best.points = cand_pts;
          best.k1 = k1;
          best.k2 = k2;
          best.length_m = static_cast<double>(cand_pts.size() - 1) * ds;
          best.dodge_side = cand_side;
        }
      }
    }
    return best;
  }

  // 50 Hz Two-Stage S-Curve command selector for NavigationController (4.5B + 4.5C + 4.6).
  // Supports slow full SceneSnapshot + instant fast-stream /cloud SceneSnapshot (<50 ms)
  // + time-predicted moving tracks + speed-yield modulation for sudden crossing obstacles.
  FourWsLatticeCmdResult select_command(const SceneSnapshot& scene,
                                        double x, double y, double yaw,
                                        double v_nom, double w_nom,
                                        double goal_x, double goal_y,
                                        double min_v, double wmax, double decel,
                                        const std::vector<DynamicObstacleTrack>* dynamic_tracks = nullptr,
                                        const SceneSnapshot* fast_scene = nullptr,
                                        LatticeDecisionTelemetry* telemetry = nullptr) {
    if (telemetry) {
      *telemetry = {};
      telemetry->committed_side_before = telemetry->committed_side_after = committed_side_;
      telemetry->goal_x = goal_x;
      telemetry->goal_y = goal_y;
      telemetry->nom_v = v_nom;
      telemetry->nom_w = w_nom;
    }
    FourWsLatticeCmdResult out{v_nom, w_nom, false, false, false, false, 0.0, 0.0, 0.0, 0.0};
    if (!scene.valid() || v_nom <= 1e-3 || wmax <= 1e-3) return out;

    const bool has_dyn = (dynamic_tracks != nullptr && !dynamic_tracks->empty());
    const auto* oncoming = has_dyn
        ? nearest_oncoming_dynamic_threat(x, y, yaw, *dynamic_tracks, std::max(v_nom, 0.25)) : nullptr;
    const double desired_lat_clear = oncoming
        ? scene.footprint_radius() + std::clamp(oncoming->radius, 0.25, 0.70) + 0.55 : 0.0;
    const double cur_lat = oncoming ? track_lateral_offset(x, y, *oncoming) : 0.0;
    const bool needs_sidestep = oncoming && std::abs(cur_lat) < desired_lat_clear;
    const double prediction_horizon_s = oncoming ? 6.0 : 3.0;
    const bool has_fast = (fast_scene != nullptr && fast_scene->valid());
    const double ds = cfg.step_m;
    // Extend rollout horizon to 2.6 m when live moving tracks exist so oncoming
    // pedestrians are proactively sidestepped 2.5..3.0 m in advance (matching 4WS wmax physics).
    const double dynamic_l1 = std::max(cfg.stage1_len_m, 1.30);
    const double l1 = needs_sidestep ? std::max(cfg.stage1_len_m, 0.84)
                                    : (has_dyn ? dynamic_l1 : cfg.stage1_len_m);
    const double horizon = has_dyn ? dynamic_l1 + std::max(cfg.stage2_len_m, 1.30)
                                   : cfg.stage1_len_m + cfg.stage2_len_m;
    const double l2 = horizon - l1;
    const double safe_decel = std::max(0.10, decel);

    auto pose_clear = [&](double px, double py, double pyaw, double t_s,
                          bool* hit_dyn = nullptr, bool* hit_fast = nullptr,
                          double* dyn_sep = nullptr) -> bool {
      if (!scene.clear(px, py, pyaw, 0.0)) return false;
      if (has_fast && !fast_scene->clear(px, py, pyaw, 0.0)) {
        if (hit_fast) *hit_fast = true;
        return false;
      }
      if (has_dyn) {
        double sep = 1e9;
        if (!dynamic_tracks_clear_at(scene, px, py, pyaw, t_s, *dynamic_tracks, &sep, prediction_horizon_s)) {
          if (hit_dyn) *hit_dyn = true;
          return false;
        }
        if (dyn_sep) *dyn_sep = std::min(*dyn_sep, sep);
      }
      return true;
    };

    auto rollout_single = [&](double vc, double wc, bool& hit_dyn, bool& hit_fast) -> double {
      double px = x, py = y, pyaw = yaw;
      const double dt_s = ds / std::max(0.05, vc);
      const int steps = std::max(1, static_cast<int>(std::ceil(horizon / ds)));
      double cleared = 0.0;
      hit_dyn = false;
      hit_fast = false;
      for (int i = 1; i <= steps; ++i) {
        pyaw += wc * dt_s;
        px += vc * std::cos(pyaw) * dt_s;
        py += vc * std::sin(pyaw) * dt_s;
        if (!pose_clear(px, py, pyaw, i * dt_s, &hit_dyn, &hit_fast)) break;
        cleared = i * ds;
      }
      return std::min(cleared, horizon);
    };

    bool nom_hit_dyn = false;
    bool nom_hit_fast = false;
    const double nom_clear = rollout_single(v_nom, w_nom, nom_hit_dyn, nom_hit_fast);
    if (telemetry) {
      telemetry->evaluated = true;
      telemetry->horizon_m = horizon;
      telemetry->nom_clear_m = nom_clear;
      telemetry->old_nominal_feasible = nom_clear >= horizon - 1e-3;
      telemetry->oncoming_active = oncoming != nullptr;
    }
    out.nominal_clear_m = nom_clear;
    out.selected_clear_m = nom_clear;

    // Fast path: full nominal horizon is clear of static, fast-stream & predicted dynamic obstacles!
    if (!needs_sidestep && nom_clear >= horizon - 1e-3) {
      if (!oncoming) {
        if (++clear_nominal_streak_ >= 20) committed_side_ = 0;
        if (has_dyn) {
          for (const auto& tr : *dynamic_tracks) {
            if (increases_track_lateral_separation(x, y, yaw, v_nom, w_nom, tr)) {
              out.certified_dynamic_escape = true;
              break;
            }
          }
        }
        if (telemetry) telemetry->committed_side_after = committed_side_;
        return out;
      }
      if (increases_track_lateral_separation(x, y, yaw, v_nom, w_nom, *oncoming)) {
        out.active = out.dynamic_triggered = out.certified_dynamic_escape = true;
        return out;
      }
    }
    clear_nominal_streak_ = 0;

    const double kappa_nom = std::clamp(w_nom / std::max(0.03, v_nom), -cfg.max_curvature, cfg.max_curvature);
    const double goal_weight = needs_sidestep ? 0.35 * cfg.goal_weight : cfg.goal_weight;
    static constexpr double kOffsets1[11] = {
        0.0, +0.28, -0.28, +0.62, -0.62, +1.05, -1.05, +1.40, -1.40, +1.75, -1.75,
    };
    static constexpr double kStage2[3] = {0.0, +0.60, -0.60};

    // Phase 4.6.2 + 4.6.4 Close-Proximity Monotonic Escape + Real-Time Latency Cap:
    // Use 0.08 m fine spacing when escaping a close obstacle, and 0.12 m spacing in normal
    // cruise so worst-case 50 Hz Lattice search stays < 1.0 ms even with require_observed=true!
    const bool start_slow_clear = scene.clear(x, y, yaw, 0.0);
    const bool start_fast_clear = !has_fast || fast_scene->clear(x, y, yaw, 0.0);
    const bool start_in_close = (!start_slow_clear || !start_fast_clear);
    const double eff_ds = start_in_close ? 0.08 : 0.12;
    const int n1_base = std::max(3, static_cast<int>(std::round(l1 / eff_ds)));
    const int n2_base = std::max(3, static_cast<int>(std::round(l2 / eff_ds)));
    const int n1 = start_in_close ? std::max(3, static_cast<int>(std::round(0.32 / eff_ds))) : n1_base;
    const int n2 = start_in_close ? std::max(4, (n1_base + n2_base) - n1) : n2_base;
    const int n_blend = std::max(1, static_cast<int>(std::round((start_in_close ? 0.16 : cfg.blend_len_m) / eff_ds)));
    const double start_slow_c0 = start_slow_clear ? 1.0 : scene.min_signed_clearance(x, y, yaw);
    const double start_fast_c0 = start_fast_clear ? 1.0 : fast_scene->min_signed_clearance(x, y, yaw);
    const bool can_close_escape =
        start_in_close && start_slow_c0 >= -0.045 && start_fast_c0 >= -0.045;

    // Phase 4.6 Speed-Yielding: when facing a crossing/oncoming dynamic obstacle,
    // sudden fast-stream obstacle, or close-proximity escape, evaluate BOTH full speed
    // v_nom AND a gentle yield speed so the robot peels away smoothly at low speed.
    std::array<double, 2> speed_tiers{v_nom, v_nom};
    int num_tiers = 1;
    if (start_in_close && v_nom > min_v + 0.02) {
      speed_tiers[0] = std::max(min_v, std::min(v_nom, 0.14));
      speed_tiers[1] = v_nom;
      num_tiers = 2;
    } else if (!needs_sidestep && (nom_hit_dyn || nom_hit_fast) && v_nom > min_v + 0.04) {
      speed_tiers[1] = std::max(min_v, 0.52 * v_nom);
      num_tiers = 2;
    }

    double side_clearance_bias = 0.0;
    if (needs_sidestep && committed_side_ == 0) {
      const double speed = std::hypot(oncoming->vx, oncoming->vy);
      const double nx = -oncoming->vy / speed;
      const double ny = oncoming->vx / speed;
      const double offset = std::min(desired_lat_clear, 1.0);
      const double positive_clear = scene.min_signed_clearance(x + offset * nx, y + offset * ny, yaw, 2.0);
      const double negative_clear = scene.min_signed_clearance(x - offset * nx, y - offset * ny, yaw, 2.0);
      // Only bias by corridor wall width when at least one side is actually tight;
      // otherwise prefer moving away from the oncoming obstacle's centerline instead
      // of crossing across its bow.
      if (std::min(positive_clear, negative_clear) < 1.2) {
        side_clearance_bias = std::clamp(positive_clear - negative_clear, -1.0, 1.0);
      }
      // Use heading-independent perpendicular offset cur_lat from the oncoming
      // track's velocity line so a small robot yaw tilt at 4..5 m range never
      // flips the dodge direction across the oncoming vehicle's bow.
      if (std::abs(cur_lat) >= 0.04) {
        const double away_side = (cur_lat > 0.0) ? 1.0 : -1.0;
        const double away_clear = (away_side > 0.0) ? positive_clear : negative_clear;
        if (away_clear >= 0.85) {
          side_clearance_bias += 2.2 * away_side;
        }
      }
    }

    const auto clearance_at = [&](double px, double py, double pyaw) {
      if (oncoming) return cfg.soft_clear_target_m;
      const double c = scene.min_signed_clearance(px, py, pyaw, cfg.soft_clear_target_m);
      return has_fast ? std::min(c, fast_scene->min_signed_clearance(
          px, py, pyaw, cfg.soft_clear_target_m)) : c;
    };
    const auto soft_clear_penalty = [&](double min_clear) {
      return !oncoming
          ? cfg.soft_clear_weight * std::max(0.0, cfg.soft_clear_target_m - std::max(0.0, min_clear))
          : 0.0;
    };

    const auto oncoming_score = [&](double mx, double my, double ex, double ey,
                                    double first_heading, double vc) {
      if (!oncoming) return 0.0;
      const double mid_lat = track_lateral_offset(mx, my, *oncoming);
      const double end_lat = track_lateral_offset(ex, ey, *oncoming);
      const double lateral_travel = mid_lat - cur_lat;
      // Do NOT let std::copysign(1.0, +0.0) treat a straight head-on arc (lateral_travel ~ 0)
      // as escaping onto the positive side!
      const double side = std::abs(lateral_travel) >= 0.04 ? (lateral_travel > 0.0 ? 1.0 : -1.0) : 0.0;
      // Score movement in the chosen direction even if the measured track line shifts,
      // and penalize stalling head-on (lateral_travel ~ 0) once a sidestep side is committed.
      const double side_penalty =
          needs_sidestep && committed_side_ != 0 && committed_side_ * lateral_travel <= 0.03 ? 5.5 : 0.0;
      // Reward pointing into the escape early enough for the steering-rate
      // limiter to take effect before the two footprints draw close.
      const double lat_heading =
          (oncoming->vx * std::sin(first_heading) - oncoming->vy * std::cos(first_heading)) /
          std::hypot(oncoming->vx, oncoming->vy);
      const double escape_heading =
          (needs_sidestep ? (side != 0.0 ? side : static_cast<double>(committed_side_))
                          : std::copysign(1.0, mid_lat)) *
          lat_heading;
      const double steady_v = std::max(vc, std::min(0.35, wmax / std::max(0.50, std::abs(first_heading - yaw) / 0.48)));
      const double lat_escape_vel = std::max(0.0, escape_heading) * steady_v;
      return side_penalty - 4.5 * std::min(desired_lat_clear, std::abs(end_lat))
             - 2.0 * std::min(desired_lat_clear, std::abs(mid_lat))
             - 14.0 * lat_escape_vel - side_clearance_bias * side + 8.0 * (v_nom - vc);
    };

    double best_score = 1e18;
    double best_v = v_nom, best_w = w_nom, best_clear = nom_clear;
    double best_static_fast_clear = nom_clear;
    double best_k1 = kappa_nom, best_k2 = kappa_nom, best_dk = 0.0;
    bool found = false;
    int best_side = 0;

    // Fallback escape candidate when an oncoming obstacle is already close enough
    // that predicted dynamic clearance dips below min_safe_m: never hand control
    // back to straight Pure-Pursuit (which steers back into the lane) while static
    // & fast-cloud space ahead is still open!
    double fb_score = 1e18;
    double fb_v = v_nom, fb_w = w_nom, fb_clear = 0.0;
    double fb_k1 = kappa_nom;
    int fb_side = 0;
    bool fb_found = false;

    // Three-phase oncoming sidestep curvature limit:
    // - Phase 1 (< 33 deg sideways): allow full curvature (cfg.max_curvature) so w
    //   ramps to wmax immediately even at low starting speed (0.12..0.20 m/s).
    // - Phase 2 (33..70 deg sideways): cap |k1| <= 0.95 m^-1 so FourWsSmoothFilter
    //   lets v accelerate to 0.36..0.40 m/s while achieving full lateral clearance.
    // - Phase 3 (>= 70 deg sideways): cap |k1| <= 0.28 m^-1 so the robot does not
    //   over-rotate past 80 deg (preventing rear-corner swing-back).
    double k1_limit = cfg.max_curvature;
    if (needs_sidestep && !start_in_close) {
      const double spd = std::hypot(oncoming->vx, oncoming->vy);
      const double cur_lat_sin =
          std::abs(oncoming->vx * std::sin(yaw) - oncoming->vy * std::cos(yaw)) /
          std::max(1e-6, spd);
      if (cur_lat_sin >= 0.94) {
        k1_limit = std::min(cfg.max_curvature, 0.28);
      } else if (cur_lat_sin >= 0.55) {
        k1_limit = std::min(cfg.max_curvature, 0.95);
      }
    }

    for (int tier = 0; tier < num_tiers; ++tier) {
      if (tier > 0 && needs_sidestep && !start_in_close &&
          found && best_clear >= std::min(horizon, 0.85) &&
          increases_track_lateral_separation(x, y, yaw, best_v, best_w, *oncoming)) break;
      const double tier_v = speed_tiers[tier];
      // When the nominal arc is obstructed (or sidestepping an oncoming threat),
      // center the curvature fan at 0.0 so a large stale pure-pursuit kappa_nom
      // pulling back into an obstacle can never blind the opposite steering half.
      const double k1_base = (needs_sidestep || nom_clear < horizon - 1e-3) ? 0.0 : kappa_nom;
      for (double dk1 : kOffsets1) {
        const double k1 = std::clamp(k1_base + dk1, -k1_limit, k1_limit);
        double vc = tier_v;
        if (!oncoming && std::abs(vc * k1) > wmax) {
          vc = std::max(min_v, wmax / std::max(1e-6, std::abs(k1)));
        }
        vc = std::min(vc, tier_v);
        const double wc = std::clamp(vc * k1, -wmax, wmax);
        const double eff_k1 = wc / std::max(0.03, vc);
        // During an oncoming sidestep, the robot accelerates at safe_decel up to
        // cruise speed (limited by wmax / |eff_k1|) rather than crawling at vc
        // forever; use real kinematic time-stepping so low starting speed never
        // falsely disqualifies every escape arc.
        const double v_ramp_cap = needs_sidestep
            ? std::max(vc, std::min(0.40, wmax / std::max(0.25, std::abs(eff_k1))))
            : vc;
        auto advance_step_time = [&](double& t_acc, double& v_sim) {
          if (needs_sidestep && v_sim < v_ramp_cap) {
            const double v_next = std::min(v_ramp_cap, std::sqrt(v_sim * v_sim + 2.0 * safe_decel * eff_ds));
            t_acc += eff_ds / std::max(0.05, 0.5 * (v_sim + v_next));
            v_sim = v_next;
          } else {
            t_acc += eff_ds / std::max(0.05, v_sim);
          }
        };

        // Roll out Stage 1 (0..l1) with time-indexed dynamic obstacle prediction
        // + directional monotonic close-escape verification when start_in_close.
        double px = x, py = y, pyaw = yaw;
        double s1_clear = 0.0;
        double s1_static_fast_clear = 0.0;
        double s1_min_dyn_sep = 1e9;
        bool s1_full = true;
        std::array<double, 3> mid{x, y, yaw}, last_clear = mid;
        double t_acc = 0.0;
        double v_sim = vc;
        bool escaping_slow = !start_slow_clear;
        bool escaping_fast = !start_fast_clear;
        double prev_slow_c = start_slow_c0;
        double prev_fast_c = start_fast_c0;
        if (start_in_close && !can_close_escape) continue;

        for (int i = 1; i <= n1; ++i) {
          last_clear = {px, py, pyaw};
          if (i == n1 / 2 + 1) mid = last_clear;
          const double dth = eff_k1 * eff_ds;
          px += eff_ds * std::cos(pyaw + 0.5 * dth);
          py += eff_ds * std::sin(pyaw + 0.5 * dth);
          pyaw = wrap_angle(pyaw + dth);
          advance_step_time(t_acc, v_sim);
          const double t_step = t_acc;
          if (escaping_slow || escaping_fast) {
            if (i * eff_ds > 0.32) { s1_full = false; s1_clear = 0.0; break; }
            const bool cur_slow_ok = scene.clear(px, py, pyaw, 0.0);
            if (!cur_slow_ok) {
              if (!escaping_slow) { s1_full = false; break; }
              const double cc = scene.min_signed_clearance(px, py, pyaw);
              if (cc < prev_slow_c + 0.003 || cc < -0.045) { s1_full = false; s1_clear = 0.0; break; }
              prev_slow_c = cc;
            } else {
              escaping_slow = false;
            }
            const bool cur_fast_ok = !has_fast || fast_scene->clear(px, py, pyaw, 0.0);
            if (!cur_fast_ok) {
              if (!escaping_fast) { s1_full = false; break; }
              const double fc = fast_scene->min_signed_clearance(px, py, pyaw);
              if (fc < prev_fast_c + 0.003 || fc < -0.045) { s1_full = false; s1_clear = 0.0; break; }
              prev_fast_c = fc;
            } else {
              escaping_fast = false;
            }
            if (has_dyn) {
              double sep = 1e9;
              if (!dynamic_tracks_clear_at(scene, px, py, pyaw, t_step, *dynamic_tracks, &sep, prediction_horizon_s)) {
                s1_full = false;
                break;
              }
              s1_min_dyn_sep = std::min(s1_min_dyn_sep, sep);
            }
            s1_clear = i * eff_ds;
            s1_static_fast_clear = i * eff_ds;
            continue;
          }
          if (!scene.clear(px, py, pyaw, 0.0) || (has_fast && !fast_scene->clear(px, py, pyaw, 0.0))) {
            s1_full = false;
            break;
          }
          s1_static_fast_clear = i * eff_ds;
          if (has_dyn) {
            double sep = 1e9;
            if (!dynamic_tracks_clear_at(scene, px, py, pyaw, t_step, *dynamic_tracks, &sep, prediction_horizon_s)) {
              s1_full = false;
              // Continue verifying static+fast clearance for oncoming fallback scoring only.
              if (needs_sidestep && !start_in_close && tier == 0) {
                double fx = px, fy = py, fyaw = pyaw;
                for (int j = i + 1; j <= n1; ++j) {
                  fx += eff_ds * std::cos(fyaw + 0.5 * dth);
                  fy += eff_ds * std::sin(fyaw + 0.5 * dth);
                  fyaw = wrap_angle(fyaw + dth);
                  if (!scene.clear(fx, fy, fyaw, 0.0) || (has_fast && !fast_scene->clear(fx, fy, fyaw, 0.0))) {
                    break;
                  }
                  s1_static_fast_clear = j * eff_ds;
                }
              }
              break;
            }
            s1_min_dyn_sep = std::min(s1_min_dyn_sep, sep);
          }
          s1_clear = i * eff_ds;
        }
        // Count rejected prefixes once and full prefixes per attempted continuation.
        if (telemetry && (!s1_full || escaping_slow || escaping_fast)) ++telemetry->evaluated_candidates;
        if (escaping_slow || escaping_fast) continue;

        const double stop_dist = (vc * vc) / (2.0 * safe_decel);
        const double min_safe_m = (nom_hit_dyn || nom_hit_fast) ? std::max(0.35, stop_dist + 0.12)
                                                                : std::max(0.55, stop_dist + 0.22);
        if (!s1_full) {
          if (needs_sidestep && !start_in_close && tier == 0 && s1_static_fast_clear >= 0.48 &&
              increases_track_lateral_separation(x, y, yaw, vc, wc, *oncoming)) {
            const double ex = x + 0.60 * std::cos(yaw + 0.30 * eff_k1);
            const double ey = y + 0.60 * std::sin(yaw + 0.30 * eff_k1);
            const double cand_fb_score =
                -2.5 * s1_clear - 1.5 * s1_static_fast_clear
                + oncoming_score(ex, ey, ex, ey, yaw + eff_k1 * 0.48, vc);
            if (cand_fb_score < fb_score) {
              fb_score = cand_fb_score;
              fb_v = vc;
              fb_w = wc;
              fb_clear = s1_static_fast_clear;
              fb_k1 = eff_k1;
              fb_side = track_lateral_offset(ex, ey, *oncoming) > cur_lat ? 1 : -1;
              fb_found = true;
              if (telemetry && !found) {
                telemetry->selected = {true, fb_side, vc, wc, eff_k1, eff_k1, fb_clear, 0.,
                    std::hypot(ex - goal_x, ey - goal_y), ex, ey, yaw + eff_k1 * 0.48,
                    cand_fb_score, 0., false};
              }
            }
          }
          if (s1_clear < min_safe_m) continue;
          if (!needs_sidestep && !nom_hit_dyn && s1_clear <= nom_clear + 0.15) continue;
          if (!needs_sidestep && nom_hit_dyn && s1_clear + 1e-3 < nom_clear) continue;
          // A failed step leaves px at the rejected pose. Score only the clear prefix.
          const double min_clear = std::min(clearance_at(mid[0], mid[1], mid[2]),
              clearance_at(last_clear[0], last_clear[1], last_clear[2]));
          const double dist_goal = std::hypot(px - goal_x, py - goal_y);
          const double eff_dk = eff_k1 - kappa_nom;
          double side_pen = 0.0;
          if (!oncoming && committed_side_ != 0 && std::abs(eff_dk) > 0.08) {
            if (((eff_dk > 0.0) ? 1 : -1) != committed_side_) side_pen = cfg.side_hysteresis;
          }
          double ray_lat_sep = 0.0;
          if (nom_hit_dyn && !oncoming) {
            double min_ray = 1e9;
            for (const auto& tr : *dynamic_tracks) {
              const double spd = std::hypot(tr.vx, tr.vy);
              if (spd < 1e-3) continue;
              const double ux = tr.vx / spd, uy = tr.vy / spd;
              const double rx = px - tr.x, ry = py - tr.y;
              const double lat = std::abs(rx * (-uy) + ry * ux);
              min_ray = std::min(min_ray, lat);
            }
            if (min_ray < 1e8) ray_lat_sep = min_ray;
          }
          const double dyn_pen =
              has_dyn ? (0.65 * std::max(0.0, 0.45 - s1_min_dyn_sep) - 2.20 * std::min(1.0, ray_lat_sep)) : 0.0;
          const double score =
              goal_weight * dist_goal
              - cfg.clear_bonus * (s1_clear / horizon)
              + cfg.smooth_weight * std::abs(eff_dk)
              + side_pen + dyn_pen + soft_clear_penalty(min_clear)
              + oncoming_score(px, py, px, py, yaw + eff_k1 * std::min(0.48, s1_clear), vc)
              + (oncoming ? 5.0 : 0.0)
              + cfg.speed_weight * std::max(0.0, v_nom - vc);
          if (telemetry) {
            const int side = oncoming ? (track_lateral_offset(px, py, *oncoming) > cur_lat ? 1 : -1)
                                      : (eff_dk > .08 ? 1 : (eff_dk < -.08 ? -1 : 0));
            telemetry->record({true, side, vc, wc, eff_k1, eff_k1, s1_clear, min_clear, dist_goal,
                last_clear[0], last_clear[1], last_clear[2], score, side_pen, false},
                score < best_score);
          }
          if (score < best_score) {
            best_score = score; best_v = vc; best_w = wc;
            best_clear = s1_clear; best_static_fast_clear = s1_static_fast_clear;
            best_k1 = eff_k1; best_k2 = eff_k1; best_dk = eff_dk;
            if (oncoming) best_side = track_lateral_offset(px, py, *oncoming) > cur_lat ? 1 : -1;
            found = true;
          }
          continue;
        }

        // Stage 1 is 100% clear -> expand Stage 2 S-curves (analytical homing + 5 offsets).
        const double mx = px, my = py, myaw = pyaw;
        const double chord_len = std::hypot(goal_x - x, goal_y - y);
        const double s1_cross_track =
            (chord_len > 0.20)
                ? std::abs((mx - x) * (-(goal_y - y) / chord_len) + (my - y) * ((goal_x - x) / chord_len))
                : 0.0;
        // Reuse both Stage-1 samples across all return curvatures.
        const double s1_min_clear = std::min(clearance_at(mid[0], mid[1], mid[2]),
                                             clearance_at(mx, my, myaw));
        const double rem_d = std::hypot(goal_x - mx, goal_y - my);
        const double aim_err = wrap_angle(std::atan2(goal_y - my, goal_x - mx) - myaw);
        const double k2_aim = std::clamp(
            2.0 * std::sin(aim_err) / std::max(0.35, rem_d),
            -cfg.max_curvature, cfg.max_curvature);

        std::array<double, 5> k2_cands{k2_aim, kStage2[0], kStage2[1], kStage2[2], eff_k1};
        for (double k2_raw : k2_cands) {
          const double k2 = std::clamp(k2_raw, -cfg.max_curvature, cfg.max_curvature);
          if (std::abs(k2 - eff_k1) > cfg.max_delta_kappa) continue;
          if (telemetry) ++telemetry->evaluated_candidates;
          double qx = mx, qy = my, qyaw = myaw;
          double total_clear = s1_clear;
          double min_dyn_sep = s1_min_dyn_sep;
          double end_x = mx, end_y = my, end_yaw = myaw;
          double t_s2 = t_acc;
          double v_s2 = v_sim;
          for (int i = 1; i <= n2; ++i) {
            const double alpha = std::min(1.0, static_cast<double>(i) / static_cast<double>(n_blend));
            const double k_cur = (1.0 - alpha) * eff_k1 + alpha * k2;
            const double dth = k_cur * eff_ds;
            qx += eff_ds * std::cos(qyaw + 0.5 * dth);
            qy += eff_ds * std::sin(qyaw + 0.5 * dth);
            qyaw = wrap_angle(qyaw + dth);
            advance_step_time(t_s2, v_s2);
            if (!pose_clear(qx, qy, qyaw, t_s2, nullptr, nullptr, &min_dyn_sep)) break;
            total_clear = s1_clear + i * eff_ds;
            end_x = qx;
            end_y = qy;
            end_yaw = qyaw;
          }
          if (total_clear < min_safe_m) continue;
          if (!needs_sidestep && total_clear <= nom_clear + 0.15 && total_clear < horizon - 1e-3) continue;

          const double min_clear = std::min(s1_min_clear, clearance_at(end_x, end_y, end_yaw));
          const double dist_goal = std::hypot(qx - goal_x, qy - goal_y);
          const double end_aim = std::abs(wrap_angle(std::atan2(goal_y - qy, goal_x - qx) - qyaw));
          const double eff_dk = eff_k1 - kappa_nom;
          double side_pen = 0.0;
          if (!oncoming && committed_side_ != 0 && std::abs(eff_dk) > 0.08) {
            if (((eff_dk > 0.0) ? 1 : -1) != committed_side_) side_pen = cfg.side_hysteresis;
          }
          const double dyn_pen = has_dyn ? 0.65 * std::max(0.0, 0.45 - min_dyn_sep) : 0.0;
          const double score =
              goal_weight * dist_goal
              + cfg.heading_weight * (dist_goal > 0.25 ? end_aim : 0.0)
              - cfg.clear_bonus * (total_clear / horizon)
              + cfg.smooth_weight * (std::abs(eff_dk) + 0.30 * std::abs(k2 - eff_k1))
              + cfg.cross_track_weight * s1_cross_track
              + side_pen + dyn_pen + soft_clear_penalty(min_clear)
              + oncoming_score(mx, my, end_x, end_y, yaw + eff_k1 * std::min(0.48, s1_clear), vc)
              + (oncoming && total_clear < std::min(horizon, 1.20) ? 5.0 : 0.0)
              + cfg.speed_weight * std::max(0.0, v_nom - vc);
          if (telemetry) {
            const int side = oncoming ? (track_lateral_offset(mx, my, *oncoming) > cur_lat ? 1 : -1)
                                      : (eff_dk > .08 ? 1 : (eff_dk < -.08 ? -1 : 0));
            telemetry->record({true, side, vc, wc, eff_k1, k2, total_clear, min_clear, dist_goal,
                end_x, end_y, end_yaw, score, side_pen, true},
                score < best_score);
          }
          if (score < best_score) {
            best_score = score; best_v = vc; best_w = wc;
            best_clear = total_clear; best_static_fast_clear = total_clear;
            best_k1 = eff_k1; best_k2 = k2; best_dk = eff_dk;
            if (oncoming) best_side = track_lateral_offset(mx, my, *oncoming) > cur_lat ? 1 : -1;
            found = true;
          }
        }
      }
    }

    if (!found && fb_found) {
      found = true;
      best_v = fb_v;
      best_w = fb_w;
      best_clear = fb_clear;
      best_static_fast_clear = fb_clear;
      best_k1 = fb_k1;
      best_k2 = fb_k1;
      best_dk = fb_k1 - kappa_nom;
      best_side = fb_side;
    }

    if (found && (needs_sidestep || std::abs(best_w - w_nom) > 1e-3 ||
                  std::abs(best_v - v_nom) > 1e-3)) {
      if (oncoming) {
        if (committed_side_ == 0 && best_side != 0 &&
            (std::abs(best_k1) >= 0.45 || std::abs(cur_lat) >= 0.25)) {
          committed_side_ = best_side;
        }
      } else if (std::abs(best_dk) > 0.08) {
        committed_side_ = (best_dk > 0.0) ? 1 : -1;
      }
      out.v = best_v;
      out.w = best_w;
      out.active = true;
      out.dynamic_triggered = nom_hit_dyn || oncoming;
      const bool escape_static_clear =
          needs_sidestep && !start_in_close &&
          best_static_fast_clear >= std::min(horizon, 0.72) &&
          increases_track_lateral_separation(x, y, yaw, best_v, best_w, *oncoming);
      out.certified_dynamic_escape =
          out.dynamic_triggered &&
          (best_clear >= std::min(horizon, 0.72) || escape_static_clear);
      out.fast_triggered = nom_hit_fast;
      out.speed_yielded = (best_v < v_nom - 0.02);
      out.selected_clear_m = best_clear;
      out.k1 = best_k1;
      out.k2 = best_k2;
    }
    if (telemetry) {
      telemetry->committed_side_after = committed_side_;
      telemetry->committed_side_feasible = telemetry->best_committed.valid;
    }
    return out;
  }

 private:
  int committed_side_ = 0;
  int clear_nominal_streak_ = 0;
};

}  // namespace navigation
