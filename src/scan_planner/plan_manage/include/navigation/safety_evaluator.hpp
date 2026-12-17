#pragma once

#include "navigation/scene_snapshot.hpp"

namespace navigation {

// ---------------------------------------------------------------------------
// 2. Schmitt Trigger State Policy: PivotHysteresisPolicy
//    Prevents ALIGN/ROTATING <-> MOVING chattering across the enter threshold:
//    once pivoting begins, it stays locked until |yaw_error| <= exit_tol.
// ---------------------------------------------------------------------------
struct PivotHysteresisPolicy {
  double enter_yaw_rad = 1.15;          // ~66 deg: 4WS turns <66 deg smoothly in Ackermann arc
  double start_align_progress_m = 0.20;

  double oncoming_keep_pivot_rad() const { return std::min(enter_yaw_rad * 0.90, 1.05); }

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
                    double spin_v_threshold,
                    bool oncoming_threat = false) const {
    if (!can_pivot) return false;
    if (goal_yaw_align || approach_pivot) return true;
    if (at_goal || near_goal) return false;

    const double abs_err = std::abs(yaw_error);
    if (oncoming_threat && !(currently_pivoting && abs_err > oncoming_keep_pivot_rad())) return false;
    // Schmitt trigger latch: once in ALIGN/ROTATING, finish turning down to align_tol!
    if (currently_pivoting && abs_err > align_tol) {
      return true;
    }
    // Only force a start-of-path in-place X-pivot when initial heading error exceeds ~35 deg (0.62 rad);
    // smaller angles (< 35 deg) are driven smoothly via 4WS Ackermann without stopping to pivot.
    const bool start_align =
        !start_aligned && progress_s < start_align_progress_m && abs_err > std::max(align_tol, 0.62);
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
    // Preserve the exact physical path curvature kappa = cmd_w / cmd_v when check_v > cmd_v!
    // Otherwise inflating check_v to 0.25 m/s while keeping low-speed cmd_w flattens the
    // simulated turn radius by 2..3x and falsely rejects valid low-speed 4WS escape arcs.
    const double check_w = (cmd_v > 0.01) ? (cmd_w * (check_v / cmd_v)) : cmd_w;
    const double safe_decel = std::max(0.05, decel);
    const double horizon = std::min(cfg.max_horizon_s, cfg.reaction_s + check_v / safe_decel);

    double px = x, py = y, a = yaw;
    double arc_end_s = progress_s;
    double curve_dx = 0.0, curve_dy = 0.0;
    bool curve_attached = false;

    // Phase 4.6.2 + 4.6.3 + 4.6.12 Directional Monotonic Escape & Soft Side-Margin Pass-Through:
    // 1) Front/corner close intrusion (c0 >= -0.045): allow ONLY escape arcs whose signed
    //    clearance strictly increases on every step (dh/ds >= 0.035) and exits margin <= 0.34 m.
    // 2) Soft side-margin pass-through (outside physical hull c0 >= 0.0):
    //    - Rear-half side (hit_bx <= -0.05), OR
    //    - Front-side lateral graze (|hit_by| >= 0.25, -0.05 < hit_bx <= 0.48, low speed <= 0.18 m/s):
    //    allow smooth non-encroaching pass-through (cur_c >= prev_c - 0.0005 && cur_c >= 0.0)
    //    without hard-braking when a pedestrian hovers beside the chassis!
    ClearanceFailure initial_fail;
    bool in_close_escape = false;
    bool side_margin_passthrough = false;
    double side_max_esc_m = 0.48;
    double prev_escape_c = 0.0;
    double start_c0_val = 0.0;
    if (!scene.clear(x, y, yaw, cfg.clearance_extra_m, &initial_fail)) {
      const std::string cause_str = (initial_fail.cause != nullptr) ? initial_fail.cause : "";
      const double c0 = scene.min_signed_clearance(x, y, yaw);
      if ((cause_str == "obstacle_point_in_margin" || cause_str == "obstacle_point") && c0 >= -0.045) {
        in_close_escape = true;
        prev_escape_c = c0;
        start_c0_val = c0;
        if (cause_str == "obstacle_point_in_margin" && c0 >= 0.0) {
          const double hdx = initial_fail.hit[0] - x;
          const double hdy = initial_fail.hit[1] - y;
          const double hit_bx = std::cos(yaw) * hdx + std::sin(yaw) * hdy;
          const double hit_by = -std::sin(yaw) * hdx + std::cos(yaw) * hdy;
          const bool steering_away = (check_w * hit_by < -0.005);
          // Phase 4.6.21: Match real 0.58 m half-length (0.62 m) and 0.22 m/s side pass-through
          // while preserving strict bx=0 straight-brush rejection (test_shared_margin_applied_once).
          const bool front_side_graze =
              (hit_bx > -0.05 && hit_bx <= 0.62 && std::abs(hit_by) >= 0.25 &&
               check_v <= 0.22 && steering_away);
          if (hit_bx <= -0.05 || front_side_graze) {
            side_margin_passthrough = true;
            side_max_esc_m = front_side_graze ? 0.72 : 0.52;
          }
        }
      } else {
        if (out_failure) *out_failure = initial_fail;
        return false;
      }
    }
    const bool start_was_close = in_close_escape;

    double escaped_travel_m = 0.0;
    const double req_step_dc = std::max(1e-4, 0.035 * check_v * cfg.step_s);
    for (double t = 0.0; t <= horizon + 1e-9; t += cfg.step_s) {
      if (t > 1e-9) {
        if (!scene.clear(px, py, a, cfg.clearance_extra_m, out_failure)) {
          const double max_esc_m = side_margin_passthrough ? side_max_esc_m : 0.34;
          if (in_close_escape && escaped_travel_m <= max_esc_m) {
            const double cur_c = scene.min_signed_clearance(px, py, a);
            const bool step_ok = side_margin_passthrough
                                     ? (cur_c >= start_c0_val - 0.001 && cur_c >= 0.0)
                                     : (cur_c >= prev_escape_c + req_step_dc && cur_c >= -0.045);
            if (step_ok) {
              prev_escape_c = std::max(prev_escape_c, cur_c);
            } else {
              if (out_failure) *out_failure = initial_fail;
              return false;
            }
          } else {
            if (in_close_escape && out_failure) *out_failure = initial_fail;
            return false;
          }
        } else {
          in_close_escape = false;
        }
      }
      // Hold the escape curvature over a full 0.30 m spatial peel-out (not 0.30 s,
      // which at v = 0.12 m/s is only 3.6 cm!) before decaying yaw rate.
      const double eff_arc_win = start_was_close
                                     ? (0.30 / std::max(0.05, check_v))
                                     : cfg.arc_window_s;
      const double eff_decay_tau = start_was_close ? (0.14 / std::max(0.05, check_v)) : cfg.arc_decay_tau_s;
      if (t < eff_arc_win || curve == nullptr) {
        const double w_t = (t <= eff_arc_win)
                               ? check_w
                               : check_w * std::exp(-(t - eff_arc_win) / eff_decay_tau);
        a += w_t * cfg.step_s;
        px += check_v * std::cos(a) * cfg.step_s;
        py += check_v * std::sin(a) * cfg.step_s;
        escaped_travel_m += check_v * cfg.step_s;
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
        const double nx = sample.x + curve_dx * blend;
        const double ny = sample.y + curve_dy * blend;
        escaped_travel_m += std::hypot(nx - px, ny - py);
        px = nx;
        py = ny;
        a = sample.yaw;
        if (target_s >= curve->length - 1e-4) break;
      }
    }
    const bool end_ok =
        !in_close_escape ||
        (side_margin_passthrough && escaped_travel_m < side_max_esc_m - 0.03) ||
        (!side_margin_passthrough && escaped_travel_m < 0.24 && prev_escape_c >= start_c0_val + 0.015);
    if (!end_ok) {
      if (out_failure) *out_failure = initial_fail;
      return false;
    }
    return true;
  }
};

}  // namespace navigation
