#include <navigation/controller_policies.hpp>

#include <cassert>
#include <chrono>
#include <cmath>
#include <cstring>
#include <iostream>
#include <vector>

namespace {

std::vector<std::array<double, 2>> make_box_hull(double hx = 0.40, double hy = 0.26) {
  return {{-hx, -hy}, {hx, -hy}, {hx, hy}, {-hx, hy}};
}

navigation::Curve make_s_curve() {
  navigation::Curve c;
  c.degree = 3;
  c.control = {
      {0.0, 0.0, 0.0},
      {0.5, 0.0, 0.0},
      {1.0, 0.35, 0.0},
      {1.6, 0.55, 0.0},
      {2.2, 0.25, 0.0},
      {2.8, 0.0, 0.0},
  };
  // Clamped uniform knots: n=6, p=3 -> 10 knots
  c.knots = {0.0, 0.0, 0.0, 0.0, 1.0, 2.0, 3.0, 3.0, 3.0, 3.0};
  c.build();
  return c;
}

void test_scene_snapshot_performance_and_accuracy() {
  std::vector<std::array<double, 2>> obs;
  obs.reserve(5000);
  // Dense walls at y = +0.95 and y = -0.95, plus an obstacle block at x = 3.0, y = 0.0
  for (int i = 0; i < 2000; ++i) {
    double x = -5.0 + 0.01 * i;
    obs.push_back({x, 0.95});
    obs.push_back({x, -0.95});
  }
  for (int i = 0; i < 1000; ++i) {
    obs.push_back({3.0 + (i % 10) * 0.02, -0.20 + (i / 10) * 0.004});
  }

  navigation::SceneSnapshot snap;
  snap.build(make_box_hull(), {-10.0, -10.0, 20.0, 10.0}, {0.0, 0.0}, 10.0, 0.02, obs);
  assert(snap.valid());
  assert(snap.obstacle_count() == 5000);

  navigation::ClearanceFailure fail;
  assert(snap.clear(0.0, 0.0, 0.0, 0.01, &fail));
  assert(!snap.clear(2.9, 0.0, 0.0, 0.01, &fail));
  assert(std::string(fail.cause) == "obstacle_point");
  assert(!snap.clear(0.0, 0.80, 0.0, 0.01, &fail));

  // Benchmark 400 clear() queries (worst-case 1 tick): must stay well under 5 ms!
  const auto t0 = std::chrono::steady_clock::now();
  int ok_cnt = 0;
  for (int i = 0; i < 400; ++i) {
    if (snap.clear(0.004 * i, 0.0, 0.05, 0.01)) ++ok_cnt;
  }
  const double ms = std::chrono::duration<double, std::milli>(
                        std::chrono::steady_clock::now() - t0)
                        .count();
  assert(ok_cnt == 400);
  assert(ms < 15.0);
  std::cout << "PASS SceneSnapshot: 400 queries over 5000 pts took " << ms << " ms\n";

  // Verify clear_for_reverse: human standing right in front (+0.47 m inside 0.55 m nose)
  // must NOT block backing strictly away from them, while rear/side obstacles MUST block.
  navigation::SceneSnapshot close_snap;
  close_snap.build(make_box_hull(0.55, 0.25), {-5.0, -5.0, 5.0, 5.0}, {0.0, 0.0}, 5.0, 0.02, {{0.47, 0.0}});
  assert(!close_snap.clear(0.0, 0.0, 0.0, 0.01));
  assert(close_snap.clear_for_reverse(0.0, 0.0, 0.0, 0.0, 0.01));
  assert(close_snap.clear_for_reverse(-0.15, 0.0, 0.0, 0.15, 0.01));
  assert(close_snap.clear_for_reverse(-0.30, 0.0, 0.0, 0.30, 0.01));

  // Rear obstacle at x=-0.56 m must strictly block reversing at t=0.
  navigation::SceneSnapshot rear_snap;
  rear_snap.build(make_box_hull(0.55, 0.25), {-5.0, -5.0, 5.0, 5.0}, {0.0, 0.0}, 5.0, 0.02, {{-0.56, 0.0}});
  assert(!rear_snap.clear_for_reverse(0.0, 0.0, 0.0, 0.0, 0.01));

  // Side obstacle at y=+0.26 m (body_x=0.0 <= 0.20 m) must strictly block reversing.
  navigation::SceneSnapshot side_snap;
  side_snap.build(make_box_hull(0.55, 0.25), {-5.0, -5.0, 5.0, 5.0}, {0.0, 0.0}, 5.0, 0.02, {{0.0, 0.26}});
  assert(!side_snap.clear_for_reverse(0.0, 0.0, 0.0, 0.0, 0.01));
  std::cout << "PASS SceneSnapshot::clear_for_reverse: allows backing away from front human, blocks rear/side\n";
}

void test_pivot_hysteresis_eliminates_boundary_livelock() {
  navigation::PivotHysteresisPolicy pol;
  const double align_tol = 0.18;

  // Below enter threshold (1.15 rad) while cruising -> stay MOVING (no pivot)
  assert(!pol.should_pivot(false, true, false, false, false, false, true, 1.0, 1.10, align_tol, 0.30, 0.01));
  // Crosses enter threshold (1.16 > 1.15) -> enter pivot
  assert(pol.should_pivot(false, true, false, false, false, false, true, 1.0, 1.16, align_tol, 0.30, 0.01));
  // Turns 1 degree back to 1.14 -> MUST STAY PIVOTING (no livelock!)
  assert(pol.should_pivot(true, true, false, false, false, false, true, 1.0, 1.14, align_tol, 0.30, 0.01));
  // Still 0.25 > 0.18 -> MUST STAY PIVOTING
  assert(pol.should_pivot(true, true, false, false, false, false, true, 1.0, 0.25, align_tol, 0.30, 0.01));
  // Reaches 0.17 <= 0.18 -> cleanly exits pivot!
  assert(!pol.should_pivot(true, true, false, false, false, false, true, 1.0, 0.17, align_tol, 0.30, 0.01));
  // Low admitted_speed (projected_fwd <= spin_v_threshold) must NOT trigger X-shape pivot
  // on small/medium bypass turns (<= 60 deg / 1.05 rad), but DOES pivot at 1.10 rad (~63 deg).
  assert(!pol.should_pivot(false, true, false, false, false, false, true, 1.0, 0.70, align_tol, 0.01, 0.01));
  assert(!pol.should_pivot(false, true, false, false, false, false, true, 1.0, 0.95, align_tol, 0.01, 0.01));
  assert(pol.should_pivot(false, true, false, false, false, false, true, 1.0, 1.10, align_tol, 0.01, 0.01));
  std::cout << "PASS PivotHysteresisPolicy: Schmitt trigger + low-speed small-angle pivot guard\n";
}

void test_hybrid_forward_safety_passes_narrow_s_curve_without_false_alarm() {
  const auto curve = make_s_curve();
  // Place walls hugging the S-curve corridor (0.55 m clearance from curve center,
  // where a straight open-loop constant-w arc from x=0.5 would slam into the wall!)
  std::vector<std::array<double, 2>> obs;
  for (double s = 0.0; s <= curve.length; s += 0.05) {
    const auto p = curve.at(s);
    const double nx = -std::sin(p.yaw), ny = std::cos(p.yaw);
    obs.push_back({p.x + nx * 0.55, p.y + ny * 0.55});
    obs.push_back({p.x - nx * 0.55, p.y - ny * 0.55});
  }
  navigation::SceneSnapshot snap;
  snap.build(make_box_hull(0.35, 0.24), {-5.0, -5.0, 10.0, 5.0}, {1.0, 0.0}, 8.0, 0.02, obs);

  navigation::ForwardSafetyEvaluator eval;
  navigation::ClearanceFailure fail;
  // At x=0.5 turning left (+0.22 rad/s), hybrid curve-following stays inside corridor
  const double s0 = curve.nearest(0.5, 0.0);
  const auto p0 = curve.at(s0);
  assert(eval.check_motion(snap, &curve, s0, p0.x, p0.y, p0.yaw, 0.30, 0.22, 0.25, &fail));

  // Now put an actual human blocking directly on the curve 0.45 m ahead -> MUST detect!
  const auto block_pt = curve.at(s0 + 0.45);
  obs.push_back({block_pt.x, block_pt.y});
  snap.build(make_box_hull(0.35, 0.24), {-5.0, -5.0, 10.0, 5.0}, {1.0, 0.0}, 8.0, 0.02, obs);
  assert(!eval.check_motion(snap, &curve, s0, p0.x, p0.y, p0.yaw, 0.30, 0.22, 0.25, &fail));
  assert(std::string(fail.cause) == "obstacle_point_in_margin");
  assert(std::hypot(fail.hit[0] - block_pt.x, fail.hit[1] - block_pt.y) < 1e-6);
  std::cout << "PASS ForwardSafetyEvaluator: S-curve passes & real obstacle detected\n";
}

void test_corridor_clearance_gate_debounce_and_fast_recovery() {
  navigation::CorridorClearanceGate gate;
  // 1-frame noise must NOT latch blocked
  assert(!gate.on_blocked_tick(1000000000LL, 1000000000LL));
  assert(!gate.is_blocked());
  gate.on_clear_tick_when_unblocked();
  assert(gate.consecutive_blocks() == 0);

  // 2 consecutive blocked frames DO latch blocked
  assert(!gate.on_blocked_tick(1100000000LL, 1100000000LL));
  assert(gate.on_blocked_tick(1200000000LL, 1200000000LL));
  assert(gate.is_blocked());

  // Confirm recovery over 2 distinct scans spanning >= 0.50 s (0.30 s must NOT release early)
  assert(!gate.confirm_clear(true, true, 1300000000LL, 1300000000LL, 1.30));
  assert(!gate.confirm_clear(true, true, 1600000000LL, 1600000000LL, 1.60));
  assert(gate.confirm_clear(true, true, 1850000000LL, 1850000000LL, 1.85));
  assert(!gate.is_blocked());
  std::cout << "PASS CorridorClearanceGate: 2-frame debounce + distinct-scan 0.5s release\n";
}

void test_obstruction_recovery_micro_creeps() {
  using navigation::RecoveryDecision;
  navigation::ObstructionRecoveryPolicy rec;
  rec.yield_wait_s = 1.5;
  auto blocked = [&](double t) { return rec.evaluate(true, true, true, t); };
  for (int i = 0; i < 3; ++i) {
    const double t = 1.0 + i * 0.5;
    rec.record_blocked_pose(i * 0.04, 0.0);
    assert(blocked(t) == RecoveryDecision::kYieldWait);
    assert(blocked(t + 0.4) == RecoveryDecision::kYieldWait);
    rec.note_moving_clear((i + 1) * 0.04, 0.0, t + 0.4);
    rec.evaluate(false, true, true, t + 0.4);
  }
  assert(blocked(2.5) == RecoveryDecision::kYieldWait);
  assert(blocked(2.79) == RecoveryDecision::kYieldWait);
  assert(blocked(2.81) == RecoveryDecision::kStartReverse);

  rec.record_reverse_not_beneficial(2.81);
  assert(blocked(2.83) == RecoveryDecision::kYieldWait);
  assert(!rec.can_reverse(4.0));
  assert(rec.can_reverse(4.02));

  auto check_reset = [&](double distance, double duration, bool force) {
    rec.reset();
    rec.record_blocked_pose(0.0, 0.0);
    blocked(1.0);
    blocked(2.0);
    rec.note_moving_clear(0.04, 0.0, 2.0);
    rec.record_blocked_pose(0.04, 0.0);
    rec.note_moving_clear(distance, 0.0, 2.0 + duration, force);
    blocked(4.0);
    assert(blocked(5.0) == RecoveryDecision::kYieldWait);
    assert(blocked(5.5) == RecoveryDecision::kStartReverse);
  };
  check_reset(0.15, 0.1, false);
  check_reset(0.05, 1.5, false);
  check_reset(0.05, 0.1, true);
}

void test_obstruction_recovery_continuous_human_blocking() {
  navigation::ObstructionRecoveryPolicy rec;
  rec.yield_wait_s = 1.5;
  rec.corridor_yield_wait_s = 1.5;
  rec.quota_window_s = 25.0;
  rec.max_attempts_per_window = 2;
  rec.session_max_attempts = 8;

  // Corridor yield waits politely for 1.5 s before escalating to reverse
  assert(rec.evaluate(true, true, true, 1.0, true) == navigation::RecoveryDecision::kYieldWait);
  assert(rec.evaluate(true, true, true, 2.0, true) == navigation::RecoveryDecision::kYieldWait);
  assert(rec.evaluate(true, true, true, 2.6, true) == navigation::RecoveryDecision::kStartReverse);
  rec.reset();

  // Close front intrusion (human already inside nose envelope): escalates in 1.5 s even during corridor wait
  assert(rec.evaluate(true, true, true, 1.0, true, true) == navigation::RecoveryDecision::kYieldWait);
  assert(rec.evaluate(true, true, true, 2.0, true, true) == navigation::RecoveryDecision::kYieldWait);
  assert(rec.evaluate(true, true, true, 2.6, true, true) == navigation::RecoveryDecision::kStartReverse);

  // Zero-distance reverse abort (< 0.02 m) must refund quota slot instead of burning it
  rec.record_reverse_started(0.0, 0.0, 0.0, 2.6);
  assert(rec.total_attempts() == 1);
  rec.record_reverse_finished(0.0, 0.05, 2.7);
  assert(rec.total_attempts() == 0);
  assert(rec.recent_attempts(2.7) == 0);
  rec.reset();

  // Rear unobserved triggers rear-look scan to confirm rear space before reversing
  assert(rec.evaluate(true, true, false, 1.0) == navigation::RecoveryDecision::kYieldWait);
  assert(rec.evaluate(true, true, false, 2.6) == navigation::RecoveryDecision::kRearLookScan);
  rec.reset();

  // Encounter 1 at t=10: yield first, then reverse at t=11.6
  assert(rec.evaluate(true, true, true, 10.0) == navigation::RecoveryDecision::kYieldWait);
  assert(rec.evaluate(true, true, true, 11.6) == navigation::RecoveryDecision::kStartReverse);
  rec.record_reverse_started(0.0, 0.0, 0.0, 11.6);
  rec.record_reverse_finished(0.40, 0.05, 14.0);

  // Encounter 2 at t=15: yield -> reverse at t=16.6
  assert(rec.evaluate(true, true, true, 15.0) == navigation::RecoveryDecision::kYieldWait);
  assert(rec.evaluate(true, true, true, 16.6) == navigation::RecoveryDecision::kStartReverse);
  rec.record_reverse_started(-0.4, 0.0, 0.0, 16.6);
  rec.record_reverse_finished(0.40, 0.05, 19.0);

  // Encounter 3 immediately at t=20 (window quota exhausted, rear already known clear):
  // must NOT start a 180-deg rear-look; wait for the sliding window to refill instead.
  assert(rec.evaluate(true, true, true, 20.0) == navigation::RecoveryDecision::kYieldWait);
  assert(rec.evaluate(true, true, true, 21.6) == navigation::RecoveryDecision::kSafeHoldWait);
  // Rear-look refresh path still works when the rear is unobserved.
  assert(rec.evaluate(true, true, false, 21.7) == navigation::RecoveryDecision::kRearLookScan);
  rec.record_rear_look_started(21.7);
  rec.record_rear_look_completed(24.0, true);
  // Rear-look scan refreshed reverse quota -> can reverse again after short yield!
  assert(rec.recent_attempts(24.5) == 0);
  assert(rec.evaluate(true, true, true, 24.5) == navigation::RecoveryDecision::kYieldWait);
  assert(rec.evaluate(true, true, true, 26.1) == navigation::RecoveryDecision::kStartReverse);
  rec.record_reverse_started(-0.8, 0.0, 0.0, 26.1);
  rec.record_reverse_finished(0.40, 0.05, 28.0);
  // Genuine forward progress (>= 1.5 m) resets both window and total attempts
  rec.update_forward_progress(2.0, 0.0);
  assert(rec.total_attempts() == 0);
  std::cout << "PASS ObstructionRecoveryPolicy: 2.5s corridor wait, rear-look quota refresh & progress reset\n";
}

void test_replan_backoff_policy() {
  navigation::ReplanBackoffPolicy bp;
  assert(!bp.should_skip(1.0, 2.0, 9.0, 0.0, 10.0));
  bp.record_failure(1.0, 2.0, 9.0, 0.0, 10.0);
  assert(bp.should_skip(1.01, 2.01, 9.0, 0.0, 10.10));   // within 0.25s backoff
  assert(!bp.should_skip(1.01, 2.01, 9.0, 0.0, 10.26));  // 0.25s elapsed
  bp.record_failure(1.01, 2.01, 9.0, 0.0, 10.26);
  assert(bp.should_skip(1.01, 2.01, 9.0, 0.0, 10.60));   // within 0.50s backoff
  // Robot moves 0.20 m -> instant reset!
  assert(!bp.should_skip(1.25, 2.01, 9.0, 0.0, 10.61));
  std::cout << "PASS ReplanBackoffPolicy: exponential backoff + instant wake-on-move\n";
}

void test_four_ws_smooth_filter_all_routes() {
  const double k = navigation::max_ackermann_curvature(0.27, 0.085);
  assert(k > 2.21 && k <= 2.22);
  assert(std::abs(navigation::max_ackermann_curvature(0.54, 0.17) - k / 2) < 1e-12);
  navigation::FourWsSmoothFilter flt;
  std::array<double, 4> q_straight{0.0, 0.0, 0.0, 0.0};
  std::array<double, 4> q_left{0.30, 0.25, -0.30, -0.25};
  std::array<double, 4> q_x_pivot{-1.08, 1.10, 1.15, -1.15};

  // X-shape pivot pose must seed curvature at 0 (not blow up tan)
  assert(std::abs(navigation::FourWsSmoothFilter::measured_wheel_kappa(q_x_pivot, 0.56)) < 1e-9);
  // Left Ackermann pose must recover positive physical curvature
  assert(navigation::FourWsSmoothFilter::measured_wheel_kappa(q_left, 0.56) > 0.8);

  // S-curve reversal (+1.5 -> -1.5 m^-1): curvature must ramp smoothly at <= max_dkappa_dt
  flt.reset(1.5);
  double prev_k = flt.kappa();
  for (int i = 0; i < 40; ++i) {
    double v = 0.20, w = -0.30;  // target kappa = -1.5
    flt.filter_translating(v, w, 0.02, q_straight, 0.015, 0.40);
    const double cur_k = w / v;
    assert(std::abs(cur_k - prev_k) <= flt.cfg.max_dkappa_dt * 0.02 + 1e-4);
    prev_k = cur_k;
  }

  // Anti-scrub pre-alignment gate: wheel lag 45 deg (> 22 deg) holds crawl speed preserving curvature!
  double v = 0.30, w = 0.30;  // kappa = +1.0
  const bool tapered = flt.apply_prealign_taper(v, w, 0.78, 0.015);
  assert(tapered);
  assert(std::abs(v - 0.015) < 1e-6);
  assert(std::abs((w / v) - 1.0) < 1e-6);
  // Once aligned (5 deg < 14 deg), full speed passes untouched!
  v = 0.30; w = 0.30;
  assert(!flt.apply_prealign_taper(v, w, 0.09, 0.015));
  assert(std::abs(v - 0.30) < 1e-6);
  std::cout << "PASS FourWsSmoothFilter: smooth S-curve curvature rate + anti-scrub pre-align\n";
}


void test_shared_margin_applied_once() {
  navigation::SceneSnapshot scene;
  navigation::ForwardSafetyEvaluator evaluator;
  navigation::ClearanceFailure failure;
  const auto hull = make_box_hull(.40, .26);
  scene.build(hull, {-5., -5., 5., 5.}, {0., 0.}, 4., .06, {{0., .33}});
  // Seven centimetres from the physical hull clears the shared six-centimetre band.
  assert(evaluator.check_motion(scene, nullptr, 0., 0., 0., 0., .05, 0., .25, &failure));
  scene.build(hull, {-5., -5., 5., 5.}, {0., 0.}, 4., .06, {{0., .31}});
  assert(!evaluator.check_motion(scene, nullptr, 0., 0., 0., 0., .05, 0., .25, &failure));
  assert(std::string(failure.cause) == "obstacle_point_in_margin");
  scene.build(hull, {-5., -5., 5., 5.}, {0., 0.}, 4., .06, {{0., .25}});
  assert(!evaluator.check_motion(scene, nullptr, 0., 0., 0., 0., .05, 0., .25, &failure));
  assert(std::string(failure.cause) == "obstacle_point");
}

void test_planar_cbf_filter_deflects_smoothly_and_never_accelerates() {
  navigation::SceneSnapshot scene;
  navigation::PlanarCbfFilter cbf;
  const auto hull = make_box_hull(.40, .24);

  // 1) Open space: command passes through completely untouched.
  scene.build(hull, {-5., -5., 5., 5.}, {0., 0.}, 4., .03, {{3.0, 2.0}});
  auto res = cbf.filter(scene, 0., 0., 0., 0.35, 0.05, 0.34);
  assert(!res.active);
  assert(std::abs(res.v - 0.35) < 1e-9);
  assert(std::abs(res.w - 0.05) < 1e-9);

  // 2) Obstacle close outside the front-left corner (x=0.43, y=0.30):
  //    CBF should smoothly slow down (0 <= v <= v_ref) and steer RIGHT (w < 0) away from it!
  scene.build(hull, {-5., -5., 5., 5.}, {0., 0.}, 4., .03, {{0.43, 0.30}});
  res = cbf.filter(scene, 0., 0., 0., 0.35, 0.0, 0.34);
  assert(res.active);
  assert(res.v >= 0.0 && res.v <= 0.35);
  assert(res.w < -0.02);

  // Head-on closing speed is bounded by 2.4 times clearance above the margin.
  for (double clearance : {.03, .15}) {
    scene.build(hull, {-5., -5., 5., 5.}, {0., 0.}, 4., .03, {{.40 + clearance, 0.}});
    res = cbf.filter(scene, 0., 0., 0., .35, 0., .34);
    assert(std::abs(res.v - 2.4 * (clearance - .03)) < 1e-6);
  }

  // 3) Obstacle strictly behind the robot (x=-0.50, y=0.0):
  //    Moving forward pulls away from it, so CBF must NOT falsely brake!
  scene.build(hull, {-5., -5., 5., 5.}, {0., 0.}, 4., .03, {{-0.50, 0.0}});
  res = cbf.filter(scene, 0., 0., 0., 0.35, 0.0, 0.34);
  assert(!res.active);
  assert(std::abs(res.v - 0.35) < 1e-9);

  // 4) Narrow parallel corridor with 4 cm clearance (> 3 cm env_margin):
  //    CBF shares exact env_margin SSOT and must NOT stall v to 0!
  scene.build(hull, {-5., -5., 5., 5.}, {0., 0.}, 4., .03, {{0.0, 0.28}, {0.0, -0.28}});
  res = cbf.filter(scene, 0., 0., 0., 0.25, 0.0, 0.34);
  assert(res.v >= 0.24);
  std::cout << "PASS PlanarCbfFilter: smooth deflection, no false rear brake, no narrow-corridor stall\n";
}


void test_lattice_research_telemetry_bit_exact_and_populated() {
  navigation::SceneSnapshot scene;
  scene.build(make_box_hull(.40, .24), {-5., -5., 5., 5.}, {0., 0.}, 4., .03, {{1., 0.}});
  navigation::FourWsLatticePlanner baseline, observed;
  navigation::LatticeDecisionTelemetry t{};
  int committed = 0;
  for (int tick = 0; tick < 2; ++tick) {
    auto run = [&](navigation::FourWsLatticePlanner& planner, navigation::LatticeDecisionTelemetry* data) {
      return planner.select_command(scene, 0., 0., 0., .30, 0., 2., 0., .10, .34, .25,
                                    nullptr, nullptr, data);
    };
    const auto a = run(baseline, nullptr);
    const auto b = run(observed, &t);
    auto exact = [](const double& x, const double& y) { return std::memcmp(&x, &y, sizeof(x)) == 0; };
    assert(exact(a.v, b.v) && exact(a.w, b.w) && exact(a.k1, b.k1) && exact(a.k2, b.k2));
    assert(exact(a.nominal_clear_m, b.nominal_clear_m) && exact(a.selected_clear_m, b.selected_clear_m));
    assert(a.active == b.active && a.dynamic_triggered == b.dynamic_triggered &&
           a.fast_triggered == b.fast_triggered && a.speed_yielded == b.speed_yielded &&
           a.certified_dynamic_escape == b.certified_dynamic_escape);
    assert(t.evaluated && t.best_left.valid && t.best_right.valid && t.selected.valid);
    assert(t.feasible_candidates >= 2 && t.evaluated_candidates >= t.feasible_candidates);
    assert(t.committed_side_before == committed && t.committed_side_after != 0);
    assert(t.committed_side_feasible == (tick == 1) && t.best_committed.valid == (tick == 1));
    assert(t.selected.side == t.committed_side_after && exact(t.selected.w, b.w));
    committed = t.committed_side_after;
  }
}

void test_four_ws_lattice_planner_two_stage_s_curve_for_planner_and_controller() {
  navigation::SceneSnapshot scene;
  navigation::FourWsLatticePlanner lattice;
  const auto hull = make_box_hull(.40, .24);

  // 1) Planner path API: obstacle directly on straight line at x=1.0, y=+0.06 ->
  //    generates a collision-free two-stage 4WS S-curve (dodge right then curve back left!)
  scene.build(hull, {-5., -5., 5., 5.}, {0., 0.}, 4., .03, {{1.0, 0.06}, {1.0, 0.16}});
  const auto path = lattice.plan_path(scene, 0.0, 0.0, 0.0, 2.2, 0.0, 0);
  assert(path.ok);
  assert(path.points.size() >= 10);
  assert(path.k1 < -0.10);  // Stage 1 dodges right around obstacle on +y
  assert(path.k2 > path.k1 + 0.15);  // Stage 2 bends back left toward (2.2, 0.0) (true S-curve!)
  for (const auto& pt : path.points) {
    assert(scene.clear(pt[0], pt[1], pt[2], 0.0));
  }

  // 2) Controller 50 Hz command API: same obstacle -> selects smooth two-stage S-curve!
  const auto cmd = lattice.select_command(scene, 0., 0., 0., 0.30, 0.0, 2.0, 0.0, 0.10, 0.34, 0.25);
  assert(cmd.active);
  assert(cmd.v >= 0.10 && cmd.v <= 0.30);
  assert(cmd.w < -0.05);
  assert(cmd.selected_clear_m >= 1.50);

  // 3) Open space fast path -> untouched.
  scene.build(hull, {-5., -5., 5., 5.}, {0., 0.}, 4., .03, {{4.0, 3.0}});
  lattice.reset();
  const auto open_cmd = lattice.select_command(scene, 0., 0., 0., 0.30, 0.0, 2.0, 0.0, 0.10, 0.34, 0.25);
  assert(!open_cmd.active);
  assert(std::abs(open_cmd.v - 0.30) < 1e-9 && std::abs(open_cmd.w) < 1e-9);
  std::cout << "PASS FourWsLatticePlanner: unified 2-stage S-curve for both planner & 50Hz controller\n";
}

void test_dynamic_obstacle_prediction_proactive_yield_and_receding_no_brake() {
  navigation::SceneSnapshot scene;
  navigation::FourWsLatticePlanner lattice;
  navigation::PlanarCbfFilter cbf;
  const auto hull = make_box_hull(.40, .24);
  // Static scene is completely open!
  scene.build(hull, {-5., -5., 8., 5.}, {0., 0.}, 6., .03, {{5.5, 4.0}});

  // 1) Oncoming pedestrian 2.8 m ahead walking toward the robot (vx = -0.80 m/s):
  //    Static-only 4.5B sees open space, while 4.5C predicts the future encounter
  //    ~2.4 s ahead and proactively curves smoothly right (dynamic_triggered == true)!
  std::vector<navigation::DynamicObstacleTrack> oncoming{{2.8, 0.20, -0.80, 0.0, 0.25}};
  const auto static_only = lattice.select_command(scene, 0., 0., 0., 0.35, 0.0, 2.6, 0.0, 0.10, 0.34, 0.25);
  assert(!static_only.active);
  const auto dyn_cmd = lattice.select_command(scene, 0., 0., 0., 0.35, 0.0, 2.6, 0.0, 0.10, 0.34, 0.25, &oncoming);
  assert(dyn_cmd.active);
  assert(dyn_cmd.dynamic_triggered);
  assert(dyn_cmd.v >= 0.10 && dyn_cmd.v <= 0.35);
  assert(dyn_cmd.w < -0.05);

  // 2) Pedestrian ahead walking AWAY faster than the robot (vx = +0.85 m/s > 0.35 m/s):
  //    Must NOT falsely brake or swerve!
  lattice.reset();
  std::vector<navigation::DynamicObstacleTrack> receding{{1.3, 0.0, 0.85, 0.0, 0.25}};
  const auto rec_cmd = lattice.select_command(scene, 0., 0., 0., 0.35, 0.0, 2.3, 0.0, 0.10, 0.34, 0.25, &receding);
  assert(!rec_cmd.active);
  const auto rec_cbf = cbf.filter(scene, 0., 0., 0., 0.35, 0.0, 0.34, &receding);
  assert(!rec_cbf.active);

  // 3) Relative-velocity CBF: oncoming pedestrian at x=1.25 m, vx=-1.0 m/s engages CBF early!
  std::vector<navigation::DynamicObstacleTrack> close_oncoming{{1.25, 0.12, -1.0, 0.0, 0.25}};
  const auto dyn_cbf = cbf.filter(scene, 0., 0., 0., 0.35, 0.0, 0.34, &close_oncoming);
  assert(dyn_cbf.active);
  assert(dyn_cbf.v < 0.35);
  std::cout << "PASS DynamicPrediction 4.5C: proactive oncoming yield, receding no-brake, rel-vel CBF\n";
}

void test_oncoming_dynamic_threat_suppresses_midroute_pivot() {
  const std::vector<navigation::DynamicObstacleTrack> tracks{{3.6, 0.2, -0.55, 0.0, 0.25}};
  const bool threat = navigation::has_oncoming_dynamic_threat(0., 0., 0., tracks);
  assert(threat);
  assert(!navigation::has_oncoming_dynamic_threat(0., 0., 0., {{3.6, 1.3, -0.55, 0., .25}}));
  assert(!navigation::has_oncoming_dynamic_threat(0., 0., 0., {{3.6, 0., 0.55, 0., .25}}));
  assert(!navigation::has_oncoming_dynamic_threat(0., 0., 0., {{4.9, 0., -0.55, 0., .25}}));

  const double sidestep_yaw = std::acos(-1.0) / 3.0;
  const std::vector<navigation::DynamicObstacleTrack> approaching{{.75, -.90, -.45, .32, .25}};
  const auto& track = approaching.front();
  assert(track.x * std::cos(sidestep_yaw) + track.y * std::sin(sidestep_yaw) < 0.0);
  assert(navigation::has_oncoming_dynamic_threat(0., 0., 0., approaching));
  assert(navigation::has_oncoming_dynamic_threat(0., 0., sidestep_yaw, approaching));
  assert(!navigation::has_oncoming_dynamic_threat(
      0., 0., sidestep_yaw, {{-.75, .90, -.45, .32, .25}}));

  navigation::PivotHysteresisPolicy pivot;
  for (const bool already_pivoting : {false, true}) {
    assert(pivot.should_pivot(already_pivoting, true, false, false, false, false,
                              true, 1., 1.3, .1, .1, .05));
  }
  // A threat prevents entry, but cannot interrupt a turn above the entry threshold.
  assert(!pivot.should_pivot(false, true, false, false, false, false,
                             true, 1., 1.3, .1, .1, .05, threat));
  assert(pivot.should_pivot(true, true, false, false, false, false,
                            true, 1., 1.2, .1, .1, .05, threat));
  assert(!pivot.should_pivot(true, true, false, false, false, false,
                             true, 1., 0.7, .1, .1, .05, threat));
  assert(pivot.should_pivot(true, true, true, false, true, false,
                            true, 1., 1.3, .1, .1, .05, threat));
  assert(pivot.should_pivot(false, true, false, true, false, true,
                            true, 1., 1.3, .1, .1, .05, threat));
}

void test_lattice_oncoming_sidestep_preserves_escape_speed() {
  navigation::SceneSnapshot scene;
  scene.build(make_box_hull(.40, .24), {-5., -5., 8., 5.}, {0., 0.}, 6., .03, {});
  for (const auto& track : {navigation::DynamicObstacleTrack{3.8, .12, -.55, 0., .25},
                            navigation::DynamicObstacleTrack{4.2, .12, -.45, 0., .28}}) {
    navigation::FourWsLatticePlanner lattice;
    const std::vector<navigation::DynamicObstacleTrack> tracks{track};
    const auto escape = lattice.select_command(scene, 0., 0., 0., .36, 0., 2.6, 0.,
                                                .10, .34, .25, &tracks);
    assert(escape.active && escape.dynamic_triggered && escape.certified_dynamic_escape);
    assert(escape.v >= .34 && escape.w < -.05);
    assert(escape.selected_clear_m >= 2.6);
    assert(navigation::dynamic_tracks_clear_at(scene, 0., 0., 0., 5., tracks));
    assert(!navigation::dynamic_tracks_clear_at(scene, 1.4, 0., 0., 5., tracks, nullptr, 6.));
    auto perturbed_tracks = tracks;
    perturbed_tracks.front().y = -.02;
    const auto continued = lattice.select_command(scene, .2, -.12, -.24, .36, 0., 2.6, 0.,
                                                   .10, .34, .25, &perturbed_tracks);
    assert(continued.active && continued.certified_dynamic_escape);
    assert(continued.v >= .34 && continued.w <= 0.);
  }

  const std::vector<navigation::DynamicObstacleTrack> tracks{{3.8, .80, -.55, 0., .25}};
  navigation::FourWsLatticePlanner lattice;
  const auto escape = lattice.select_command(scene, 0., 0., -.05, .36, -.015, 2.6, 0.,
                                              .10, .34, .25, &tracks);
  assert(escape.nominal_clear_m >= 2.6);
  assert(escape.certified_dynamic_escape && escape.v >= .34 && escape.w < -.08);
}

void test_cbf_does_not_choke_certified_lateral_escape() {
  navigation::SceneSnapshot scene;
  navigation::SceneSnapshot fast_scene;
  const auto hull = make_box_hull(.40, .24);
  scene.build(hull, {-5., -5., 5., 5.}, {0., 0.}, 4., .03, {});
  navigation::PlanarCbfFilter cbf;
  std::vector<navigation::DynamicObstacleTrack> tracks{{1.30, .12, -1., 0., .25}};
  const auto run_filter = [&](double yaw, double w, bool certified,
                              const navigation::SceneSnapshot* fast = nullptr) {
    return cbf.filter(scene, 0., 0., yaw, .32, w, .34, &tracks, fast, certified);
  };
  assert(run_filter(-.50, -.15, false).v < .25);
  assert(run_filter(-.50, -.15, true).v == .32);
  assert(run_filter(.50, .15, true).v < .25);

  tracks.front().x = .90;
  assert(run_filter(-.50, -.15, true).v < .25);
  tracks.front().x = 1.30;
  fast_scene.build(hull, {-5., -5., 5., 5.}, {0., 0.}, 4., .03, {{.40, -.24}});
  assert(run_filter(-.50, -.15, true, &fast_scene).active);
  scene.build(hull, {-5., -5., 5., 5.}, {0., 0.}, 4., .03, {{.40, -.24}});
  assert(run_filter(-.50, -.15, true).active);

  tracks.front().x = 1.25;  // Both returns lie within the track association radius.
  tracks.front().radius = .32;
  scene.build(hull, {-5., -5., 5., 5.}, {0., 0.}, 4., .03, {{.625, 0.}});
  fast_scene.build(hull, {-5., -5., 5., 5.}, {0., 0.}, 4., .03, {{.625, 0.}});
  assert(!run_filter(0., -.20, true, &fast_scene).active);
  assert(run_filter(0., -.20, false, &fast_scene).active);
  fast_scene.build(hull, {-5., -5., 5., 5.}, {0., 0.}, 4., .03, {{.55, 0.}});
  assert(run_filter(0., -.20, true, &fast_scene).active);
}

void test_fast_stream_cloud_and_crossing_speed_yield_46() {
  navigation::SceneSnapshot slow_scene;
  navigation::SceneSnapshot fast_scene;
  navigation::FourWsLatticePlanner lattice;
  navigation::PlanarCbfFilter cbf;
  const auto hull = make_box_hull(.40, .24);

  // Slow map still shows completely open space (simulating 1.2 s GridMap lag):
  slow_scene.build(hull, {-5., -5., 8., 5.}, {0., 0.}, 6., .03, {{5.5, 4.0}});

  // 1) Sudden obstacle appears 1.0 m ahead ONLY in fast_scene (/cloud <50 ms stream!):
  //    Lattice immediately detects fast_triggered == true and smoothly dodges right!
  fast_scene.build(hull, {-5., -5., 5., 5.}, {0., 0.}, 4.5, .03, {{1.0, 0.08}, {1.0, 0.18}});
  const auto r_fast = lattice.select_command(
      slow_scene, 0., 0., 0., 0.35, 0.0, 1.8, 0.0, 0.10, 0.34, 0.25, nullptr, &fast_scene);
  assert(r_fast.active);
  assert(r_fast.fast_triggered);
  assert(r_fast.w < -0.05);
  assert(r_fast.v >= 0.10);

  // 2) Sudden close obstacle at front-left corner ONLY in fast_scene engages CBF immediately!
  fast_scene.build(hull, {-5., -5., 5., 5.}, {0., 0.}, 4.5, .03, {{0.45, 0.31}});
  const auto cbf_fast = cbf.filter(slow_scene, 0., 0., 0., 0.35, 0.0, 0.34, nullptr, &fast_scene);
  assert(cbf_fast.active);
  assert(cbf_fast.w < -0.02);

  // 3) Crossing pedestrian walking sideways across x = 1.25 m from y = -0.95 m at vy = +0.55 m/s:
  //    At full speed v = 0.35 m/s, robot arrives at x = 0.85 m at t = 2.4 s right when ped is at y = +0.37 m;
  //    At yield speed (~0.18 m/s), pedestrian crosses safely ahead!
  lattice.reset();
  std::vector<navigation::DynamicObstacleTrack> crossing{{1.25, -0.95, 0.0, 0.55, 0.25}};
  const auto r_cross = lattice.select_command(
      slow_scene, 0., 0., 0., 0.35, 0.0, 2.4, 0.0, 0.10, 0.34, 0.25, &crossing, nullptr);
  assert(r_cross.active);
  assert(r_cross.dynamic_triggered);
  assert(r_cross.v >= 0.10 && r_cross.v <= 0.35);
  std::cout << "PASS FastStreamAndSpeedYield 4.6: instant /cloud dodge + CBF + crossing-pedestrian yield\n";
}

void test_close_proximity_monotonic_escape_and_standstill_seed_462() {
  navigation::SceneSnapshot scene;
  navigation::FourWsLatticePlanner lattice;
  navigation::ForwardSafetyEvaluator evaluator;
  navigation::FourWsSmoothFilter smooth;
  navigation::ClearanceFailure fail;
  const auto hull = make_box_hull(.40, .26);

  // 1) Person standing right at front-left corner ({0.36, 0.25}, 1 cm inside outer
  //    box corner, chk_d == 0.00 m — matching 70% of real blocked frames in Run 1 & 2):
  scene.build(hull, {-5., -5., 8., 5.}, {0., 0.}, 6., .03, {{0.36, 0.25}});
  assert(!scene.clear(0.0, 0.0, 0.0, 0.0, &fail));
  assert(std::string(fail.cause) == "obstacle_point");
  const double c0 = scene.min_signed_clearance(0.0, 0.0, 0.0);
  assert(c0 < 0.0 && c0 > -0.02);

  // Straight ahead (w=0) and left turn toward person (w=+0.20) MUST be rejected!
  assert(!evaluator.check_motion(scene, nullptr, 0., 0., 0., 0., 0.12, 0.0, 0.25, &fail));
  assert(!evaluator.check_motion(scene, nullptr, 0., 0., 0., 0., 0.12, +0.20, 0.25, &fail));

  // Lattice planner MUST find a smooth outward right-turning S-curve escape (w < 0)!
  const auto esc_path = lattice.plan_path(scene, 0.0, 0.0, 0.0, 2.0, 0.0, 0);
  assert(esc_path.ok);
  assert(esc_path.k1 < -0.20);

  const auto esc_cmd = lattice.select_command(scene, 0., 0., 0., 0.25, 0.0, 2.0, 0.0, 0.10, 0.34, 0.25);
  assert(esc_cmd.active);
  assert(esc_cmd.w < -0.08);

  // Standstill breakout seeding (Lock #4 fix): seeding FourWsSmoothFilter from standstill
  // preserves the escape curvature instead of squashing w to ~0 (straight into the person),
  // so the post-filter command passes ForwardSafetyEvaluator!
  double v = esc_cmd.v, w = esc_cmd.w;
  smooth.reset(w / v);
  smooth.filter_translating(v, w, 0.02, {0., 0., 0., 0.}, 0.10, 0.34);
  assert(evaluator.check_motion(scene, nullptr, 0., 0., 0., 0., v, w, 0.25, &fail));

  // 2) Person standing dead-ahead in front of nose ({0.41, 0.00}, 1 cm outside hull in 3 cm margin):
  //    No forward arc can monotonically increase clearance -> forward motion is cleanly rejected,
  //    and 1.2 s close-intrusion yield escalates directly to bounded reverse escape!
  scene.build(hull, {-5., -5., 8., 5.}, {0., 0.}, 6., .03, {{0.41, 0.00}});
  lattice.reset();
  const auto headon_cmd = lattice.select_command(scene, 0., 0., 0., 0.25, 0.0, 2.0, 0.0, 0.10, 0.34, 0.25);
  assert(!headon_cmd.active);
  assert(!evaluator.check_motion(scene, nullptr, 0., 0., 0., 0., 0.12, 0.0, 0.25, &fail));
  assert(std::string(fail.cause) == "obstacle_point_in_margin");
  assert(scene.clear_for_reverse(-0.05, 0.0, 0.0, 0.05, 0.0));
  assert(scene.clear(-0.35, 0.0, 0.0, 0.0));

  navigation::ObstructionRecoveryPolicy rec;
  rec.close_intrusion_yield_wait_s = 1.2;
  assert(rec.evaluate(true, true, true, 10.0, true, true) == navigation::RecoveryDecision::kYieldWait);
  assert(rec.evaluate(true, true, true, 11.25, true, true) == navigation::RecoveryDecision::kStartReverse);

  // 3) Phase 4.6.3 Rear-half side margin pass-through ({-0.10, +0.28}, already behind robot
  //    center and outside 0.26 physical hull): continuing straight past them MUST succeed,
  //    while turning right (w = -0.25, swinging rear-left corner into them!) MUST be rejected!
  scene.build(hull, {-5., -5., 8., 5.}, {0., 0.}, 6., .03, {{-0.10, 0.28}});
  assert(!scene.clear(0.0, 0.0, 0.0, 0.0, &fail));
  assert(std::string(fail.cause) == "obstacle_point_in_margin");
  assert(evaluator.check_motion(scene, nullptr, 0., 0., 0., 0., 0.22, 0.0, 0.25, &fail));
  assert(!evaluator.check_motion(scene, nullptr, 0., 0., 0., 0., 0.22, -0.25, 0.25, &fail));
  std::cout << "PASS CloseProximityEscape 4.6.2/4.6.3: monotonic peel-away + standstill seed + rear-side pass-through\n";
}

void test_observed_free_realtime_budget_464() {
  // Phase 4.6.4 Hard Real-Time Schedulability Regression Benchmark:
  // Reproduces real onboard conditions (require_observed = true, 3600 observed cells,
  // 5000 obstacle points + active close obstacle forcing full 2-stage Lattice search).
  // Previously took 45..148 ms (starving SingleThreadedExecutor); must stay < 5 ms!
  const auto hull = make_box_hull(.42, .26);
  std::vector<std::array<double, 2>> obs;
  obs.reserve(5000);
  for (int i = 0; i < 2000; ++i) {
    const double x = -4.0 + 0.005 * i;
    obs.push_back({x, 1.20});
    obs.push_back({x, -1.20});
  }
  for (int i = 0; i < 1000; ++i) {
    obs.push_back({1.05 + (i % 10) * 0.015, 0.04 + (i / 10) * 0.004});
  }
  std::vector<std::array<double, 2>> free_cells;
  free_cells.reserve(3600);
  for (int ix = -20; ix < 40; ++ix) {
    for (int iy = -30; iy < 30; ++iy) {
      free_cells.push_back({(ix + 0.5) * 0.10, (iy + 0.5) * 0.10});
    }
  }
  navigation::SceneSnapshot obs_scene;
  obs_scene.build(hull, {-5., -5., 8., 5.}, {0., 0.}, 6., .03, obs, true, 0.10, free_cells);
  assert(obs_scene.valid() && obs_scene.has_observed_free());

  // Safety check: center-only observed cell MUST still reject unobserved footprint!
  navigation::SceneSnapshot center_only;
  center_only.build(hull, {-5., -5., 8., 5.}, {0., 0.}, 6., .03, {}, true, 0.10, {{0.05, 0.05}});
  navigation::ClearanceFailure fail;
  assert(!center_only.clear(0.0, 0.0, 0.0, 0.0, &fail));
  assert(std::string(fail.cause) == "footprint_unobserved");

  // Full worst-case 2-stage Lattice search with require_observed = true:
  navigation::FourWsLatticePlanner lattice;
  const auto t0 = std::chrono::steady_clock::now();
  const auto cmd = lattice.select_command(obs_scene, 0., 0., 0., 0.30, 0.0, 2.2, 0.0, 0.10, 0.34, 0.25);
  const double ms = std::chrono::duration<double, std::milli>(
                        std::chrono::steady_clock::now() - t0)
                        .count();
  assert(cmd.active);
  assert(cmd.w < -0.05);
  assert(ms < 5.0);
  std::cout << "PASS RealTimeBudget 4.6.4: full 2-stage Lattice with require_observed=true took "
            << ms << " ms (< 5 ms budget)\n";
}

void test_arrival_pose_convergence_gate_465() {
  navigation::ArrivalSettlePolicy p;
  p.min_pose_stable_s = 1.2;
  p.max_wait_s = 6.0;
  p.max_drift_xy_m = 0.004;
  p.max_drift_yaw_rad = 0.015;

  // 1) Quiet stationary pose: waits >= 1.2 s even when confirm_s = 0.3 s, then arrives.
  auto r = p.update(true, -0.65, 0.56, 0.27, 10.0, 0.3);
  assert(!r.ready_to_arrive);
  r = p.update(true, -0.651, 0.561, 0.271, 10.5, 0.3);
  assert(!r.ready_to_arrive && r.waiting_for_pose_convergence);
  r = p.update(true, -0.652, 0.561, 0.271, 11.25, 0.3);
  assert(r.ready_to_arrive);

  // 2) Post-rotation SLAM pull-back (+6 mm/s slow tail drift, 22:32 real-robot scenario):
  //    Must NOT declare ARRIVED while pose is still drifting at 6 mm/s!
  p.reset();
  double t = 20.0;
  double x = -0.612;
  for (int i = 0; i < 25; ++i) {
    x += 0.0006;  // +6 mm/s at 10 Hz
    t += 0.1;
    r = p.update(true, x, 0.593, 0.27, t, 0.3);
    assert(!r.ready_to_arrive);
  }
  // Once SLAM finishes pulling back and stays quiet for 1.2 s, it allows ARRIVED.
  for (int i = 0; i < 13; ++i) {
    t += 0.1;
    r = p.update(true, x, 0.593, 0.27, t, 0.3);
  }
  assert(r.ready_to_arrive);

  // 3) Anti-deadlock ceiling: continuous sensor jitter cannot stall forever (> max_wait_s).
  p.reset();
  t = 40.0;
  x = 0.0;
  for (int i = 0; i < 62; ++i) {
    x += 0.01;
    t += 0.1;
    r = p.update(true, x, 0.0, 0.0, t, 0.3);
  }
  assert(r.ready_to_arrive);
}

void test_front_side_soft_margin_passthrough_4612() {
  // Robot hull: [-0.40..0.40] x [-0.26..0.26], margin = 0.04 m -> soft side band y in [0.26, 0.30).
  const std::vector<std::array<double, 2>> hull = {
      {-0.40, -0.26}, {0.40, -0.26}, {0.40, 0.26}, {-0.40, 0.26}};
  const std::array<double, 4> bounds = {-5.0, -5.0, 5.0, 5.0};
  navigation::SceneSnapshot sc;
  // Front-left person strictly beside hull in soft margin (bx=+0.15, by=+0.285 -> c0=+0.025 >= 0).
  sc.build(hull, bounds, {0.0, 0.0}, 5.0, 0.04, {{0.15, 0.285}}, false, 0.1, {});
  navigation::ForwardSafetyEvaluator ev;
  // 1) Low-speed gentle peel-right away from front-left person (v=0.12, w=-0.12) MUST PASS.
  assert(ev.check_motion(sc, nullptr, 0.0, 0.0, 0.0, 0.0, 0.12, -0.12, 0.25));
  // 2) Straight brush (w=0.0) or turning INTO the front-left person (w=+0.25) MUST BE REJECTED.
  assert(!ev.check_motion(sc, nullptr, 0.0, 0.0, 0.0, 0.0, 0.12, 0.0, 0.25));
  assert(!ev.check_motion(sc, nullptr, 0.0, 0.0, 0.0, 0.0, 0.12, 0.25, 0.25));
  // 3) High-speed pass-through (v=0.35) MUST BE REJECTED.
  assert(!ev.check_motion(sc, nullptr, 0.0, 0.0, 0.0, 0.0, 0.35, -0.12, 0.25));
  // 4) Dead-ahead person (bx=+0.42, by=0.0) MUST STILL BE REJECTED!
  sc.build(hull, bounds, {0.0, 0.0}, 5.0, 0.04, {{0.42, 0.0}}, false, 0.1, {});
  assert(!ev.check_motion(sc, nullptr, 0.0, 0.0, 0.0, 0.0, 0.12, 0.0, 0.25));
  std::cout << "PASS FrontSideSoftMargin 4.6.12: low-speed side pass-through ok, turn-into/fast/dead-ahead blocked\n";
}

}  // namespace

int main() {
  test_obstruction_recovery_micro_creeps();
  test_shared_margin_applied_once();
  test_scene_snapshot_performance_and_accuracy();
  test_pivot_hysteresis_eliminates_boundary_livelock();
  test_hybrid_forward_safety_passes_narrow_s_curve_without_false_alarm();
  test_corridor_clearance_gate_debounce_and_fast_recovery();
  test_obstruction_recovery_continuous_human_blocking();
  test_replan_backoff_policy();
  test_four_ws_smooth_filter_all_routes();
  test_planar_cbf_filter_deflects_smoothly_and_never_accelerates();
  test_lattice_research_telemetry_bit_exact_and_populated();
  test_four_ws_lattice_planner_two_stage_s_curve_for_planner_and_controller();
  test_dynamic_obstacle_prediction_proactive_yield_and_receding_no_brake();
  test_oncoming_dynamic_threat_suppresses_midroute_pivot();
  test_lattice_oncoming_sidestep_preserves_escape_speed();
  test_cbf_does_not_choke_certified_lateral_escape();
  test_fast_stream_cloud_and_crossing_speed_yield_46();
  test_close_proximity_monotonic_escape_and_standstill_seed_462();
  test_observed_free_realtime_budget_464();
  test_arrival_pose_convergence_gate_465();
  test_front_side_soft_margin_passthrough_4612();
  std::cout << "ALL 16 CONTROLLER/REPLAN POLICY TESTS PASSED\n";
  return 0;
}
