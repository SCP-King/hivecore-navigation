#include <navigation/tracking.hpp>
#include <cassert>
#include <limits>
int main(){
  using namespace navigation;
  Curve curve;curve.degree=3;curve.knots={0,0,0,0,1,1,1,1};curve.control={{{0,0,0}},{{.3,0,0}},{{.7,0,0}},{{1,0,0}}};curve.build();
  assert(std::abs(curve.length-1)<1e-8);assert(std::abs(curve.nearest(.4,.1)-.4)<1e-6);
  auto p=curve.at(.4),ahead=curve.at(.65);auto command=feedback(p,ahead,.4,.1,0.,.1,.4);
  assert(command.v>0&&command.w<0); // lateral error corrects toward the reference
  // Speed-decoupled curvature control: low speed (0.05) and high speed (0.40) produce
  // identical turning curvature w/v (zero low-speed 1/v steering blowup!).
  auto cmd_slow=feedback(p,ahead,.4,.1,0.,.05,.4);
  auto cmd_fast=feedback(p,ahead,.4,.1,0.,.40,.4);
  assert(cmd_slow.v>0&&cmd_fast.v>0);
  assert(std::abs((cmd_slow.w/cmd_slow.v)-(cmd_fast.w/cmd_fast.v))<0.05);
  // Straight-line tiny jitter (1.5 deg < 2 deg deadband): wheels stay locked at w == 0!
  auto cmd_straight=feedback(p,ahead,.4,0.,0.025,.20,.4);
  assert(std::abs(cmd_straight.w)<1e-9);
  // Hooked start tangent (+1.2 rad) while lookahead chord is -0.5 rad and robot aligned to -0.5 rad
  Sample hooked_p{0.,0.,0.,1.2,0.,0.}, hooked_ahead{0.35*std::cos(-0.5),0.35*std::sin(-0.5),0.,-0.5,0.35,0.35};
  auto hooked_cmd=feedback(hooked_p,hooked_ahead,0.,0.,-0.5,.2,.4);
  assert(hooked_cmd.v>0.04); // must NOT stall at v=0 after finishing pivot alignment!
  // Low admitted speed (0.08 m/s) on a curve must NOT be double-penalized into a 2-3 cm/s snail crawl
  Sample turn_p{0.,0.,0.,0.,0.,0.}, turn_ahead{0.45,0.22,0.,0.6,0.50,0.50};
  auto low_adm_cmd=feedback(turn_p,turn_ahead,0.,0.,0.,0.08,0.34);
  assert(low_adm_cmd.v>=0.06);
  assert(braking_speed(.8,.04,.2)<.13);assert(braking_speed(.8,.04,0.)==0.);
  assert(braking_speed(.03,.04,.04)>.01); // no premature stall outside arrival zone
  bool rejected=false;try{braking_speed(.8,0.,1.);}catch(...){rejected=true;}assert(rejected);
  std::vector<std::array<double,2>> hull={{{-.4,-.15}},{{.4,-.15}},{{.4,.15}},{{-.4,.15}}};
  assert(hits(0,.209,hull,.06));assert(!hits(0,.211,hull,.06));
  assert(!hits(.45,.20,hull,.06)); // no double inflation or square corner expansion
  // Clamped B-spline heading North (+y, pi/2) with repeated start/end control points
  // (zero endpoint derivative): endpoint yaw MUST inherit pi/2, NEVER atan2(0,0)==0.0!
  Curve north;north.degree=3;north.knots={0,0,0,0,1,2,2,2,2};
  north.control={{{0,0,0}},{{0,0,0}},{{0,1,0}},{{0,2,0}},{{0,2,0}}};north.build();
  assert(std::abs(wrap(north.samples.front().yaw-M_PI/2.0))<1e-3);
  assert(std::abs(wrap(north.samples.back().yaw-M_PI/2.0))<1e-3);
  curve.control[0][0]=std::numeric_limits<double>::quiet_NaN();rejected=false;
  try{curve.build();}catch(...){rejected=true;}assert(rejected);
}
