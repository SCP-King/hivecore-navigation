// Exercise the production translation unit's internal A* and smoothing functions.
#include "../src/planner_manager.cpp"
#include <cassert>
#include <plan_manage/detour_policy.h>

using namespace scan_planner;
using Point = Eigen::Vector3d;

struct PlannerGeometryFixture {
  GridMap::Ptr map{new GridMap};
  explicit PlannerGeometryFixture(rclcpp::Node &node) {
    map->node_ = &node;
    map->urdf_footprint_enabled_ = map->footprint_valid_ = true;
    map->footprint_polygon_ = {{-.4,-.2},{.4,-.2},{.4,.2},{-.4,.2}};
    map->mp_.environment_margin_ = .03;
    map->mp_.resolution_ = map->planning_res_ = .05;
    map->fused_2d_enabled_ = true;
    map->planning_w_ = map->planning_h_ = 201;
    map->planning_origin_ = Eigen::Vector2d::Constant(-5.025);
    map->footprint_stamp_ns_ = node.now().nanoseconds();
  }

  void global(bool narrow) {
    std::vector<Point> walls;
    for (int i=-100; i<=100; ++i) {
      const double x = .05*i + .025;
      if (narrow) {
        walls.emplace_back(x,.275,0.);
        walls.emplace_back(x,-.225,0.);
      } else {
        if (i<=0) walls.emplace_back(x,.025,0.);
        if (i>=0) walls.emplace_back(.025,x,0.);
        walls.emplace_back(x,-1.975,0.);
        walls.emplace_back(2.025,x,0.);
      }
    }
    const Point start(-2.975,narrow ? .025 : -.975,0.);
    const Point goal = narrow ? Point(3.025,.025,0.) : Point(1.025,3.025,0.);
    std::vector<Point> baseline;
    for (double yaw : {0., M_PI/2, .71}) {
      map->md_.body_yaw_ = yaw;
      GlobalSegmentCheck check;
      auto path = globalAStar2D({},walls,{-4,-4,0},{4,4,0},.05,map->getFootprintRadius(),
          -1.,1.,1.2,start,goal,map->getFootprintCenters(),{0,0,-1},false,{},{},
          map->bodyFootprint(),false,nullptr,{},&check);
      assert(path.size() >= 3 && path.size() < 20);
      assert(smoothGlobalPath(path,.4,check));
      if (baseline.empty()) baseline = path;
      assert(baseline == path);
      for (size_t i=1; i<path.size(); ++i) {
        assert(check(path[i-1],path[i]));
        if (narrow) assert(std::abs(path[i].y()-.025)<1e-6);
        else for (int j=0; j<=100; ++j) {
          const Point p = path[i-1]+.01*j*(path[i]-path[i-1]);
          assert((p-Point(.025,.025,0.)).norm() >= std::hypot(.4,.2)+.03);
        }
      }
      if (narrow) assert(!check(start,start+Point(0,.01,0)));
    }
  }

  void local(bool narrow, bool finite_wall) {
    map->md_.body_yaw_ = 0.;
    map->planning_grid_.assign(201*201,0);
    for (int i=0; i<=200; ++i) {
      // Extend the passage on both sides of the pinch so A* cannot
      // bypass the entire doorway through open space outside the walls.
      if (finite_wall && narrow) {
        map->planning_grid_[110*201+i] = 100;
        map->planning_grid_[90*201+i] = 100;
      }
      if (finite_wall && std::abs(i-100)>3) continue;
      map->planning_grid_[105*201+i] = 100;
      if (narrow) map->planning_grid_[95*201+i] = 100;
    }
    const Point p = Point::Zero();
    assert(map->getInflateOccupancyWithExtraMargin(p,0,.10)==1);
    assert(map->getInflateOccupancyWithExtraMargin(p,0,-.1)==0);
    assert(map->getInflateOccupancy(p,0)==0);
    assert(map->getInflateOccupancy({0,.05,0},0)==1);
    BsplineOptimizer opt;
    opt.setParam(map->node_);
    opt.setEnvironment(map);
    opt.a_star_.reset(new AStar);
    opt.a_star_->initGridMap(map,{100,100,100});
    Eigen::MatrixXd q = Eigen::MatrixXd::Zero(3,finite_wall ? 27 : 21);
    for (int i=0; i<q.cols(); ++i) q(0,i) = .2*(i-10);
    const auto t = std::chrono::steady_clock::now();
    auto paths = opt.initControlPoints(q,true);
    assert(opt.BsplineOptimizeTrajRebound(q,.4));
    const double ms = std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-t).count();
    UniformBspline curve(q,3,.4);
    const Point midpoint = curve.evaluateDeBoorT(3.6);
    std::cout << "narrow=" << narrow << " finite=" << finite_wall << " ms=" << ms
              << " y=" << midpoint.y() << " detours=" << paths.size() << std::endl;
    if (narrow) assert(q.row(1).norm()<1e-6);
    else assert(midpoint.y() <= -.08);
    if (finite_wall && !narrow) assert(!paths.empty());
    for (double u=0; u<curve.getTimeSum()-.01; u+=.04) {
      const Point pos = curve.evaluateDeBoorT(u);
      const Point tangent = curve.evaluateDeBoorT(u+.01)-pos;
      assert(!map->getInflateOccupancy(pos,std::atan2(tangent.y(),tangent.x())));
    }
  }
};

static void stationaryDetour() {
  assert(!detour::complete(.6, .44, false, true, 4.9, false));
  assert(detour::complete(.6, .44, false, true, 5., false));
  assert(!detour::complete(.6, .44, true, true, 5., false));
  assert(!detour::complete(.6, .45, false, true, 5., false));
  assert(!detour::complete(0., 1., true, true, 9., false));
  assert(detour::complete(0., 1., false, false, 14., false));
  assert(detour::complete(0., 1., false, false, 1., true));
}

static void clearedDetour() {
  constexpr double length = .40, depart = 1.35 * length;
  auto cleared = [](double traveled, double departed, bool heading, bool goal) {
    return detour::complete(traveled, departed, heading, goal, 9., false, length, depart);
  };
  assert(cleared(length, depart, true, true));
  assert(!cleared(length - .01, depart, true, true));
  assert(!cleared(length, depart - .01, true, true));
  assert(!cleared(length, depart, true, false));
  assert(!cleared(length, depart, false, true));
}

static void tightDetour() {
  constexpr double base = .56;
  assert(detour::lockedOffset(1., base, [](double) { return true; }) == .50 * base);
  assert(detour::lockedOffset(1., base, [](double shift) { return shift > .50 * base; }) == .75 * base);
}

static void lockedDetour() {
  assert(detour::chooseSide({2, 3, false}, {2, 0, true}, .5, 0.) == -1.);
  assert(detour::chooseSide({2, 1}, {2, 1}, .5, 0., -.5) == -1.);
  assert(detour::chooseSide({2, 1}, {1, 3}, -.5, 0.) == 1.);
  assert(detour::chooseSide({2, 1}, {2, 1}, -.5, 0.) == -1.);
  for (double side : {-1., 1.}) {
    const double offset = detour::lockedOffset(side, .75, [side](double shift) {
      return shift * side < 0.;  // Only the opposite side is free.
    });
    assert(offset == 0.);
  }
}

int main(int argc,char **argv) {
  stationaryDetour();
  clearedDetour();
  tightDetour();
  lockedDetour();
  rclcpp::init(argc,argv);
  rclcpp::Node node("geometry_test");
  for (auto param : std::vector<std::pair<std::string,double>>{
      {"lambda_smooth",1.},{"lambda_collision",1.},{"lambda_feasibility",.1},
      {"lambda_fitness",1.},{"dist0",.2},{"max_vel",.75},{"max_acc",.5}})
    node.declare_parameter("optimization."+param.first,param.second);
  PlannerGeometryFixture fixture(node);
  fixture.global(false);
  fixture.global(true);
  fixture.local(true,false);
  fixture.local(false,false);
  fixture.local(false,true);
  fixture.local(true,true);
  rclcpp::shutdown();
}
