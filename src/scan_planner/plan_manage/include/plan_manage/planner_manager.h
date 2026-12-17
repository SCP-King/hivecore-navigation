#ifndef _PLANNER_MANAGER_H_
#define _PLANNER_MANAGER_H_

#include <stdlib.h>

#include <bspline_opt/bspline_optimizer.h>
#include <bspline_opt/uniform_bspline.h>
#include <path_searching/planner_policies.hpp>
#include <plan_env/grid_map.h>
#include <plan_manage/plan_container.hpp>
#include <rclcpp/rclcpp.hpp>
#include <traj_utils/planning_visualization.h>

namespace scan_planner
{

  using GlobalSegmentCheck = std::function<bool(const Eigen::Vector3d&, const Eigen::Vector3d&)>;

  // Fast Planner Manager
  // Key algorithms of mapping and planning are called

  struct FailureMemoryPoint
  {
    Eigen::Vector2d xy{Eigen::Vector2d::Zero()};
    Eigen::Vector2d direction{Eigen::Vector2d::UnitX()};
    double stamp_s{0.0};
    int hits{0};
  };

  class SCANPlannerManager
  {
    // SECTION stable
  public:
    SCANPlannerManager();
    ~SCANPlannerManager();

    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    /* main planning interface */
    bool reboundReplan(Eigen::Vector3d start_pt, Eigen::Vector3d start_vel, Eigen::Vector3d start_acc,
                       Eigen::Vector3d end_pt, Eigen::Vector3d end_vel, bool flag_polyInit, bool flag_randomPolyTraj);
    bool EmergencyStop(Eigen::Vector3d stop_pos);
    bool planGlobalTraj(const Eigen::Vector3d &start_pos, const Eigen::Vector3d &start_vel, const Eigen::Vector3d &start_acc,
                        const Eigen::Vector3d &end_pos, const Eigen::Vector3d &end_vel, const Eigen::Vector3d &end_acc);
    bool planGlobalTrajWaypoints(const Eigen::Vector3d &start_pos, const Eigen::Vector3d &start_vel, const Eigen::Vector3d &start_acc,
                                 const std::vector<Eigen::Vector3d> &waypoints, const Eigen::Vector3d &end_vel, const Eigen::Vector3d &end_acc);
    // Read-only local-segment repair on the current planning grid (never mutates global_data_ or homotopy lock).
    bool smoothGlobalWaypoints(std::vector<Eigen::Vector3d>& waypoints, double* out_worst_radius = nullptr);
    std::vector<Eigen::Vector3d> searchGlobalSegment(const Eigen::Vector3d &from, const Eigen::Vector3d &to);

    void refreshSearchPreview(const Eigen::Vector3d &position);
    // Short-lived negative experience: a failed location raises A* cost for a
    // few seconds, and expires only after the robot has actually passed it
    // (or after the TTL). It is never inserted as a hard obstacle.
    void addFailureMemory(const Eigen::Vector3d &position, double yaw, double now_s);
    void updateFailureMemory(const Eigen::Vector3d &position, double now_s);
    void clearFailureMemory() { failure_memory_.clear(); }
    bool localPathClearsFailure(double radius_m = 0.30) const;
    bool validateLocalPathWithControllerModel() const;
    // Phase B: 4WS kinematic two-stage S-curve lattice local planner on the exact
    // shared controller SceneSnapshot (guaranteed 4WS-feasible and collision-free).
    bool planFourWsLatticeLocal(const Eigen::Vector3d &start_pt, double start_yaw,
                                const Eigen::Vector3d &local_target_pt,
                                const Eigen::Vector3d &local_target_vel);
    void forceOppositeLocalSide(double now_s) {
      const auto side = side_lock_.committed_side();
      if (side == path_searching::DetourSide::kLeft)
        side_lock_.force_side(path_searching::DetourSide::kRight, now_s);
      else if (side == path_searching::DetourSide::kRight)
        side_lock_.force_side(path_searching::DetourSide::kLeft, now_s);
      else
        side_lock_.force_side(path_searching::DetourSide::kLeft, now_s);
    }
    void resetHomotopyLock() { side_lock_.reset(); }
    void initPlanModules(rclcpp::Node *node, PlanningVisualization::Ptr vis = nullptr);

    std::string last_global_error_,last_local_error_;
    PlanParameters pp_;
    LocalTrajData local_data_;
    GlobalTrajData global_data_;
    GridMap::Ptr grid_map_;

  private:
    std::vector<FailureMemoryPoint> failure_memory_;
    static constexpr double failure_ttl_s_ = 12.0;
    static constexpr double failure_radius_m_ = 0.80;
    static constexpr double failure_pass_m_ = 1.20;
    rclcpp::Node *node_{nullptr};
    rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr search_grid_pub_;
    double last_preview_s_{-1.};
    std::vector<Eigen::Vector3d> searchGlobal(const Eigen::Vector3d&, const Eigen::Vector3d&,
        GlobalSegmentCheck*, bool preview, const std::vector<Eigen::Vector3d>* corridor = nullptr);
    /* main planning algorithms & modules */
    PlanningVisualization::Ptr visualization_;

    BsplineOptimizer::Ptr bspline_optimizer_rebound_;
    path_searching::HomotopySideLock side_lock_;

    int continuous_failures_count_{0};

    void updateTrajInfo(const UniformBspline &position_traj, const rclcpp::Time time_now);
    bool checkDynamicFeasibility(UniformBspline position_traj);

    void reparamBspline(UniformBspline &bspline, vector<Eigen::Vector3d> &start_end_derivative, double ratio, Eigen::MatrixXd &ctrl_pts, double &dt,
                        double &time_inc);

    bool refineTrajAlgo(UniformBspline &traj, vector<Eigen::Vector3d> &start_end_derivative, double ratio, double &ts, Eigen::MatrixXd &optimal_control_points);

    // !SECTION stable

    // SECTION developing

  public:
    typedef unique_ptr<SCANPlannerManager> Ptr;

    // !SECTION
  };
} // namespace scan_planner

#endif
