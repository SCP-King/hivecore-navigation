#pragma once

#include <initializer_list>
#include <tuple>

namespace scan_planner::detour
{
inline bool complete(double traveled, double departed, bool heading_clear, bool goal_clear,
                     double elapsed, bool final_handoff, double min_travel = 0.45, double min_depart = 0.55)
{
  return final_handoff || elapsed >= 14.0 ||
         (traveled >= min_travel && departed >= min_depart && heading_clear && goal_clear);
}

struct Clearance
{
  int near_free = 0;
  int far_free = 0;
};

inline double chooseSide(Clearance left, Clearance right, double heading_lateral, double hit_cross)
{
  auto score = [&](Clearance c, double side) {
    return std::make_tuple(c.near_free, c.far_free > 0, side * heading_lateral > 0.05,
                           side * hit_cross < -0.05, c.far_free);
  };
  return score(right, -1.) > score(left, 1.) ? -1. : 1.;
}

template <typename IsFree>
inline double lockedOffset(double side, double base, IsFree is_free)
{
  for (double scale : {0.50, 0.75, 1.0, 1.25}) {
    const double offset = side * base * scale;
    if (is_free(offset)) return offset;
  }
  return 0.;
}
}
