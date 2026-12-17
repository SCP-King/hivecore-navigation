#ifndef _DYN_A_STAR_H_
#define _DYN_A_STAR_H_

#include <iostream>
#include <queue>
#include <utility>
#include <vector>
#include <Eigen/Eigen>
#include <rclcpp/rclcpp.hpp>
#include <plan_env/grid_map.h>
#include <path_searching/planner_policies.hpp>

constexpr double inf = 1e9;
struct GridNode;
typedef GridNode *GridNodePtr;

enum ASTAR_RET
{
	SUCCESS,
	INIT_ERR,
	SEARCH_ERR
};

struct GridNode
{
	enum enum_state
	{
		OPENSET = 1,
		CLOSEDSET = 2,
		UNDEFINED = 3
	};

	int rounds{0}; // Distinguish every call
	enum enum_state state{UNDEFINED};
	Eigen::Vector3i index{Eigen::Vector3i::Zero()};

	double gScore{inf}, fScore{inf};
	GridNodePtr cameFrom{nullptr};
};

class AStar
{
private:
	using HeapEntry = std::pair<double, GridNodePtr>;
	struct HeapComparator
	{
		bool operator()(const HeapEntry &a, const HeapEntry &b) const
		{
			return a.first > b.first;
		}
	};

	GridMap::Ptr grid_map_;

	double getDiagHeu(GridNodePtr node1, GridNodePtr node2);
	double getManhHeu(GridNodePtr node1, GridNodePtr node2);
	double getEuclHeu(GridNodePtr node1, GridNodePtr node2);
	inline double getHeu(GridNodePtr node1, GridNodePtr node2);

	bool ConvertToIndexAndAdjustStartEndPoints(const Eigen::Vector3d start_pt, const Eigen::Vector3d end_pt,
	                                           Eigen::Vector3i &start_idx, Eigen::Vector3i &end_idx);

	inline Eigen::Vector3d Index2Coord(const Eigen::Vector3i &index) const;
	inline bool Coord2Index(const Eigen::Vector3d &pt, Eigen::Vector3i &idx) const;
	inline GridNodePtr nodeAt(int ix, int iy) { return &node_pool_[static_cast<size_t>(iy) * POOL_SIZE_(0) + ix]; }

	double extra_margin_{0.};
	inline int checkOccupancy(const Eigen::Vector3d &pos, const double yaw)
	{
		return grid_map_->getInflateOccupancyWithExtraMargin(pos, yaw, extra_margin_);
	}

	std::vector<GridNodePtr> retrievePath(GridNodePtr current);

	double step_size_{0.05}, inv_step_size_{20.0};
	Eigen::Vector3d center_{Eigen::Vector3d::Zero()};
	Eigen::Vector3i CENTER_IDX_{Eigen::Vector3i::Zero()}, POOL_SIZE_{Eigen::Vector3i::Zero()};
	// Weighted A* (w = 1.30): 3x-5x fewer expansions in cluttered dynamic scenes.
	double heuristic_weight_{1.30};

	// Pure policies for narrow-space start escape, side commitment, and 35ms budget.
	path_searching::StartEscapePolicy start_escape_policy_{};
	path_searching::HomotopySideLock side_penalty_helper_{};
	path_searching::SearchBudgetGuard budget_guard_{35.0, 6000, 32};
	int preferred_side_{0};
	bool last_start_escaped_{false};
	Eigen::Vector3d original_start_pt_{Eigen::Vector3d::Zero()};

	std::vector<GridNodePtr> gridPath_;
	// Flat 2D contiguous pool (replaces 100x100x100 3D heap-allocated pointer array).
	std::vector<GridNode> node_pool_;
	std::priority_queue<HeapEntry, std::vector<HeapEntry>, HeapComparator> openSet_;

	int rounds_{0};

public:
	typedef std::shared_ptr<AStar> Ptr;

	AStar() = default;
	~AStar() = default;

	void initGridMap(GridMap::Ptr occ_map, const Eigen::Vector3i pool_size);
	void setPreferredSide(int side) { preferred_side_ = side; }
	int preferredSide() const { return preferred_side_; }
	bool lastStartEscaped() const { return last_start_escaped_; }

	ASTAR_RET AstarSearch(const double step_size, Eigen::Vector3d start_pt, Eigen::Vector3d end_pt, double extra_margin = 0.);

	std::vector<Eigen::Vector3d> getPath();
};

inline double AStar::getHeu(GridNodePtr node1, GridNodePtr node2)
{
	return heuristic_weight_ * getDiagHeu(node1, node2);
}

inline Eigen::Vector3d AStar::Index2Coord(const Eigen::Vector3i &index) const
{
	return ((index - CENTER_IDX_).cast<double>() * step_size_) + center_;
}

inline bool AStar::Coord2Index(const Eigen::Vector3d &pt, Eigen::Vector3i &idx) const
{
	idx = ((pt - center_) * inv_step_size_ + Eigen::Vector3d(0.5, 0.5, 0.5)).cast<int>() + CENTER_IDX_;

	if (idx(0) < 0 || idx(0) >= POOL_SIZE_(0) || idx(1) < 0 || idx(1) >= POOL_SIZE_(1) ||
	    idx(2) < 0 || idx(2) >= POOL_SIZE_(2))
	{
		RCLCPP_ERROR(rclcpp::get_logger("path_searching"),
		             "Ran out of pool, index=%d %d %d", idx(0), idx(1), idx(2));
		return false;
	}

	return true;
}

#endif
