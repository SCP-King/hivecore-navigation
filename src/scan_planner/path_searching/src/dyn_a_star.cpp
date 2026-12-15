#include "path_searching/dyn_a_star.h"

#include <algorithm>
#include <chrono>
#include <cmath>

using namespace std;
using namespace Eigen;

void AStar::initGridMap(GridMap::Ptr occ_map, const Eigen::Vector3i pool_size)
{
    POOL_SIZE_ = pool_size;
    CENTER_IDX_ = pool_size / 2;
    node_pool_.assign(static_cast<size_t>(POOL_SIZE_(0)) * static_cast<size_t>(POOL_SIZE_(1)), GridNode{});
    grid_map_ = occ_map;
}

double AStar::getDiagHeu(GridNodePtr node1, GridNodePtr node2)
{
    // 2D octile distance (ground robot moves on the local ground plane).
    const double dx = std::abs(node1->index(0) - node2->index(0));
    const double dy = std::abs(node1->index(1) - node2->index(1));
    return std::max(dx, dy) + (std::sqrt(2.0) - 1.0) * std::min(dx, dy);
}

double AStar::getManhHeu(GridNodePtr node1, GridNodePtr node2)
{
    const double dx = std::abs(node1->index(0) - node2->index(0));
    const double dy = std::abs(node1->index(1) - node2->index(1));
    return dx + dy;
}

double AStar::getEuclHeu(GridNodePtr node1, GridNodePtr node2)
{
    return (node2->index.head<2>() - node1->index.head<2>()).norm();
}

vector<GridNodePtr> AStar::retrievePath(GridNodePtr current)
{
    vector<GridNodePtr> path;
    path.reserve(128);
    path.push_back(current);

    while (current->cameFrom != nullptr)
    {
        current = current->cameFrom;
        path.push_back(current);
    }

    return path;
}

bool AStar::ConvertToIndexAndAdjustStartEndPoints(Vector3d start_pt, Vector3d end_pt,
                                                  Vector3i &start_idx, Vector3i &end_idx)
{
    last_start_escaped_ = false;
    original_start_pt_ = start_pt;

    if (!Coord2Index(start_pt, start_idx) || !Coord2Index(end_pt, end_idx))
        return false;

    const Eigen::Vector3d start_to_end = end_pt - start_pt;
    if (start_to_end.head<2>().norm() < 1e-4)
        return false;

    const double path_yaw = std::atan2(start_to_end(1), start_to_end(0));
    // Physical robot sits at its real body yaw, not the arbitrary chord yaw!
    const double start_yaw = grid_map_->getBodyYaw();

    // 1. Start escape: 360-degree clearance-seeking BFS instead of backing straight into a wall.
    const int start_z = start_idx(2);
    auto start_occ_fn = [&](int gx, int gy) -> int {
        const Eigen::Vector3d p = Index2Coord(Eigen::Vector3i(gx, gy, start_z));
        int occ = checkOccupancy(p, start_yaw);
        if (occ != 0) occ = checkOccupancy(p, path_yaw);
        return occ;
    };

    path_searching::StartEscapePolicy start_policy = start_escape_policy_;
    start_policy.max_escape_cells = std::max(4, std::min(14, static_cast<int>(std::ceil(0.55 * inv_step_size_))));
    const auto start_esc = start_policy.find_escape_cell(
        start_idx(0), start_idx(1), end_idx(0), end_idx(1),
        1, POOL_SIZE_(0) - 2, 1, POOL_SIZE_(1) - 2, start_occ_fn);

    if (!start_esc.found)
    {
        const auto p = Index2Coord(start_idx);
        const auto blocker = grid_map_->envelopeBlocker(p, start_yaw);
        static rclcpp::Clock start_warn_clock(RCL_STEADY_TIME);
        RCLCPP_WARN_THROTTLE(
            rclcpp::get_logger("path_searching"), start_warn_clock, 1000,
            "[Astar] start trapped within 0.55m at (%.3f,%.3f,%.3f) yaw=%.2f blocker=%s@(%.2f,%.2f,%.2f)",
            p.x(), p.y(), p.z(), start_yaw, blocker.code.c_str(), blocker.x, blocker.y, blocker.z);
        return false;
    }
    if (start_esc.escaped)
    {
        last_start_escaped_ = true;
        start_idx(0) = start_esc.gx;
        start_idx(1) = start_esc.gy;
    }

    // 2. Local target escape: pull slightly clipped local goal into nearest free cell (<= 0.40 m).
    const int end_z = end_idx(2);
    auto end_occ_fn = [&](int gx, int gy) -> int {
        const Eigen::Vector3d p = Index2Coord(Eigen::Vector3i(gx, gy, end_z));
        return checkOccupancy(p, path_yaw);
    };
    path_searching::StartEscapePolicy end_policy = start_escape_policy_;
    end_policy.max_escape_cells = std::max(3, std::min(10, static_cast<int>(std::ceil(0.40 * inv_step_size_))));
    const auto end_esc = end_policy.find_escape_cell(
        end_idx(0), end_idx(1), start_idx(0), start_idx(1),
        1, POOL_SIZE_(0) - 2, 1, POOL_SIZE_(1) - 2, end_occ_fn);

    if (!end_esc.found)
    {
        return false;
    }
    end_idx(0) = end_esc.gx;
    end_idx(1) = end_esc.gy;

    return true;
}

ASTAR_RET AStar::AstarSearch(const double step_size, Vector3d start_pt, Vector3d end_pt, double extra_margin)
{
    extra_margin_ = extra_margin;
    auto budget = budget_guard_;
    if (extra_margin > 0.) {
        budget.max_time_ms = std::min(10., budget.max_time_ms);
        budget.check_stride = 4;
    }
    const auto time_1 = std::chrono::steady_clock::now();
    ++rounds_;

    step_size_ = step_size;
    inv_step_size_ = 1.0 / step_size;
    center_ = (start_pt + end_pt) / 2.0;

    Vector3i start_idx, end_idx;
    if (!ConvertToIndexAndAdjustStartEndPoints(start_pt, end_pt, start_idx, end_idx))
    {
        return ASTAR_RET::INIT_ERR;
    }

    const Eigen::Vector3d search_start = Index2Coord(start_idx);
    const Eigen::Vector3d search_end = Index2Coord(end_idx);
    const Eigen::Vector2d search_start_xy = search_start.head<2>();
    const Eigen::Vector2d search_xy_delta = search_end.head<2>() - search_start_xy;
    const double search_xy_len2 = search_xy_delta.squaredNorm();

    auto interpolateZIndexOnSearchPlane = [&](const int x_idx, const int y_idx) -> int {
        if (search_xy_len2 < 1e-8)
            return start_idx(2);

        const Eigen::Vector2d sample_xy = Index2Coord(Eigen::Vector3i(x_idx, y_idx, start_idx(2))).head<2>();
        double ratio = (sample_xy - search_start_xy).dot(search_xy_delta) / search_xy_len2;
        ratio = std::clamp(ratio, 0.0, 1.0);
        const double z = search_start(2) + ratio * (search_end(2) - search_start(2));
        return static_cast<int>((z - center_(2)) * inv_step_size_ + 0.5) + CENTER_IDX_(2);
    };

    GridNodePtr startPtr = nodeAt(start_idx(0), start_idx(1));
    GridNodePtr endPtr = nodeAt(end_idx(0), end_idx(1));

    std::priority_queue<HeapEntry, std::vector<HeapEntry>, HeapComparator> empty;
    openSet_.swap(empty);

    endPtr->index = end_idx;

    startPtr->index = start_idx;
    startPtr->rounds = rounds_;
    startPtr->gScore = 0.0;
    startPtr->fScore = getHeu(startPtr, endPtr);
    startPtr->state = GridNode::OPENSET;
    startPtr->cameFrom = nullptr;
    openSet_.push({startPtr->fScore, startPtr});

    int num_iter = 0;
    while (!openSet_.empty())
    {
        const auto top = openSet_.top();
        openSet_.pop();
        GridNodePtr current = top.second;

        // Skip stale duplicate heap entries (maintains strict priority queue invariant).
        if (current->state == GridNode::CLOSEDSET)
            continue;

        ++num_iter;
        if (current->index(0) == end_idx(0) && current->index(1) == end_idx(1))
        {
            gridPath_ = retrievePath(current);
            return ASTAR_RET::SUCCESS;
        }
        current->state = GridNode::CLOSEDSET;

        if (budget.exhausted(num_iter, time_1))
        {
            static rclcpp::Clock budget_warn_clock(RCL_STEADY_TIME);
            RCLCPP_WARN_THROTTLE(
                rclcpp::get_logger("path_searching"), budget_warn_clock, 1000,
                "A-star search reached %.0fms/%d-node budget (iter=%d)",
                budget.max_time_ms, budget.max_expansions, num_iter);
            return ASTAR_RET::SEARCH_ERR;
        }

        const int cx = current->index(0);
        const int cy = current->index(1);

        for (int dx = -1; dx <= 1; ++dx)
        {
            for (int dy = -1; dy <= 1; ++dy)
            {
                if (dx == 0 && dy == 0)
                    continue;

                const int nx = cx + dx;
                const int ny = cy + dy;
                if (nx < 1 || nx >= POOL_SIZE_(0) - 1 || ny < 1 || ny >= POOL_SIZE_(1) - 1)
                    continue;

                GridNodePtr neighborPtr = nodeAt(nx, ny);
                const bool flag_explored = (neighborPtr->rounds == rounds_);
                if (flag_explored && neighborPtr->state == GridNode::CLOSEDSET)
                    continue;

                const int nz = interpolateZIndexOnSearchPlane(nx, ny);
                if (nz < 1 || nz >= POOL_SIZE_(2) - 1)
                    continue;

                const Eigen::Vector3i neighborIdx(nx, ny, nz);
                const Eigen::Vector3d neighbor_world = Index2Coord(neighborIdx);
                const double neighbor_yaw = std::atan2(static_cast<double>(dy), static_cast<double>(dx));

                if (checkOccupancy(neighbor_world, neighbor_yaw))
                {
                    // A different approach yaw may still fit the soft envelope.
                    if (extra_margin_ > 0.) continue;
                    neighborPtr->rounds = rounds_;
                    neighborPtr->state = GridNode::CLOSEDSET;
                    continue;
                }

                const double static_cost = (dx != 0 && dy != 0) ? std::sqrt(2.0) : 1.0;
                // Soft local clearance cost (no hard inflation increase):
                // probes 0.30 m and 0.60 m cardinal rings so local detours naturally
                // choose the wide-open side over a tight squeeze while keeping
                // single narrow corridors 100% passable along their centerline.
                int near_hits = 0;
                int mid_hits = 0;
                static constexpr double kProbeDirs[4][2] = {{1.0, 0.0}, {-1.0, 0.0}, {0.0, 1.0}, {0.0, -1.0}};
                // Soft search already enforces clearance at each expansion.
                if (extra_margin_ <= 0.) for (const auto& pd : kProbeDirs)
                {
                    if (checkOccupancy(Eigen::Vector3d(
                            neighbor_world.x() + pd[0] * 0.30,
                            neighbor_world.y() + pd[1] * 0.30,
                            neighbor_world.z()), neighbor_yaw))
                        ++near_hits;
                    if (checkOccupancy(Eigen::Vector3d(
                            neighbor_world.x() + pd[0] * 0.60,
                            neighbor_world.y() + pd[1] * 0.60,
                            neighbor_world.z()), neighbor_yaw))
                        ++mid_hits;
                }
                const double clearance_pen =
                    static_cost * std::min(2.8, 0.65 * near_hits + 0.20 * mid_hits);
                const double side_pen = side_penalty_helper_.edge_side_penalty_for_side(
                    preferred_side_, neighbor_world.x(), neighbor_world.y(),
                    search_start.x(), search_start.y(), search_end.x(), search_end.y(), static_cost);
                const double tentative_gScore = current->gScore + static_cost + clearance_pen + side_pen;

                if (!flag_explored)
                {
                    neighborPtr->index = neighborIdx;
                    neighborPtr->rounds = rounds_;
                    neighborPtr->state = GridNode::OPENSET;
                    neighborPtr->cameFrom = current;
                    neighborPtr->gScore = tentative_gScore;
                    neighborPtr->fScore = tentative_gScore + getHeu(neighborPtr, endPtr);
                    openSet_.push({neighborPtr->fScore, neighborPtr});
                }
                else if (tentative_gScore + 1e-9 < neighborPtr->gScore)
                {
                    neighborPtr->index = neighborIdx;
                    neighborPtr->cameFrom = current;
                    neighborPtr->gScore = tentative_gScore;
                    neighborPtr->fScore = tentative_gScore + getHeu(neighborPtr, endPtr);
                    openSet_.push({neighborPtr->fScore, neighborPtr});
                }
            }
        }
    }

    return ASTAR_RET::SEARCH_ERR;
}

vector<Vector3d> AStar::getPath()
{
    vector<Vector3d> path;
    path.reserve(gridPath_.size() + (last_start_escaped_ ? 1 : 0));

    for (auto ptr : gridPath_)
        path.push_back(Index2Coord(ptr->index));

    reverse(path.begin(), path.end());
    if (last_start_escaped_ && !path.empty() &&
        (path.front().head<2>() - original_start_pt_.head<2>()).norm() > 0.02)
    {
        path.insert(path.begin(), original_start_pt_);
    }
    return path;
}
