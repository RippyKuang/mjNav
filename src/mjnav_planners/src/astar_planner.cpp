#include "mjnav_planners/astar_planner.hpp"

#include <algorithm>
#include <chrono>
#include <functional>
#include <limits>
#include <queue>

namespace mjnav_planners
{

  namespace
  {

    double elapsedMs(std::chrono::steady_clock::time_point t0) noexcept
    {
      return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    }

  } // namespace

  AStarPlanner::AStarPlanner(double inflation_radius_m)
      : inflation_radius_m_(inflation_radius_m < 0.0 ? 0.0 : inflation_radius_m) {}

  std::string AStarPlanner::nameImpl() const { return "Naive_AStar_2D"; }

  void AStarPlanner::setMapImpl(const mjnav_core::GridMapView &map)
  {
    grid_.setMap(map, inflation_radius_m_);
  }

  bool AStarPlanner::planImpl(const mjnav_core::Pose2D &start,
                              const mjnav_core::Pose2D &goal,
                              std::vector<mjnav_core::Pose2D> &out_path,
                              mjnav_core::PlanMetrics *metrics)
  {
    const auto t0 = std::chrono::steady_clock::now();
    out_path.clear();
    if (metrics)
      *metrics = mjnav_core::PlanMetrics{};

    uint64_t expanded = 0;
    const auto finish = [&](bool success, double length = 0.0)
    {
      if (metrics)
      {
        metrics->compute_time_ms = elapsedMs(t0);
        metrics->expanded_nodes = expanded;
        metrics->path_length = length;
        metrics->success = success;
      }
      return success;
    };

    const auto &map = grid_.map();
    if (grid_.size() == 0 || !detail::isFinitePose(start) || !detail::isFinitePose(goal))
    {
      return finish(false);
    }

    int sx = 0, sy = 0, gx = 0, gy = 0;
    if (!map.worldToGrid(start.x, start.y, sx, sy) ||
        !map.worldToGrid(goal.x, goal.y, gx, gy))
    {
      return finish(false);
    }
    if (!grid_.isFree(sx, sy) || !grid_.isFree(gx, gy))
    {
      return finish(false);
    }

    const int W = map.width;
    const int H = map.height;
    const int N = W * H;
    const int start_idx = sy * W + sx;
    const int goal_idx = gy * W + gx;

    if (start_idx == goal_idx)
    {
      expanded = 1;
      return finish(true, detail::sameCellPath(start, goal, out_path));
    }

    constexpr double kInf = std::numeric_limits<double>::infinity();
    std::vector<double> g_score(static_cast<size_t>(N), kInf);
    std::vector<int> parent(static_cast<size_t>(N), -1);
    std::vector<uint8_t> closed(static_cast<size_t>(N), 0);

    struct OpenNode
    {
      double f{0.0};
      double g{0.0};
      int idx{0};
      bool operator>(const OpenNode &o) const noexcept
      {
        if (f != o.f)
          return f > o.f;
        return g < o.g; // Tie-break toward lower remaining heuristic h.
      }
    };

    std::priority_queue<OpenNode, std::vector<OpenNode>, std::greater<OpenNode>> open;
    g_score[static_cast<size_t>(start_idx)] = 0.0;
    open.push({detail::octileDistance(sx, sy, gx, gy), 0.0, start_idx});

    static constexpr int kDx[8] = {1, -1, 0, 0, 1, 1, -1, -1};
    static constexpr int kDy[8] = {0, 0, 1, -1, 1, -1, 1, -1};
    // Search costs are in cells; finishPath reports the actual length in metres.
    static constexpr double step_cost[8] = {
        1.0,
        1.0,
        1.0,
        1.0,
        detail::kSqrt2,
        detail::kSqrt2,
        detail::kSqrt2,
        detail::kSqrt2,
    };

    bool found = false;

    while (!open.empty())
    {
      const OpenNode cur = open.top();
      open.pop();

      const int u = cur.idx;
      if (closed[static_cast<size_t>(u)])
        continue;
      closed[static_cast<size_t>(u)] = 1;
      ++expanded;

      if (u == goal_idx)
      {
        found = true;
        break;
      }

      const int ux = u % W;
      const int uy = u / W;

      for (int dir = 0; dir < 8; ++dir)
      {
        if (!grid_.canStep(ux, uy, kDx[dir], kDy[dir]))
          continue;
        const int vx = ux + kDx[dir];
        const int vy = uy + kDy[dir];

        const int v = vy * W + vx;
        if (closed[static_cast<size_t>(v)])
          continue;

        const double ng = cur.g + step_cost[dir];
        if (ng < g_score[static_cast<size_t>(v)])
        {
          g_score[static_cast<size_t>(v)] = ng;
          parent[static_cast<size_t>(v)] = u;
          const double nf = ng + detail::octileDistance(vx, vy, gx, gy);
          open.push({nf, ng, v});
        }
      }
    }

    if (!found)
    {
      return finish(false);
    }

    // Reconstruct path from goal back to start.
    std::vector<int> rev_indices;
    for (int cur = goal_idx; cur != -1; cur = parent[static_cast<size_t>(cur)])
    {
      rev_indices.push_back(cur);
    }
    std::reverse(rev_indices.begin(), rev_indices.end());

    out_path.reserve(rev_indices.size());
    for (int idx : rev_indices)
    {
      const int cx = idx % W;
      const int cy = idx / W;
      mjnav_core::Pose2D p;
      map.gridToWorld(cx, cy, p.x, p.y);
      out_path.push_back(p);
    }

    return finish(true, detail::finishPath(start, goal, out_path));
  }

} // namespace mjnav_planners
