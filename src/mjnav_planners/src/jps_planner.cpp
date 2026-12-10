#include "mjnav_planners/jps_planner.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <utility>

namespace mjnav_planners
{

  JpsPlanner::JpsPlanner(double inflation_radius_m)
      : inflation_radius_m_(inflation_radius_m < 0.0 ? 0.0 : inflation_radius_m) {}

  std::string JpsPlanner::nameImpl() const { return "JPS_2D_NoCornerCut"; }

  void JpsPlanner::setMapImpl(const mjnav_core::GridMapView &map)
  {
    grid_.setMap(map, inflation_radius_m_);
    nodes_.assign(grid_.size(), Node{});
    open_buffer_.clear();
    open_buffer_.reserve(nodes_.size());
    search_id_ = 0;
  }

  bool JpsPlanner::planImpl(const mjnav_core::Pose2D &start,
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
        metrics->compute_time_ms =
            std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
        metrics->expanded_nodes = expanded;
        metrics->path_length = length;
        metrics->success = success;
      }
      return success;
    };

    const auto &map = grid_.map();
    if (nodes_.empty() || !detail::isFinitePose(start) || !detail::isFinitePose(goal))
    {
      return finish(false);
    }

    int sx = 0, sy = 0, gx = 0, gy = 0;
    if (!map.worldToGrid(start.x, start.y, sx, sy) ||
        !map.worldToGrid(goal.x, goal.y, gx, gy) ||
        !grid_.isFree(sx, sy) || !grid_.isFree(gx, gy))
    {
      return finish(false);
    }

    const int w = map.width;
    const int start_idx = sy * w + sx;
    const int goal_idx = gy * w + gx;
    if (start_idx == goal_idx)
    {
      expanded = 1;
      return finish(true, detail::sameCellPath(start, goal, out_path));
    }

    // Lazy reset: only nodes reached by this query need initialization. Handle
    // the rare generation-counter wraparound before reusing an old search ID.
    if (++search_id_ == 0)
    {
      for (auto &node : nodes_)
        node.search_id = 0;
      search_id_ = 1;
    }
    open_buffer_.clear();
    goal_x_ = gx;
    goal_y_ = gy;
    touchNode(start_idx).g = 0.0;
    pushOrDecrease(start_idx);

    while (!open_buffer_.empty())
    {
      const int u = popOpen();
      Node &cur = nodes_[static_cast<std::size_t>(u)];
      cur.closed = true;
      ++expanded;

      if (u == goal_idx)
      {
        reconstructPath(goal_idx, out_path);
        return finish(true, detail::finishPath(start, goal, out_path));
      }

      const int ux = u % w;
      const int uy = u / w;
      int dirs_x[8], dirs_y[8];
      const int count = getPrunedDirections(ux, uy, cur.dir_x, cur.dir_y, dirs_x, dirs_y);
      for (int i = 0; i < count; ++i)
      {
        int vx = 0, vy = 0;
        if (!jump(ux, uy, dirs_x[i], dirs_y[i], vx, vy))
          continue;

        const int v = vy * w + vx;
        Node &next = touchNode(v);
        if (next.closed)
          continue;

        const double ng = cur.g + octileHeuristic(ux, uy, vx, vy);
        if (ng < next.g)
        {
          next.g = ng;
          next.parent = u;
          next.dir_x = static_cast<int8_t>(dirs_x[i]);
          next.dir_y = static_cast<int8_t>(dirs_y[i]);
          pushOrDecrease(v);
        }
      }
    }

    return finish(false);
  }

  double JpsPlanner::octileHeuristic(int x1, int y1, int x2, int y2) const noexcept
  {
    return detail::octileDistance(x1, y1, x2, y2);
  }

  bool JpsPlanner::isForcedSide(int x, int y, int dx, int dy, int sx, int sy) const noexcept
  {
    // After a cardinal step, the side cell is forced when a blocked cell beside
    // the predecessor prevents reaching that side by an earlier diagonal move.
    return grid_.isFree(x + sx, y + sy) &&
           !grid_.isFree(x - dx + sx, y - dy + sy);
  }

  int JpsPlanner::getPrunedDirections(
      int x, int y, int dx, int dy, int *out_dx, int *out_dy) const noexcept
  {
    int count = 0;
    const auto add = [&](int nx, int ny)
    {
      if (grid_.canStep(x, y, nx, ny))
      {
        out_dx[count] = nx;
        out_dy[count] = ny;
        ++count;
      }
    };

    if (dx == 0 && dy == 0)
    {
      // The start has no predecessor; every legal direction is natural.
      for (int ny = -1; ny <= 1; ++ny)
      {
        for (int nx = -1; nx <= 1; ++nx)
          add(nx, ny);
      }
    }
    else if (dx != 0 && dy != 0)
    {
      // Diagonal moves have only natural neighbors with strict corner rules.
      add(dx, dy);
      add(dx, 0);
      add(0, dy);
    }
    else
    {
      add(dx, dy);
      // A forced side permits both the perpendicular move and (when legal) the
      // forward diagonal. Merely adding the diagonal would lose reachable paths.
      for (int side : {-1, 1})
      {
        const int sx = -dy * side;
        const int sy = dx * side;
        if (isForcedSide(x, y, dx, dy, sx, sy))
        {
          add(sx, sy);
          add(dx + sx, dy + sy);
        }
      }
    }
    return count;
  }

  bool JpsPlanner::jump(int x, int y, int dx, int dy, int &out_x, int &out_y) const noexcept
  {
    while (grid_.canStep(x, y, dx, dy))
    {
      x += dx;
      y += dy;

      bool is_jump_point = x == goal_x_ && y == goal_y_;
      if (!is_jump_point)
      {
        if (dx != 0 && dy != 0)
        {
          // A diagonal ray must stop if either of its cardinal projections can
          // reach a jump point (or the goal). The probes themselves are iterative.
          int probe_x = 0, probe_y = 0;
          is_jump_point = jump(x, y, dx, 0, probe_x, probe_y) ||
                          jump(x, y, 0, dy, probe_x, probe_y);
        }
        else
        {
          is_jump_point = isForcedSide(x, y, dx, dy, -dy, dx) ||
                          isForcedSide(x, y, dx, dy, dy, -dx);
        }
      }

      if (is_jump_point)
      {
        out_x = x;
        out_y = y;
        return true;
      }
    }
    return false;
  }

  JpsPlanner::Node &JpsPlanner::touchNode(int idx) noexcept
  {
    Node &node = nodes_[static_cast<std::size_t>(idx)];
    if (node.search_id != search_id_)
    {
      node = Node{};
      node.search_id = search_id_;
      const int w = grid_.map().width;
      node.h = octileHeuristic(idx % w, idx / w, goal_x_, goal_y_);
    }
    return node;
  }

  bool JpsPlanner::higherPriority(int lhs, int rhs) const noexcept
  {
    const Node &a = nodes_[static_cast<std::size_t>(lhs)];
    const Node &b = nodes_[static_cast<std::size_t>(rhs)];
    const double af = a.g + a.h;
    const double bf = b.g + b.h;
    if (af != bf)
      return af < bf;
    if (a.h != b.h)
      return a.h < b.h;
    return lhs < rhs;
  }

  void JpsPlanner::swapHeapEntries(std::size_t a, std::size_t b) noexcept
  {
    std::swap(open_buffer_[a], open_buffer_[b]);
    nodes_[static_cast<std::size_t>(open_buffer_[a])].heap_pos = static_cast<int>(a);
    nodes_[static_cast<std::size_t>(open_buffer_[b])].heap_pos = static_cast<int>(b);
  }

  void JpsPlanner::pushOrDecrease(int idx)
  {
    Node &node = nodes_[static_cast<std::size_t>(idx)];
    if (node.heap_pos < 0)
    {
      node.heap_pos = static_cast<int>(open_buffer_.size());
      open_buffer_.push_back(idx);
    }
    std::size_t pos = static_cast<std::size_t>(node.heap_pos);
    while (pos > 0)
    {
      const std::size_t parent = (pos - 1) / 2;
      if (!higherPriority(open_buffer_[pos], open_buffer_[parent]))
        break;
      swapHeapEntries(pos, parent);
      pos = parent;
    }
  }

  int JpsPlanner::popOpen() noexcept
  {
    const int result = open_buffer_.front();
    const int last = open_buffer_.back();
    open_buffer_.pop_back();
    nodes_[static_cast<std::size_t>(result)].heap_pos = -1;

    if (!open_buffer_.empty())
    {
      open_buffer_.front() = last;
      nodes_[static_cast<std::size_t>(last)].heap_pos = 0;
      std::size_t pos = 0;
      while (pos < open_buffer_.size() / 2)
      {
        std::size_t child = 2 * pos + 1;
        if (child + 1 < open_buffer_.size() &&
            higherPriority(open_buffer_[child + 1], open_buffer_[child]))
        {
          ++child;
        }
        if (!higherPriority(open_buffer_[child], open_buffer_[pos]))
          break;
        swapHeapEntries(pos, child);
        pos = child;
      }
    }
    return result;
  }

  void JpsPlanner::reconstructPath(int goal_idx,
                                   std::vector<mjnav_core::Pose2D> &out_path) const
  {
    const auto &map = grid_.map();
    const int w = map.width;

    // Count dense cells first so only the caller's output vector may allocate.
    std::size_t cells = 1;
    for (int idx = goal_idx; nodes_[static_cast<std::size_t>(idx)].parent >= 0;)
    {
      const int parent = nodes_[static_cast<std::size_t>(idx)].parent;
      cells += static_cast<std::size_t>(std::max(std::abs(idx % w - parent % w),
                                                 std::abs(idx / w - parent / w)));
      idx = parent;
    }
    out_path.reserve(cells);

    const auto append = [&](int x, int y)
    {
      mjnav_core::Pose2D pose;
      map.gridToWorld(x, y, pose.x, pose.y);
      out_path.push_back(pose);
    };

    int x = goal_idx % w;
    int y = goal_idx / w;
    append(x, y);
    for (int idx = goal_idx; nodes_[static_cast<std::size_t>(idx)].parent >= 0;)
    {
      const Node &node = nodes_[static_cast<std::size_t>(idx)];
      const int parent = node.parent;
      const int px = parent % w;
      const int py = parent / w;
      // Expand every jump segment into adjacent cells, retaining the exact
      // no-corner-cutting path for downstream trajectory optimizers.
      while (x != px || y != py)
      {
        x -= node.dir_x;
        y -= node.dir_y;
        append(x, y);
      }
      idx = parent;
    }
    std::reverse(out_path.begin(), out_path.end());
  }

} // namespace mjnav_planners
