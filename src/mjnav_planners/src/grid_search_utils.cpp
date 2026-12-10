#include "mjnav_planners/detail/grid_search_utils.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

namespace mjnav_planners::detail
{

  void InflatedGrid::setMap(const mjnav_core::GridMapView &map, double radius_m)
  {
    map_ = map;
    occupied_.clear();
    if (!map_.validGeometry() || map_.data == nullptr ||
        !std::isfinite(radius_m) || radius_m < 0.0 ||
        map_.width > std::numeric_limits<int>::max() / map_.height)
    {
      return;
    }

    const int w = map_.width;
    const int h = map_.height;
    const std::size_t total = static_cast<std::size_t>(w) * h;
    occupied_.assign(total, 0);

    // OccupancyGrid resolution is float32. Use a small tolerance in cell units
    // so e.g. 0.20 m includes four 0.05f m cells, just as for a double resolution.
    const double radius_cells = radius_m / map_.resolution;
    const double inclusive_radius = radius_cells +
                                    2.0 * std::numeric_limits<float>::epsilon() * std::max(1.0, radius_cells);

    if (inclusive_radius >= std::hypot(w - 1, h - 1))
    {
      bool has_obstacle = false;
      for (int y = 0; y < h && !has_obstacle; ++y)
      {
        for (int x = 0; x < w && !has_obstacle; ++x)
        {
          has_obstacle = map_.isOccupied(x, y);
        }
      }
      if (has_obstacle)
        std::fill(occupied_.begin(), occupied_.end(), 1);
      return;
    }

    const int rx = static_cast<int>(std::min<double>(w - 1, std::floor(inclusive_radius)));
    const int ry = static_cast<int>(std::min<double>(h - 1, std::floor(inclusive_radius)));
    std::vector<std::pair<int, int>> offsets;
    for (int dy = -ry; dy <= ry; ++dy)
    {
      for (int dx = -rx; dx <= rx; ++dx)
      {
        if (std::hypot(dx, dy) <= inclusive_radius)
          offsets.emplace_back(dx, dy);
      }
    }

    for (int y = 0; y < h; ++y)
    {
      for (int x = 0; x < w; ++x)
      {
        if (!map_.isOccupied(x, y))
          continue;
        for (const auto &[dx, dy] : offsets)
        {
          // Check offsets before adding, including for very large grids.
          if (dx >= -x && dx < w - x && dy >= -y && dy < h - y)
          {
            occupied_[static_cast<std::size_t>(y + dy) * w + (x + dx)] = 1;
          }
        }
      }
    }
  }

  bool InflatedGrid::isFree(int x, int y) const noexcept
  {
    return !occupied_.empty() && map_.inBounds(x, y) &&
           occupied_[static_cast<std::size_t>(y) * map_.width + x] == 0;
  }

  bool InflatedGrid::canStep(int x, int y, int dx, int dy) const noexcept
  {
    if ((dx == 0 && dy == 0) || !isFree(x + dx, y + dy))
      return false;
    // A diagonal is legal only if both orthogonal side cells are also free.
    return dx == 0 || dy == 0 || (isFree(x + dx, y) && isFree(x, y + dy));
  }

  double octileDistance(int x1, int y1, int x2, int y2) noexcept
  {
    const int adx = std::abs(x1 - x2);
    const int ady = std::abs(y1 - y2);
    return std::max(adx, ady) + (kSqrt2 - 1.0) * std::min(adx, ady);
  }

  bool isFinitePose(const mjnav_core::Pose2D &pose) noexcept
  {
    return std::isfinite(pose.x) && std::isfinite(pose.y) && std::isfinite(pose.theta);
  }

  double finishPath(const mjnav_core::Pose2D &start,
                    const mjnav_core::Pose2D &goal,
                    std::vector<mjnav_core::Pose2D> &path) noexcept
  {
    path.front().x = start.x;
    path.front().y = start.y;
    path.back().x = goal.x;
    path.back().y = goal.y;

    double length = 0.0;
    for (std::size_t i = 0; i + 1 < path.size(); ++i)
    {
      const double dx = path[i + 1].x - path[i].x;
      const double dy = path[i + 1].y - path[i].y;
      length += std::hypot(dx, dy);
      path[i].theta = std::atan2(dy, dx);
    }
    path.back().theta = goal.theta;
    return length;
  }

  double sameCellPath(const mjnav_core::Pose2D &start,
                      const mjnav_core::Pose2D &goal,
                      std::vector<mjnav_core::Pose2D> &path)
  {
    path.push_back(start);
    if (start.x != goal.x || start.y != goal.y)
      path.push_back(goal);
    return finishPath(start, goal, path);
  }

} // namespace mjnav_planners::detail
