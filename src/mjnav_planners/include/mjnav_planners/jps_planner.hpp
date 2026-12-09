#pragma once

#include <cstdint>
#include <limits>
#include <string>
#include <vector>

#include "mjnav_core/base_global_planner.hpp"

namespace mjnav_planners {

// Day 01 Hands-On Skeleton: 2D Jump Point Search (strict No-Corner-Cutting)
// Complete the // TODO blocks yourself and verify against A* on 500x500 & BARN maps!
class JpsPlanner final : public mjnav_core::BaseGlobalPlanner<JpsPlanner> {
 public:
  std::string nameImpl() const { return "JPS_2D_NoCornerCut"; }

  void setMapImpl(const mjnav_core::GridMapView& map) {
    map_ = map;
    // TODO(Day 01): Pre-allocate flat nodes_ pool (size = width * height)
    // and reserve open_buffer_ to ensure zero heap allocation inside plan().
  }

  bool planImpl(const mjnav_core::Pose2D& start,
                const mjnav_core::Pose2D& goal,
                std::vector<mjnav_core::Pose2D>& out_path,
                mjnav_core::PlanMetrics* metrics = nullptr) {
    out_path.clear();
    if (metrics) *metrics = mjnav_core::PlanMetrics{};

    int sx = 0, sy = 0, gx = 0, gy = 0;
    if (!map_.worldToGrid(start.x, start.y, sx, sy) ||
        !map_.worldToGrid(goal.x, goal.y, gx, gy)) {
      return false;
    }
    if (map_.isOccupied(sx, sy) || map_.isOccupied(gx, gy)) return false;

    goal_x_ = gx;
    goal_y_ = gy;

    // TODO(Day 01):
    // 1. Increment search_id_ for O(1) lazy node reset (no memset!).
    // 2. Push start node into Open List with Octile heuristic.
    // 3. Pop min-f node -> getPrunedDirections() -> jump() -> relax g & push.
    // 4. Backtrack parent chain into out_path and populate PlanMetrics.
    (void)start;
    (void)goal;
    return false;
  }

 private:
  struct Node {
    double g{std::numeric_limits<double>::infinity()};
    int parent{-1};
    uint32_t search_id{0};
    int8_t dir_x{0};
    int8_t dir_y{0};
    bool closed{false};
  };

  // TODO(Day 01): Implement Octile heuristic: max(|dx|,|dy|) + (sqrt(2)-1)*min(|dx|,|dy|)
  double octileHeuristic(int x1, int y1, int x2, int y2) const noexcept;

  // TODO(Day 01): Implement strict No-Corner-Cutting natural + forced neighbor directions
  // Hint: Under strict no-corner-cutting, diagonal moves have 0 forced neighbors,
  // while cardinal moves check (!free(x-dx, y+-1) && free(x, y+-1)).
  int getPrunedDirections(int x, int y, int dx, int dy, int* out_dx, int* out_dy) const noexcept;

  // TODO(Day 01): Implement iterative jump() (while loop for straight motion, recursive for diagonal)
  bool jump(int x, int y, int dx, int dy, int& out_x, int& out_y) const noexcept;

  mjnav_core::GridMapView map_;
  std::vector<Node> nodes_;
  uint32_t search_id_{0};
  int goal_x_{0};
  int goal_y_{0};
};

}  // namespace mjnav_planners
