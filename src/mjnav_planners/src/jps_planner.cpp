#include "mjnav_planners/jps_planner.hpp"

namespace mjnav_planners {

std::string JpsPlanner::nameImpl() const { return "JPS_2D_NoCornerCut"; }

void JpsPlanner::setMapImpl(const mjnav_core::GridMapView& map) {
  map_ = map;
  // TODO(Day 01): Pre-allocate flat nodes_ pool (size = width * height)
  // and reserve open_buffer_ to ensure zero heap allocation inside planImpl().
}

bool JpsPlanner::planImpl(const mjnav_core::Pose2D& start,
                          const mjnav_core::Pose2D& goal,
                          std::vector<mjnav_core::Pose2D>& out_path,
                          mjnav_core::PlanMetrics* metrics) {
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

double JpsPlanner::octileHeuristic(int x1, int y1, int x2, int y2) const noexcept {
  // TODO(Day 01): Implement Octile heuristic: max(|dx|,|dy|) + (sqrt(2)-1)*min(|dx|,|dy|)
  (void)x1;
  (void)y1;
  (void)x2;
  (void)y2;
  return 0.0;
}

int JpsPlanner::getPrunedDirections(
    int x, int y, int dx, int dy, int* out_dx, int* out_dy) const noexcept {
  // TODO(Day 01): Implement strict No-Corner-Cutting natural + forced neighbor directions
  (void)x;
  (void)y;
  (void)dx;
  (void)dy;
  (void)out_dx;
  (void)out_dy;
  return 0;
}

bool JpsPlanner::jump(int x, int y, int dx, int dy, int& out_x, int& out_y) const noexcept {
  // TODO(Day 01): Implement iterative jump() (while loop for straight motion, recursive for diagonal)
  (void)x;
  (void)y;
  (void)dx;
  (void)dy;
  (void)out_x;
  (void)out_y;
  return false;
}

}  // namespace mjnav_planners
