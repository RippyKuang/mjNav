#pragma once

#include <cstdint>
#include <limits>
#include <string>
#include <vector>

#include "mjnav_core/base_global_planner.hpp"

namespace mjnav_planners {

// Day 01 Hands-On Skeleton: 2D Jump Point Search (strict No-Corner-Cutting)
// Complete the // TODO blocks in src/jps_planner.cpp and verify against A* on 500x500 & BARN maps!
class JpsPlanner final : public mjnav_core::BaseGlobalPlanner<JpsPlanner> {
 public:
  std::string nameImpl() const;

  void setMapImpl(const mjnav_core::GridMapView& map);

  bool planImpl(const mjnav_core::Pose2D& start,
                const mjnav_core::Pose2D& goal,
                std::vector<mjnav_core::Pose2D>& out_path,
                mjnav_core::PlanMetrics* metrics = nullptr);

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
