#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "mjnav_core/base_global_planner.hpp"

namespace mjnav_planners {

/**
 * @brief Textbook 8-connected 2D A* global planner with circular obstacle inflation
 *        and strict no-corner-cutting diagonal transitions.
 */
class AStarPlanner final : public mjnav_core::BaseGlobalPlanner<AStarPlanner> {
 public:
  explicit AStarPlanner(double inflation_radius_m = 0.20);

  std::string nameImpl() const;

  void setMapImpl(const mjnav_core::GridMapView& map);

  bool planImpl(const mjnav_core::Pose2D& start,
                const mjnav_core::Pose2D& goal,
                std::vector<mjnav_core::Pose2D>& out_path,
                mjnav_core::PlanMetrics* metrics = nullptr);

 private:
  bool isInflatedOccupied(int gx, int gy) const noexcept;
  double octileHeuristicM(int x1, int y1, int x2, int y2) const noexcept;

  double inflation_radius_m_{0.20};
  mjnav_core::GridMapView map_;
  std::vector<uint8_t> inflated_occ_;
};

}  // namespace mjnav_planners
