#pragma once

#include <string>
#include <vector>

#include "mjnav_core/base_global_planner.hpp"
#include "mjnav_planners/detail/grid_search_utils.hpp"

namespace mjnav_planners
{

  /**
   * @brief Textbook 8-connected 2D A* global planner with circular obstacle inflation
   *        and strict no-corner-cutting diagonal transitions.
   */
  class AStarPlanner final : public mjnav_core::BaseGlobalPlanner<AStarPlanner>
  {
  public:
    explicit AStarPlanner(double inflation_radius_m = 0.20);

    std::string nameImpl() const;

    void setMapImpl(const mjnav_core::GridMapView &map);

    bool planImpl(const mjnav_core::Pose2D &start,
                  const mjnav_core::Pose2D &goal,
                  std::vector<mjnav_core::Pose2D> &out_path,
                  mjnav_core::PlanMetrics *metrics = nullptr);

  private:
    double inflation_radius_m_{0.20};
    detail::InflatedGrid grid_;
  };

} // namespace mjnav_planners
