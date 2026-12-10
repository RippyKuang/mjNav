#pragma once

#include <cstddef>
#include <cstdint>
#include <limits>
#include <string>
#include <vector>

#include "mjnav_core/base_global_planner.hpp"
#include "mjnav_planners/detail/grid_search_utils.hpp"

namespace mjnav_planners
{

  // 8-connected Jump Point Search with circular inflation and no corner cutting.
  // Search scratch memory is allocated on setMap(); the caller may reserve its
  // output vector once to avoid allocations when reconstructing dense paths.
  class JpsPlanner final : public mjnav_core::BaseGlobalPlanner<JpsPlanner>
  {
  public:
    explicit JpsPlanner(double inflation_radius_m = 0.20);

    std::string nameImpl() const;

    void setMapImpl(const mjnav_core::GridMapView &map);

    bool planImpl(const mjnav_core::Pose2D &start,
                  const mjnav_core::Pose2D &goal,
                  std::vector<mjnav_core::Pose2D> &out_path,
                  mjnav_core::PlanMetrics *metrics = nullptr);

  private:
    struct Node
    {
      double g{std::numeric_limits<double>::infinity()};
      double h{0.0};
      int parent{-1};
      int heap_pos{-1};
      uint32_t search_id{0};
      int8_t dir_x{0};
      int8_t dir_y{0};
      bool closed{false};
    };

    // Octile distance in grid cells.
    double octileHeuristic(int x1, int y1, int x2, int y2) const noexcept;

    // Natural and forced neighbors under strict no-corner-cutting.
    int getPrunedDirections(int x, int y, int dx, int dy, int *out_dx, int *out_dy) const noexcept;
    bool isForcedSide(int x, int y, int dx, int dy, int sx, int sy) const noexcept;

    // Iterative rays with cardinal probes from diagonal rays (bounded recursion depth).
    bool jump(int x, int y, int dx, int dy, int &out_x, int &out_y) const noexcept;

    Node &touchNode(int idx) noexcept;
    bool higherPriority(int lhs, int rhs) const noexcept;
    void swapHeapEntries(std::size_t a, std::size_t b) noexcept;
    void pushOrDecrease(int idx);
    int popOpen() noexcept;
    void reconstructPath(int goal_idx, std::vector<mjnav_core::Pose2D> &out_path) const;

    double inflation_radius_m_{0.20};
    detail::InflatedGrid grid_;
    std::vector<Node> nodes_;
    // Indexed binary min-heap: at most one entry per cell (no duplicate heap growth).
    std::vector<int> open_buffer_;
    uint32_t search_id_{0};
    int goal_x_{0};
    int goal_y_{0};
  };

} // namespace mjnav_planners
