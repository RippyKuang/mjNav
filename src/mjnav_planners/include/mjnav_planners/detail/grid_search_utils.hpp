#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

#include "mjnav_core/pnc_types.hpp"

namespace mjnav_planners::detail
{

  inline constexpr double kSqrt2 = 1.4142135623730950488;

  // Both grid searches must operate on the same inflated map and movement rules.
  class InflatedGrid
  {
  public:
    void setMap(const mjnav_core::GridMapView &map, double radius_m);

    const mjnav_core::GridMapView &map() const noexcept { return map_; }
    std::size_t size() const noexcept { return occupied_.size(); }
    bool isFree(int x, int y) const noexcept;

    // The current cell is free and dx/dy are unit grid directions.
    bool canStep(int x, int y, int dx, int dy) const noexcept;

  private:
    mjnav_core::GridMapView map_;
    std::vector<uint8_t> occupied_;
  };

  double octileDistance(int x1, int y1, int x2, int y2) noexcept;
  bool isFinitePose(const mjnav_core::Pose2D &pose) noexcept;

  // Convert a dense cell path to an exact start/goal path with world-frame headings.
  // Returns the length in metres. The path must be nonempty.
  double finishPath(const mjnav_core::Pose2D &start,
                    const mjnav_core::Pose2D &goal,
                    std::vector<mjnav_core::Pose2D> &path) noexcept;
  double sameCellPath(const mjnav_core::Pose2D &start,
                      const mjnav_core::Pose2D &goal,
                      std::vector<mjnav_core::Pose2D> &path);

} // namespace mjnav_planners::detail
