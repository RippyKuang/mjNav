#pragma once

#include <string>
#include <vector>

#include "mjnav_core/pnc_types.hpp"

namespace mjnav_core {

// CRTP static interface for global planners (zero vtable overhead).
// Mount: A*, JPS, D* Lite, Hybrid A*, State Lattice, Informed RRT*, BIT*, Topo-PRM
template <typename Derived>
class BaseGlobalPlanner {
 public:
  std::string name() const { return derived().nameImpl(); }

  void setMap(const GridMapView& map) { derived().setMapImpl(map); }

  bool plan(const Pose2D& start,
            const Pose2D& goal,
            std::vector<Pose2D>& out_path,
            PlanMetrics* metrics = nullptr) {
    return derived().planImpl(start, goal, out_path, metrics);
  }

 protected:
  BaseGlobalPlanner() = default;
  ~BaseGlobalPlanner() = default;
  BaseGlobalPlanner(const BaseGlobalPlanner&) = default;
  BaseGlobalPlanner& operator=(const BaseGlobalPlanner&) = default;
  BaseGlobalPlanner(BaseGlobalPlanner&&) = default;
  BaseGlobalPlanner& operator=(BaseGlobalPlanner&&) = default;

 private:
  Derived& derived() noexcept { return static_cast<Derived&>(*this); }
  const Derived& derived() const noexcept { return static_cast<const Derived&>(*this); }
};

}  // namespace mjnav_core
