#pragma once

#include <string>
#include <vector>

#include "mjnav_core/pnc_types.hpp"

namespace mjnav_core {

// CRTP static interface for local trajectory optimizers (zero vtable overhead).
// Mount: FemPos SQP, Frenet Piecewise Jerk, Box-iLQR, Box-FDDP, AL-iLQR,
//        MPPI, B-Spline, EGO-Planner, MINCO, GCOPTER, DDR-opt, TopoFlow-DualOpt
template <typename Derived>
class BaseLocalOptimizer {
 public:
  std::string name() const { return derived().nameImpl(); }

  bool optimize(const Pose2D& current_pose,
                const Twist2D& current_twist,
                const std::vector<Pose2D>& ref_path,
                const LocalEnvContext& env,
                Trajectory& out_traj,
                PlanMetrics* metrics = nullptr) {
    return derived().optimizeImpl(current_pose, current_twist, ref_path, env, out_traj, metrics);
  }

 protected:
  BaseLocalOptimizer() = default;
  ~BaseLocalOptimizer() = default;
  BaseLocalOptimizer(const BaseLocalOptimizer&) = default;
  BaseLocalOptimizer& operator=(const BaseLocalOptimizer&) = default;
  BaseLocalOptimizer(BaseLocalOptimizer&&) = default;
  BaseLocalOptimizer& operator=(BaseLocalOptimizer&&) = default;

 private:
  Derived& derived() noexcept { return static_cast<Derived&>(*this); }
  const Derived& derived() const noexcept { return static_cast<const Derived&>(*this); }
};

}  // namespace mjnav_core
