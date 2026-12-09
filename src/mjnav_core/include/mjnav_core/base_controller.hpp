#pragma once

#include <string>

#include "mjnav_core/pnc_types.hpp"

namespace mjnav_core {

// CRTP static interface for trajectory tracking controllers (zero vtable overhead).
// Mount: Pure Pursuit, Stanley, LQR, LTV-MPC (diamond wheel + cusp FSM + 80ms delay), RTI-NMPC
template <typename Derived>
class BaseController {
 public:
  std::string name() const { return derived().nameImpl(); }

  void setReferenceTrajectory(const Trajectory& traj) {
    derived().setReferenceTrajectoryImpl(traj);
  }

  bool computeControl(const Pose2D& current_pose,
                      const Twist2D& current_twist,
                      double current_time_sec,
                      ControlCmd& out_cmd,
                      PlanMetrics* metrics = nullptr) {
    return derived().computeControlImpl(current_pose, current_twist, current_time_sec, out_cmd,
                                          metrics);
  }

 protected:
  BaseController() = default;
  ~BaseController() = default;
  BaseController(const BaseController&) = default;
  BaseController& operator=(const BaseController&) = default;
  BaseController(BaseController&&) = default;
  BaseController& operator=(BaseController&&) = default;

 private:
  Derived& derived() noexcept { return static_cast<Derived&>(*this); }
  const Derived& derived() const noexcept { return static_cast<const Derived&>(*this); }
};

}  // namespace mjnav_core
