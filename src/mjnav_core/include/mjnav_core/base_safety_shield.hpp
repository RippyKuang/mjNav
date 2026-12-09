#pragma once

#include <string>

#include "mjnav_core/pnc_types.hpp"

namespace mjnav_core {

// CRTP static interface for safety filters / CBF shields (zero vtable overhead).
// Mount: 2D / SE(2) Tangential-Modulated Anti-Deadlock Soft-Slack MCBF-QP
template <typename Derived>
class BaseSafetyShield {
 public:
  std::string name() const { return derived().nameImpl(); }

  bool filter(const Pose2D& current_pose,
              const Twist2D& current_twist,
              const ControlCmd& nominal_cmd,
              const LocalEnvContext& env,
              ControlCmd& safe_cmd,
              double* min_barrier_val = nullptr) {
    return derived().filterImpl(current_pose, current_twist, nominal_cmd, env, safe_cmd,
                                  min_barrier_val);
  }

 protected:
  BaseSafetyShield() = default;
  ~BaseSafetyShield() = default;
  BaseSafetyShield(const BaseSafetyShield&) = default;
  BaseSafetyShield& operator=(const BaseSafetyShield&) = default;
  BaseSafetyShield(BaseSafetyShield&&) = default;
  BaseSafetyShield& operator=(BaseSafetyShield&&) = default;

 private:
  Derived& derived() noexcept { return static_cast<Derived&>(*this); }
  const Derived& derived() const noexcept { return static_cast<const Derived&>(*this); }
};

}  // namespace mjnav_core
