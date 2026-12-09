#pragma once

#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

namespace mjnav_core {

struct Pose2D {
  double x{0.0};
  double y{0.0};
  double theta{0.0};  // Normalized to [-pi, pi)
};

struct Twist2D {
  double v{0.0};      // Linear velocity (m/s)
  double omega{0.0};  // Angular velocity (rad/s)
};

struct ControlCmd {
  double v{0.0};
  double omega{0.0};
  double stamp_sec{0.0};
};

// Compatible with Discrete (Frenet/MPC/iLQR/MPPI) and Continuous (B-Spline/MINCO/DDR-opt)
struct TrajectoryPoint {
  double t{0.0};
  double s{0.0};
  double x{0.0};
  double y{0.0};
  double theta{0.0};
  double kappa{0.0};
  double v{0.0};
  double omega{0.0};
  double ax{0.0};
  double ay{0.0};
  double jx{0.0};
  double jy{0.0};
  int8_t direction{1};  // +1 forward, -1 reverse, 0 spin-in-place (cusp decoupling)
};

struct Trajectory {
  std::vector<TrajectoryPoint> points;
  double total_duration{0.0};
  double total_length{0.0};

  void clear() noexcept {
    points.clear();
    total_duration = 0.0;
    total_length = 0.0;
  }
  bool empty() const noexcept { return points.empty(); }
};

// 2D half-space constraint: a*x + b*y + c <= 0 (for FIRI convex corridors)
struct HalfSpace2D {
  double a{0.0};
  double b{0.0};
  double c{0.0};
};

// Zero-copy view wrapping nav_msgs::msg::OccupancyGrid raw data pointer
struct GridMapView {
  const int8_t* data{nullptr};
  int width{0};
  int height{0};
  double resolution{0.05};
  double origin_x{0.0};
  double origin_y{0.0};
  int8_t occ_threshold{50};

  inline bool inBounds(int gx, int gy) const noexcept {
    return gx >= 0 && gx < width && gy >= 0 && gy < height;
  }

  inline bool isOccupied(int gx, int gy) const noexcept {
    if (!inBounds(gx, gy) || data == nullptr) return true;
    const int8_t val = data[gy * width + gx];
    return val > occ_threshold || val < 0;
  }

  inline bool worldToGrid(double wx, double wy, int& gx, int& gy) const noexcept {
    gx = static_cast<int>(std::floor((wx - origin_x) / resolution));
    gy = static_cast<int>(std::floor((wy - origin_y) / resolution));
    return inBounds(gx, gy);
  }

  inline void gridToWorld(int gx, int gy, double& wx, double& wy) const noexcept {
    wx = origin_x + (static_cast<double>(gx) + 0.5) * resolution;
    wy = origin_y + (static_cast<double>(gy) + 0.5) * resolution;
  }
};

struct PlanMetrics {
  double compute_time_ms{0.0};
  uint64_t expanded_nodes{0};
  double path_length{0.0};
  double max_curvature{0.0};
  double min_clearance{0.0};
  int solver_iterations{0};
  bool success{false};
};

struct LocalEnvContext {
  GridMapView grid;
  const float* esdf_data{nullptr};
  std::vector<std::vector<HalfSpace2D>> h_polys;
};

}  // namespace mjnav_core
