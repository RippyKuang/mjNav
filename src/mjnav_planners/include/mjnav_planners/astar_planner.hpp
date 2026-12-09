#pragma once

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <queue>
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
  explicit AStarPlanner(double inflation_radius_m = 0.20)
      : inflation_radius_m_(std::max(0.0, inflation_radius_m)) {}

  std::string nameImpl() const { return "Naive_AStar_2D"; }

  void setMapImpl(const mjnav_core::GridMapView& map) {
    map_ = map;
    const int W = map_.width;
    const int H = map_.height;
    if (W <= 0 || H <= 0 || map_.data == nullptr || map_.resolution <= 0.0) {
      inflated_occ_.clear();
      return;
    }

    const size_t total = static_cast<size_t>(W) * static_cast<size_t>(H);
    inflated_occ_.assign(total, 0);

    // Precompute circular inflation kernel offsets in grid coordinates.
    const int r_cells = static_cast<int>(std::ceil(inflation_radius_m_ / map_.resolution));
    std::vector<std::pair<int, int>> offsets;
    offsets.reserve(static_cast<size_t>((2 * r_cells + 1) * (2 * r_cells + 1)));
    for (int dy = -r_cells; dy <= r_cells; ++dy) {
      for (int dx = -r_cells; dx <= r_cells; ++dx) {
        if (std::hypot(dx, dy) * map_.resolution <= inflation_radius_m_ + 1e-9) {
          offsets.emplace_back(dx, dy);
        }
      }
    }

    for (int y = 0; y < H; ++y) {
      for (int x = 0; x < W; ++x) {
        if (!map_.isOccupied(x, y)) continue;
        for (const auto& [dx, dy] : offsets) {
          const int nx = x + dx;
          const int ny = y + dy;
          if (map_.inBounds(nx, ny)) {
            inflated_occ_[static_cast<size_t>(ny) * W + nx] = 1;
          }
        }
      }
    }
  }

  bool planImpl(const mjnav_core::Pose2D& start,
                const mjnav_core::Pose2D& goal,
                std::vector<mjnav_core::Pose2D>& out_path,
                mjnav_core::PlanMetrics* metrics = nullptr) {
    const auto t0 = std::chrono::steady_clock::now();
    out_path.clear();
    if (metrics) *metrics = mjnav_core::PlanMetrics{};

    if (inflated_occ_.empty() || map_.width <= 0 || map_.height <= 0) {
      return false;
    }

    int sx = 0, sy = 0, gx = 0, gy = 0;
    if (!map_.worldToGrid(start.x, start.y, sx, sy) ||
        !map_.worldToGrid(goal.x, goal.y, gx, gy)) {
      return false;
    }
    if (isInflatedOccupied(sx, sy) || isInflatedOccupied(gx, gy)) {
      return false;
    }

    const int W = map_.width;
    const int H = map_.height;
    const int N = W * H;
    const int start_idx = sy * W + sx;
    const int goal_idx = gy * W + gx;

    if (start_idx == goal_idx) {
      out_path.push_back(start);
      if (metrics) {
        metrics->compute_time_ms = elapsedMs(t0);
        metrics->expanded_nodes = 1;
        metrics->path_length = 0.0;
        metrics->success = true;
      }
      return true;
    }

    constexpr double kInf = std::numeric_limits<double>::infinity();
    std::vector<double> g_score(static_cast<size_t>(N), kInf);
    std::vector<int> parent(static_cast<size_t>(N), -1);
    std::vector<uint8_t> closed(static_cast<size_t>(N), 0);

    struct OpenNode {
      double f{0.0};
      double g{0.0};
      int idx{0};
      bool operator>(const OpenNode& o) const noexcept {
        if (f != o.f) return f > o.f;
        return g < o.g;  // Tie-break toward lower remaining heuristic h.
      }
    };

    std::priority_queue<OpenNode, std::vector<OpenNode>, std::greater<OpenNode>> open;
    g_score[static_cast<size_t>(start_idx)] = 0.0;
    open.push({octileHeuristicM(sx, sy, gx, gy), 0.0, start_idx});

    static constexpr int kDx[8] = {1, -1, 0, 0, 1, 1, -1, -1};
    static constexpr int kDy[8] = {0, 0, 1, -1, 1, -1, 1, -1};
    static constexpr double kSqrt2 = 1.4142135623730950488;
    const double step_cost[8] = {
        map_.resolution,          map_.resolution,          map_.resolution,
        map_.resolution,          kSqrt2 * map_.resolution, kSqrt2 * map_.resolution,
        kSqrt2 * map_.resolution, kSqrt2 * map_.resolution,
    };

    uint64_t expanded = 0;
    bool found = false;

    while (!open.empty()) {
      const OpenNode cur = open.top();
      open.pop();

      const int u = cur.idx;
      if (closed[static_cast<size_t>(u)]) continue;
      closed[static_cast<size_t>(u)] = 1;
      ++expanded;

      if (u == goal_idx) {
        found = true;
        break;
      }

      const int ux = u % W;
      const int uy = u / W;

      for (int dir = 0; dir < 8; ++dir) {
        const int vx = ux + kDx[dir];
        const int vy = uy + kDy[dir];
        if (!map_.inBounds(vx, vy) || isInflatedOccupied(vx, vy)) continue;

        // Strict no-corner-cutting for diagonal moves.
        if (kDx[dir] != 0 && kDy[dir] != 0) {
          if (isInflatedOccupied(ux + kDx[dir], uy) || isInflatedOccupied(ux, uy + kDy[dir])) {
            continue;
          }
        }

        const int v = vy * W + vx;
        if (closed[static_cast<size_t>(v)]) continue;

        const double ng = cur.g + step_cost[dir];
        if (ng < g_score[static_cast<size_t>(v)]) {
          g_score[static_cast<size_t>(v)] = ng;
          parent[static_cast<size_t>(v)] = u;
          const double nf = ng + octileHeuristicM(vx, vy, gx, gy);
          open.push({nf, ng, v});
        }
      }
    }

    if (!found) {
      if (metrics) {
        metrics->compute_time_ms = elapsedMs(t0);
        metrics->expanded_nodes = expanded;
        metrics->success = false;
      }
      return false;
    }

    // Reconstruct path from goal back to start.
    std::vector<int> rev_indices;
    for (int cur = goal_idx; cur != -1; cur = parent[static_cast<size_t>(cur)]) {
      rev_indices.push_back(cur);
    }
    std::reverse(rev_indices.begin(), rev_indices.end());

    out_path.reserve(rev_indices.size());
    for (int idx : rev_indices) {
      const int cx = idx % W;
      const int cy = idx / W;
      mjnav_core::Pose2D p;
      map_.gridToWorld(cx, cy, p.x, p.y);
      out_path.push_back(p);
    }

    // Use exact start/goal coordinates at endpoints and fill tangent headings.
    out_path.front().x = start.x;
    out_path.front().y = start.y;
    out_path.back().x = goal.x;
    out_path.back().y = goal.y;

    double total_len = 0.0;
    for (size_t i = 0; i < out_path.size(); ++i) {
      if (i + 1 < out_path.size()) {
        const double dx = out_path[i + 1].x - out_path[i].x;
        const double dy = out_path[i + 1].y - out_path[i].y;
        total_len += std::hypot(dx, dy);
        out_path[i].theta = std::atan2(dy, dx);
      } else if (i > 0) {
        out_path[i].theta = goal.theta;
      }
    }

    if (metrics) {
      metrics->compute_time_ms = elapsedMs(t0);
      metrics->expanded_nodes = expanded;
      metrics->path_length = total_len;
      metrics->success = true;
    }
    return true;
  }

 private:
  bool isInflatedOccupied(int gx, int gy) const noexcept {
    if (!map_.inBounds(gx, gy) || inflated_occ_.empty()) return true;
    return inflated_occ_[static_cast<size_t>(gy) * map_.width + gx] != 0;
  }

  double octileHeuristicM(int x1, int y1, int x2, int y2) const noexcept {
    const int adx = std::abs(x1 - x2);
    const int ady = std::abs(y1 - y2);
    const int d_min = std::min(adx, ady);
    const int d_max = std::max(adx, ady);
    constexpr double kSqrt2Minus1 = 0.4142135623730950488;
    return (static_cast<double>(d_max) + kSqrt2Minus1 * static_cast<double>(d_min)) *
           map_.resolution;
  }

  static double elapsedMs(std::chrono::steady_clock::time_point t0) noexcept {
    return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
  }

  double inflation_radius_m_{0.20};
  mjnav_core::GridMapView map_;
  std::vector<uint8_t> inflated_occ_;
};

}  // namespace mjnav_planners
