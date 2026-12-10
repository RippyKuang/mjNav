#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>
#include <queue>
#include <random>
#include <utility>
#include <vector>

#include "mjnav_planners/astar_planner.hpp"
#include "mjnav_planners/jps_planner.hpp"

namespace {

using mjnav_core::GridMapView;
using mjnav_core::PlanMetrics;
using mjnav_core::Pose2D;
using mjnav_planners::AStarPlanner;
using mjnav_planners::JpsPlanner;

constexpr double kPi = 3.14159265358979323846;

GridMapView makeView(const std::vector<int8_t>& data, int w, int h,
                     double resolution = 1.0, double yaw = 0.0) {
  GridMapView map;
  map.data = data.data();
  map.width = w;
  map.height = h;
  map.resolution = resolution;
  map.origin_yaw = yaw;
  return map;
}

Pose2D center(const GridMapView& map, int idx, double yaw = 0.0) {
  Pose2D p;
  map.gridToWorld(idx % map.width, idx / map.width, p.x, p.y);
  p.theta = yaw;
  return p;
}

// A deliberately independent, brute-force occupancy oracle for small test maps.
std::vector<uint8_t> referenceInflation(const GridMapView& map, double radius) {
  std::vector<uint8_t> occupied(static_cast<std::size_t>(map.width) * map.height, 0);
  std::vector<std::pair<int, int>> obstacles;
  for (int y = 0; y < map.height; ++y) {
    for (int x = 0; x < map.width; ++x) {
      const int8_t raw = map.data[y * map.width + x];
      if (raw < 0 || raw > map.occ_threshold) obstacles.emplace_back(x, y);
    }
  }
  for (int y = 0; y < map.height; ++y) {
    for (int x = 0; x < map.width; ++x) {
      for (const auto& [ox, oy] : obstacles) {
        if (std::hypot(x - ox, y - oy) * map.resolution <= radius + 1e-9) {
          occupied[y * map.width + x] = 1;
          break;
        }
      }
    }
  }
  return occupied;
}

bool freeCell(const GridMapView& map, const std::vector<uint8_t>& occupied, int x, int y) {
  return x >= 0 && x < map.width && y >= 0 && y < map.height &&
         !occupied[y * map.width + x];
}

// Dijkstra is independent of both planners' heuristics, heaps and pruning.
double referenceDistance(const GridMapView& map, const std::vector<uint8_t>& occupied,
                         int start, int goal) {
  const double inf = std::numeric_limits<double>::infinity();
  if (occupied[start] || occupied[goal]) return inf;
  using Entry = std::pair<double, int>;
  std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> open;
  std::vector<double> dist(occupied.size(), inf);
  dist[start] = 0.0;
  open.emplace(0.0, start);

  while (!open.empty()) {
    const auto [cost, u] = open.top();
    open.pop();
    if (cost > dist[u]) continue;
    if (u == goal) return cost;
    const int x = u % map.width;
    const int y = u / map.width;
    for (int dx = -1; dx <= 1; ++dx) {
      for (int dy = -1; dy <= 1; ++dy) {
        if (dx == 0 && dy == 0) continue;
        if (!freeCell(map, occupied, x + dx, y + dy)) continue;
        if (dx != 0 && dy != 0 &&
            (!freeCell(map, occupied, x + dx, y) || !freeCell(map, occupied, x, y + dy))) {
          continue;
        }
        const int next = (y + dy) * map.width + x + dx;
        const double next_cost = cost + std::hypot(dx, dy) * map.resolution;
        if (next_cost < dist[next]) {
          dist[next] = next_cost;
          open.emplace(next_cost, next);
        }
      }
    }
  }
  return inf;
}

template <typename Planner>
void checkAgainstReference(Planner& planner, const GridMapView& map,
                           const std::vector<uint8_t>& occupied, const Pose2D& start,
                           const Pose2D& goal, double expected, std::vector<Pose2D>& path) {
  PlanMetrics metrics;
  const bool success = planner.plan(start, goal, path, &metrics);
  ASSERT_EQ(success, std::isfinite(expected)) << planner.name();
  EXPECT_EQ(metrics.success, success);
  EXPECT_GE(metrics.compute_time_ms, 0.0);
  if (!success) {
    EXPECT_TRUE(path.empty());
    return;
  }

  ASSERT_FALSE(path.empty());
  EXPECT_DOUBLE_EQ(path.front().x, start.x);
  EXPECT_DOUBLE_EQ(path.front().y, start.y);
  EXPECT_DOUBLE_EQ(path.back().x, goal.x);
  EXPECT_DOUBLE_EQ(path.back().y, goal.y);
  EXPECT_DOUBLE_EQ(path.back().theta, goal.theta);
  EXPECT_NEAR(metrics.path_length, expected, 1e-8);
  EXPECT_GE(metrics.expanded_nodes, 1u);

  int prev_x = -1, prev_y = -1;
  for (std::size_t i = 0; i < path.size(); ++i) {
    int x = 0, y = 0;
    ASSERT_TRUE(map.worldToGrid(path[i].x, path[i].y, x, y));
    ASSERT_TRUE(freeCell(map, occupied, x, y));
    if (i > 0) {
      const int dx = std::abs(x - prev_x);
      const int dy = std::abs(y - prev_y);
      EXPECT_LE(dx, 1);
      EXPECT_LE(dy, 1);
      if (dx != 0 && dy != 0) {
        EXPECT_TRUE(freeCell(map, occupied, x, prev_y));
        EXPECT_TRUE(freeCell(map, occupied, prev_x, y));
      }
      const double angle = std::atan2(path[i].y - path[i - 1].y,
                                      path[i].x - path[i - 1].x);
      EXPECT_NEAR(path[i - 1].theta, angle, 1e-12);
    }
    prev_x = x;
    prev_y = y;
  }
}

TEST(GridMapViewTest, RotatedOriginAndBounds) {
  std::vector<int8_t> data(12, 0);
  auto map = makeView(data, 4, 3, 0.5, kPi / 2);
  map.origin_x = 2.0;
  map.origin_y = -1.0;

  double wx = 0.0, wy = 0.0;
  map.gridToWorld(2, 1, wx, wy);
  EXPECT_NEAR(wx, 1.25, 1e-12);
  EXPECT_NEAR(wy, 0.25, 1e-12);
  for (int idx = 0; idx < 12; ++idx) {
    const Pose2D p = center(map, idx);
    int gx = 0, gy = 0;
    ASSERT_TRUE(map.worldToGrid(p.x, p.y, gx, gy));
    EXPECT_EQ(gx, idx % map.width);
    EXPECT_EQ(gy, idx / map.width);
  }

  int gx = 0, gy = 0;
  map.gridToWorld(-1, 0, wx, wy);
  EXPECT_FALSE(map.worldToGrid(wx, wy, gx, gy));
  map.gridToWorld(4, 1, wx, wy);
  EXPECT_FALSE(map.worldToGrid(wx, wy, gx, gy));
  EXPECT_FALSE(map.worldToGrid(std::numeric_limits<double>::quiet_NaN(), 0, gx, gy));
  map.resolution = 0.0;
  EXPECT_FALSE(map.worldToGrid(2, -1, gx, gy));
}

TEST(PlannerTest, StrictCornersAndForcedRightAngleTurn) {
  AStarPlanner astar(0.0);
  JpsPlanner jps(0.0);
  std::vector<Pose2D> path;

  // Both diagonal side cells are blocked (unknown counts as occupied).
  std::vector<int8_t> data{0, 100, -1, 0};
  auto map = makeView(data, 2, 2);
  astar.setMap(map);
  jps.setMap(map);
  EXPECT_FALSE(astar.plan(center(map, 0), center(map, 3), path));
  EXPECT_FALSE(jps.plan(center(map, 0), center(map, 3), path));
  EXPECT_TRUE(path.empty());

  // The cardinal ray must detect a forced side even if forward motion stops.
  data.assign(16, 100);
  for (int idx : {4, 5, 6, 10, 14}) data[idx] = 0;
  map = makeView(data, 4, 4);
  astar.setMap(map);
  jps.setMap(map);
  const auto occupied = referenceInflation(map, 0.0);
  checkAgainstReference(astar, map, occupied, center(map, 4), center(map, 14), 4.0, path);
  checkAgainstReference(jps, map, occupied, center(map, 4), center(map, 14), 4.0, path);
}

TEST(PlannerTest, SameCellPreservesExactGoalAndYaw) {
  const std::vector<int8_t> data{0};
  const auto map = makeView(data, 1, 1, 0.5);
  AStarPlanner astar;
  JpsPlanner jps;
  astar.setMap(map);
  jps.setMap(map);
  const Pose2D start{0.1, 0.1, 0.3};
  const Pose2D goal{0.4, 0.2, 1.1};
  std::vector<Pose2D> path;
  PlanMetrics metrics;

  const auto check = [&](auto& planner) {
    ASSERT_TRUE(planner.plan(start, goal, path, &metrics));
    ASSERT_EQ(path.size(), 2u);
    EXPECT_DOUBLE_EQ(path.back().x, goal.x);
    EXPECT_DOUBLE_EQ(path.back().y, goal.y);
    EXPECT_DOUBLE_EQ(path.back().theta, goal.theta);
    EXPECT_NEAR(metrics.path_length, std::hypot(goal.x - start.x, goal.y - start.y), 1e-12);

    const Pose2D turn{start.x, start.y, 1.2};
    ASSERT_TRUE(planner.plan(start, turn, path, &metrics));
    ASSERT_EQ(path.size(), 1u);
    EXPECT_DOUBLE_EQ(path.back().theta, turn.theta);
    EXPECT_DOUBLE_EQ(metrics.path_length, 0.0);
  };
  check(astar);
  check(jps);
}

TEST(PlannerTest, SharedInflationWithFloat32MapResolution) {
  std::vector<int8_t> data(20 * 20, 0);
  data[8 * 20 + 8] = 100;
  const auto map = makeView(data, 20, 20, 0.05f);
  AStarPlanner astar(0.20);
  JpsPlanner jps(0.20);
  astar.setMap(map);
  jps.setMap(map);
  std::vector<Pose2D> path;
  const auto check = [&](auto& planner) {
    EXPECT_FALSE(planner.plan(center(map, 8 * 20 + 12), center(map, 8 * 20 + 15), path));
    EXPECT_TRUE(path.empty());
    EXPECT_TRUE(planner.plan(center(map, 8 * 20 + 13), center(map, 8 * 20 + 15), path));
  };
  check(astar);
  check(jps);
}

TEST(PlannerTest, ExhaustiveThreeByThreeMapsAgainstDijkstra) {
  std::vector<int8_t> data(9, 0);
  auto map = makeView(data, 3, 3, 0.125, 0.43);
  map.origin_x = -2.3;
  map.origin_y = 0.7;
  AStarPlanner astar(0.0);
  JpsPlanner jps(0.0);
  std::vector<Pose2D> path;
  for (unsigned mask = 0; mask < (1u << 9); ++mask) {
    for (int i = 0; i < 9; ++i) data[i] = (mask & (1u << i)) ? 100 : 0;
    const auto occupied = referenceInflation(map, 0.0);
    astar.setMap(map);
    jps.setMap(map);
    for (int s = 0; s < 9; ++s) {
      for (int g = 0; g < 9; ++g) {
        SCOPED_TRACE(::testing::Message() << "mask=" << mask << " start=" << s << " goal=" << g);
        const double expected = referenceDistance(map, occupied, s, g);
        checkAgainstReference(astar, map, occupied, center(map, s), center(map, g, 0.8),
                              expected, path);
        checkAgainstReference(jps, map, occupied, center(map, s), center(map, g, 0.8),
                              expected, path);
        if (HasFailure()) return;
      }
    }
  }
}

TEST(PlannerTest, RandomMapsAndRepeatedSearchAgainstDijkstra) {
  std::mt19937 rng(12345);
  std::vector<Pose2D> path;
  for (double radius : {0.0, 0.25}) {
    AStarPlanner astar(radius);
    JpsPlanner jps(radius);
    for (int trial = 0; trial < 100; ++trial) {
      const int w = 5 + rng() % 22;
      const int h = 5 + rng() % 19;
      const unsigned density = radius == 0.0 ? 2 + rng() % 40 : 1 + rng() % 7;
      std::vector<int8_t> data(w * h);
      for (auto& cell : data) {
        const unsigned val = rng() % 100;
        cell = val < density ? 100 : (val == density ? -1 : 0);
      }
      auto map = makeView(data, w, h, 0.125, -0.7);
      map.origin_x = 2.4;
      map.origin_y = -1.1;
      const auto occupied = referenceInflation(map, radius);
      astar.setMap(map);
      jps.setMap(map);
      for (int q = 0; q < 20; ++q) {
        const int s = rng() % data.size();
        const int g = rng() % data.size();
        SCOPED_TRACE(::testing::Message() << "radius=" << radius << " trial=" << trial
                                         << " start=" << s << " goal=" << g);
        const auto expected = referenceDistance(map, occupied, s, g);
        checkAgainstReference(astar, map, occupied, center(map, s), center(map, g, -0.3),
                              expected, path);
        checkAgainstReference(jps, map, occupied, center(map, s), center(map, g, -0.3),
                              expected, path);
        if (HasFailure()) return;
      }
    }
  }
}

TEST(JpsPlannerTest, OpenMapAndMapReplacement) {
  constexpr int w = 500, h = 500;
  std::vector<int8_t> data(w * h, 0);
  auto map = makeView(data, w, h, 0.05);
  AStarPlanner astar;
  JpsPlanner jps;
  astar.setMap(map);
  jps.setMap(map);
  const Pose2D start = center(map, 10 * w + 10);
  const Pose2D goal = center(map, 305 * w + 431);
  std::vector<Pose2D> path;
  PlanMetrics a_metrics, j_metrics;
  ASSERT_TRUE(astar.plan(start, goal, path, &a_metrics));
  ASSERT_TRUE(jps.plan(start, goal, path, &j_metrics));
  EXPECT_NEAR(a_metrics.path_length, j_metrics.path_length, 1e-8);
  EXPECT_LE(j_metrics.expanded_nodes, 3u);
  EXPECT_LT(j_metrics.expanded_nodes, a_metrics.expanded_nodes);
  EXPECT_EQ(path.size(), 422u);  // Dense cells, not just jump points.

  map.resolution = 0.0;
  jps.setMap(map);
  EXPECT_FALSE(jps.plan(start, goal, path, &j_metrics));
  EXPECT_TRUE(path.empty());
  EXPECT_FALSE(j_metrics.success);
}

}  // namespace
