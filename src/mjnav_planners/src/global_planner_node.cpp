#include <algorithm>
#include <cctype>
#include <cmath>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <variant>
#include <vector>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>

#include "mjnav_planners/astar_planner.hpp"
#include "mjnav_planners/jps_planner.hpp"

namespace {

// Compile-time check: planners use CRTP with zero virtual dispatch overhead.
static_assert(!std::is_polymorphic_v<mjnav_planners::AStarPlanner>,
              "AStarPlanner must remain vtable-free CRTP");
static_assert(!std::is_polymorphic_v<mjnav_planners::JpsPlanner>,
              "JpsPlanner must remain vtable-free CRTP");

template <typename Derived>
std::string plannerName(const mjnav_core::BaseGlobalPlanner<Derived>& planner) {
  return planner.name();
}

template <typename Derived>
void setPlannerMap(mjnav_core::BaseGlobalPlanner<Derived>& planner,
                   const mjnav_core::GridMapView& view) {
  planner.setMap(view);
}

template <typename Derived>
bool runPlanner(mjnav_core::BaseGlobalPlanner<Derived>& planner,
                const mjnav_core::Pose2D& start,
                const mjnav_core::Pose2D& goal,
                std::vector<mjnav_core::Pose2D>& out_path,
                mjnav_core::PlanMetrics* metrics) {
  return planner.plan(start, goal, out_path, metrics);
}

}  // namespace

// Thin ROS 2 wrapper: sub /map, /odom, /goal_pose -> CRTP BaseGlobalPlanner -> pub /global_path
class GlobalPlannerNode : public rclcpp::Node {
 public:
  using PlannerVariant = std::variant<mjnav_planners::AStarPlanner, mjnav_planners::JpsPlanner>;

  GlobalPlannerNode()
      : Node("global_planner_node"),
        planner_(makePlanner(declare_parameter<std::string>("planner_type", "astar"),
                             declare_parameter<double>("inflation_radius", 0.20))) {
    auto map_qos = rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable();
    map_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
        "/map", map_qos, [this](const nav_msgs::msg::OccupancyGrid::SharedPtr msg) {
          latest_map_ = msg;
          mjnav_core::GridMapView view;
          view.data = msg->data.data();
          view.width = static_cast<int>(msg->info.width);
          view.height = static_cast<int>(msg->info.height);
          view.resolution = msg->info.resolution;
          view.origin_x = msg->info.origin.position.x;
          view.origin_y = msg->info.origin.position.y;

          const std::string active_name = std::visit(
              [&view](auto& p) {
                setPlannerMap(p, view);
                return plannerName(p);
              },
              planner_);

          RCLCPP_INFO(get_logger(), "Map received (%dx%d), planner=%s",
                      view.width, view.height, active_name.c_str());
        });

    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        "/odom", 10, [this](const nav_msgs::msg::Odometry::SharedPtr msg) {
          current_pose_.x = msg->pose.pose.position.x;
          current_pose_.y = msg->pose.pose.position.y;
          const auto& q = msg->pose.pose.orientation;
          current_pose_.theta =
              std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
          has_odom_ = true;
        });

    goal_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
        "/goal_pose", 10, [this](const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
          if (!latest_map_ || !has_odom_) {
            RCLCPP_WARN(get_logger(), "Waiting for /map and /odom before planning.");
            return;
          }
          const auto& gq = msg->pose.orientation;
          const double goal_yaw =
              std::atan2(2.0 * (gq.w * gq.z + gq.x * gq.y), 1.0 - 2.0 * (gq.y * gq.y + gq.z * gq.z));
          mjnav_core::Pose2D goal{msg->pose.position.x, msg->pose.position.y, goal_yaw};
          mjnav_core::PlanMetrics metrics;

          std::string active_name;
          const bool ok = std::visit(
              [&](auto& p) {
                active_name = plannerName(p);
                return runPlanner(p, current_pose_, goal, path_buf_, &metrics);
              },
              planner_);

          if (!ok) {
            RCLCPP_WARN(get_logger(),
                        "Planner '%s' failed from (%.2f, %.2f) to (%.2f, %.2f).",
                        active_name.c_str(), current_pose_.x, current_pose_.y, goal.x, goal.y);
            return;
          }

          nav_msgs::msg::Path ros_path;
          ros_path.header.stamp = now();
          ros_path.header.frame_id = "map";
          ros_path.poses.reserve(path_buf_.size());
          for (const auto& p : path_buf_) {
            geometry_msgs::msg::PoseStamped ps;
            ps.header = ros_path.header;
            ps.pose.position.x = p.x;
            ps.pose.position.y = p.y;
            ps.pose.orientation.w = std::cos(0.5 * p.theta);
            ps.pose.orientation.z = std::sin(0.5 * p.theta);
            ros_path.poses.push_back(ps);
          }
          path_pub_->publish(ros_path);
          RCLCPP_INFO(get_logger(), "[%s] %.2f ms | expanded=%lu | poses=%zu | len=%.3f m",
                      active_name.c_str(), metrics.compute_time_ms,
                      static_cast<unsigned long>(metrics.expanded_nodes),
                      ros_path.poses.size(), metrics.path_length);
        });

    path_pub_ = create_publisher<nav_msgs::msg::Path>("/global_path", 10);
  }

 private:
  static PlannerVariant makePlanner(std::string planner_type, double inflation_radius) {
    std::transform(planner_type.begin(), planner_type.end(), planner_type.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    if (planner_type == "astar" || planner_type == "a*") {
      return mjnav_planners::AStarPlanner(inflation_radius);
    }
    if (planner_type == "jps") {
      return mjnav_planners::JpsPlanner();
    }
    throw std::runtime_error("Unsupported planner_type '" + planner_type +
                             "'. Expected 'astar' or 'jps'.");
  }

  PlannerVariant planner_;
  nav_msgs::msg::OccupancyGrid::SharedPtr latest_map_;
  mjnav_core::Pose2D current_pose_{};
  bool has_odom_{false};
  std::vector<mjnav_core::Pose2D> path_buf_;

  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<GlobalPlannerNode>());
  rclcpp::shutdown();
  return 0;
}
