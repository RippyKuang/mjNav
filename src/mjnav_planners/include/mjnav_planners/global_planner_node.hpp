#pragma once

#include <string>
#include <type_traits>
#include <variant>
#include <vector>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>

#include "mjnav_planners/astar_planner.hpp"
#include "mjnav_planners/jps_planner.hpp"

namespace mjnav_planners
{

  // Compile-time check: planners use CRTP with zero virtual dispatch overhead.
  static_assert(!std::is_polymorphic_v<AStarPlanner>,
                "AStarPlanner must remain vtable-free CRTP");
  static_assert(!std::is_polymorphic_v<JpsPlanner>,
                "JpsPlanner must remain vtable-free CRTP");

  // Thin ROS 2 wrapper: sub /map, /odom, /goal_pose -> CRTP BaseGlobalPlanner -> pub /global_path
  class GlobalPlannerNode : public rclcpp::Node
  {
  public:
    using PlannerVariant = std::variant<AStarPlanner, JpsPlanner>;

    GlobalPlannerNode();

  private:
    void onMap(const nav_msgs::msg::OccupancyGrid::SharedPtr msg);
    void onOdom(const nav_msgs::msg::Odometry::SharedPtr msg);
    void onGoal(const geometry_msgs::msg::PoseStamped::SharedPtr msg);
    void publishPath(const std::string &frame_id);

    static PlannerVariant makePlanner(std::string planner_type, double inflation_radius);

    PlannerVariant planner_;
    tf2_ros::Buffer tf_buffer_;
    tf2_ros::TransformListener tf_listener_;
    nav_msgs::msg::OccupancyGrid::SharedPtr latest_map_;
    // Keep the odometry pose's original frame and timestamp; transform on each goal.
    nav_msgs::msg::Odometry::ConstSharedPtr latest_odom_;
    std::vector<mjnav_core::Pose2D> path_buf_;

    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  };

} // namespace mjnav_planners
