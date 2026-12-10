#include "mjnav_planners/global_planner_node.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <utility>

#include "ros_conversions.hpp"

namespace mjnav_planners
{

  namespace
  {

    template <typename Derived>
    std::string plannerName(const mjnav_core::BaseGlobalPlanner<Derived> &planner)
    {
      return planner.name();
    }

    template <typename Derived>
    void setPlannerMap(mjnav_core::BaseGlobalPlanner<Derived> &planner,
                       const mjnav_core::GridMapView &view)
    {
      planner.setMap(view);
    }

    template <typename Derived>
    bool runPlanner(mjnav_core::BaseGlobalPlanner<Derived> &planner,
                    const mjnav_core::Pose2D &start,
                    const mjnav_core::Pose2D &goal,
                    std::vector<mjnav_core::Pose2D> &out_path,
                    mjnav_core::PlanMetrics *metrics)
    {
      return planner.plan(start, goal, out_path, metrics);
    }

  } // namespace

  GlobalPlannerNode::GlobalPlannerNode()
      : Node("global_planner_node"),
        planner_(makePlanner(declare_parameter<std::string>("planner_type", "astar"),
                             declare_parameter<double>("inflation_radius", 0.20))),
        tf_buffer_(get_clock()),
        tf_listener_(tf_buffer_, this)
  {
    auto map_qos = rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable();
    map_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
        "/map", map_qos, std::bind(&GlobalPlannerNode::onMap, this, std::placeholders::_1));

    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        "/odom", 10, std::bind(&GlobalPlannerNode::onOdom, this, std::placeholders::_1));

    goal_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
        "/goal_pose", 10, std::bind(&GlobalPlannerNode::onGoal, this, std::placeholders::_1));

    path_pub_ = create_publisher<nav_msgs::msg::Path>("/global_path", 10);
  }

  void GlobalPlannerNode::onMap(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
  {
    mjnav_core::GridMapView view;
    try
    {
      view = detail::gridMapViewFromMessage(*msg);
    }
    catch (const std::invalid_argument &e)
    {
      RCLCPP_WARN(get_logger(), "Rejecting /map: %s", e.what());
      path_buf_.clear();
      if (latest_map_)
        publishPath(latest_map_->header.frame_id);
      std::visit([](auto &p)
                 { setPlannerMap(p, mjnav_core::GridMapView{}); }, planner_);
      latest_map_.reset();
      return;
    }

    const bool frame_changed = latest_map_ && latest_map_->header.frame_id != msg->header.frame_id;
    const std::string active_name = std::visit(
        [&view](auto &p)
        {
          setPlannerMap(p, view);
          return plannerName(p);
        },
        planner_);
    latest_map_ = msg; // Own the storage backing GridMapView.
    if (frame_changed)
    {
      path_buf_.clear();
      publishPath(msg->header.frame_id);
    }
    if (std::holds_alternative<JpsPlanner>(planner_))
    {
      // A shortest dense cell path cannot contain more cells than the map.
      // Reserve the caller-owned output buffer outside the JPS search hot path.
      path_buf_.reserve(std::max<std::size_t>(2, msg->data.size()));
    }

    RCLCPP_INFO(get_logger(), "Map received (%dx%d, frame='%s', origin yaw=%.3f), planner=%s",
                view.width, view.height, msg->header.frame_id.c_str(),
                view.origin_yaw, active_name.c_str());
  }

  void GlobalPlannerNode::onOdom(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    latest_odom_ = msg;
  }

  void GlobalPlannerNode::onGoal(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
  {
    if (!latest_map_ || !latest_odom_)
    {
      RCLCPP_WARN(get_logger(), "Waiting for /map and /odom before planning.");
      return;
    }
    const std::string &map_frame = latest_map_->header.frame_id;

    // Odometry.pose is expressed in header.frame_id, not child_frame_id.
    geometry_msgs::msg::PoseStamped odom_pose;
    odom_pose.header = latest_odom_->header;
    odom_pose.pose = latest_odom_->pose.pose;

    mjnav_core::Pose2D start, goal;
    try
    {
      start = detail::poseInFrame(odom_pose, map_frame, tf_buffer_);
      goal = detail::poseInFrame(*msg, map_frame, tf_buffer_);
    }
    catch (const std::exception &e)
    {
      RCLCPP_WARN(get_logger(),
                  "Cannot plan in frame '%s' (odom='%s', goal='%s'): %s",
                  map_frame.c_str(), odom_pose.header.frame_id.c_str(),
                  msg->header.frame_id.c_str(), e.what());
      // Never publish a path using poses from incompatible or unresolved frames.
      path_buf_.clear();
      publishPath(map_frame);
      return;
    }
    mjnav_core::PlanMetrics metrics;

    std::string active_name;
    const bool ok = std::visit(
        [&](auto &p)
        {
          active_name = plannerName(p);
          return runPlanner(p, start, goal, path_buf_, &metrics);
        },
        planner_);

    if (!ok)
    {
      RCLCPP_WARN(get_logger(), "Planner '%s' failed from (%.2f, %.2f) to (%.2f, %.2f).",
                  active_name.c_str(), start.x, start.y, goal.x, goal.y);
      path_buf_.clear();
      publishPath(map_frame);
      return;
    }

    publishPath(map_frame);
    RCLCPP_INFO(get_logger(), "[%s] %.2f ms | expanded=%lu | poses=%zu | len=%.3f m",
                active_name.c_str(), metrics.compute_time_ms,
                static_cast<unsigned long>(metrics.expanded_nodes),
                path_buf_.size(), metrics.path_length);
  }

  void GlobalPlannerNode::publishPath(const std::string &frame_id)
  {
    nav_msgs::msg::Path ros_path;
    ros_path.header.stamp = now();
    ros_path.header.frame_id = frame_id;
    ros_path.poses.reserve(path_buf_.size());
    for (const auto &p : path_buf_)
    {
      geometry_msgs::msg::PoseStamped ps;
      ps.header = ros_path.header;
      ps.pose.position.x = p.x;
      ps.pose.position.y = p.y;
      ps.pose.orientation.w = std::cos(0.5 * p.theta);
      ps.pose.orientation.z = std::sin(0.5 * p.theta);
      ros_path.poses.push_back(ps);
    }
    path_pub_->publish(ros_path);
  }

  GlobalPlannerNode::PlannerVariant GlobalPlannerNode::makePlanner(std::string planner_type,
                                                                   double inflation_radius)
  {
    std::transform(planner_type.begin(), planner_type.end(), planner_type.begin(),
                   [](unsigned char c)
                   { return static_cast<char>(std::tolower(c)); });
    if (planner_type == "astar" || planner_type == "a*")
    {
      return AStarPlanner(inflation_radius);
    }
    if (planner_type == "jps")
    {
      return JpsPlanner(inflation_radius);
    }
    throw std::runtime_error("Unsupported planner_type '" + planner_type +
                             "'. Expected 'astar' or 'jps'.");
  }

} // namespace mjnav_planners

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<mjnav_planners::GlobalPlannerNode>());
  rclcpp::shutdown();
  return 0;
}
