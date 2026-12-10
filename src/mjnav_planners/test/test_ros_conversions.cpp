#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <memory>
#include <stdexcept>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <rclcpp/clock.hpp>
#include <tf2/exceptions.hpp>
#include <tf2_ros/buffer.hpp>

#include "mjnav_planners/astar_planner.hpp"
#include "mjnav_planners/jps_planner.hpp"
#include "ros_conversions.hpp"

namespace {

using mjnav_planners::detail::gridMapViewFromMessage;
using mjnav_planners::detail::poseInFrame;

constexpr double kPi = 3.14159265358979323846;

geometry_msgs::msg::Quaternion yawQuaternion(double yaw) {
  geometry_msgs::msg::Quaternion q;
  q.z = std::sin(0.5 * yaw);
  q.w = std::cos(0.5 * yaw);
  return q;
}

nav_msgs::msg::OccupancyGrid rotatedMap() {
  nav_msgs::msg::OccupancyGrid map;
  map.header.frame_id = "planning_map";
  map.info.width = 6;
  map.info.height = 5;
  map.info.resolution = 0.5f;
  map.info.origin.position.x = 2.0;
  map.info.origin.position.y = -1.0;
  map.info.origin.orientation = yawQuaternion(kPi / 2);
  map.data.assign(30, 0);
  return map;
}

geometry_msgs::msg::TransformStamped transform(const std::string& source, double x,
                                               double y, double yaw, int stamp = 1) {
  geometry_msgs::msg::TransformStamped tf;
  tf.header.frame_id = "planning_map";
  tf.header.stamp.sec = stamp;
  tf.child_frame_id = source;
  tf.transform.translation.x = x;
  tf.transform.translation.y = y;
  tf.transform.rotation = yawQuaternion(yaw);
  return tf;
}

geometry_msgs::msg::PoseStamped stampedPose(const std::string& frame, double x,
                                            double y, double yaw, int stamp = 1) {
  geometry_msgs::msg::PoseStamped pose;
  pose.header.frame_id = frame;
  pose.header.stamp.sec = stamp;
  pose.pose.position.x = x;
  pose.pose.position.y = y;
  pose.pose.orientation = yawQuaternion(yaw);
  return pose;
}

TEST(RosConversionsTest, MapOriginYawAndValidation) {
  auto msg = rotatedMap();
  const auto view = gridMapViewFromMessage(msg);
  EXPECT_NEAR(view.origin_yaw, kPi / 2, 1e-12);
  double x = 0.0, y = 0.0;
  view.gridToWorld(2, 1, x, y);
  EXPECT_NEAR(x, 1.25, 1e-12);
  EXPECT_NEAR(y, 0.25, 1e-12);
  int gx = 0, gy = 0;
  ASSERT_TRUE(view.worldToGrid(x, y, gx, gy));
  EXPECT_EQ(gx, 2);
  EXPECT_EQ(gy, 1);

  msg.info.origin.orientation = geometry_msgs::msg::Quaternion{};
  msg.info.origin.orientation.x = std::sin(0.1);
  msg.info.origin.orientation.w = std::cos(0.1);
  EXPECT_THROW(gridMapViewFromMessage(msg), std::invalid_argument);  // roll != 0

  msg = rotatedMap();
  msg.data.pop_back();
  EXPECT_THROW(gridMapViewFromMessage(msg), std::invalid_argument);
  msg = rotatedMap();
  msg.info.resolution = std::numeric_limits<float>::quiet_NaN();
  EXPECT_THROW(gridMapViewFromMessage(msg), std::invalid_argument);
  msg = rotatedMap();
  msg.header.frame_id.clear();
  EXPECT_THROW(gridMapViewFromMessage(msg), std::invalid_argument);
}

TEST(RosConversionsTest, UsesSourceFrameAndTimestamp) {
  tf2_ros::Buffer buffer(std::make_shared<rclcpp::Clock>(RCL_SYSTEM_TIME));
  ASSERT_TRUE(buffer.setTransform(transform("odom", 5, -3, kPi / 2), "test", true));
  const auto odom = poseInFrame(stampedPose("odom", 1, 2, 0.3), "planning_map", buffer);
  EXPECT_NEAR(odom.x, 3.0, 1e-12);
  EXPECT_NEAR(odom.y, -2.0, 1e-12);
  EXPECT_NEAR(odom.theta, kPi / 2 + 0.3, 1e-12);

  // The requested time, not the latest transform, must determine the goal.
  ASSERT_TRUE(buffer.setTransform(transform("goal_frame", 2, 3, 0, 1), "test", false));
  ASSERT_TRUE(buffer.setTransform(transform("goal_frame", 8, 9, 0, 2), "test", false));
  const auto goal = poseInFrame(stampedPose("goal_frame", 1, 0, 0.7, 1),
                                "planning_map", buffer);
  EXPECT_NEAR(goal.x, 3.0, 1e-12);
  EXPECT_NEAR(goal.y, 3.0, 1e-12);
  EXPECT_NEAR(goal.theta, 0.7, 1e-12);
  const auto latest = poseInFrame(stampedPose("goal_frame", 1, 0, 0, 0),
                                  "planning_map", buffer);
  EXPECT_NEAR(latest.x, 9.0, 1e-12);
  EXPECT_NEAR(latest.y, 9.0, 1e-12);

  EXPECT_THROW(poseInFrame(stampedPose("goal_frame", 0, 0, 0, 3), "planning_map", buffer),
               tf2::TransformException);
  EXPECT_THROW(poseInFrame(stampedPose("missing_frame", 0, 0, 0), "planning_map", buffer),
               tf2::TransformException);
  EXPECT_THROW(poseInFrame(stampedPose("", 0, 0, 0), "planning_map", buffer),
               std::invalid_argument);
}

TEST(RosConversionsTest, SameFrameDoesNotRequireTf) {
  tf2_ros::Buffer buffer(std::make_shared<rclcpp::Clock>(RCL_SYSTEM_TIME));
  const auto pose = poseInFrame(stampedPose("custom_map", 1.2, 3.4, -0.4), "custom_map", buffer);
  EXPECT_DOUBLE_EQ(pose.x, 1.2);
  EXPECT_DOUBLE_EQ(pose.y, 3.4);
  EXPECT_NEAR(pose.theta, -0.4, 1e-12);
}

TEST(RosConversionsTest, BothPlannersWithDifferentPoseFramesAndRotatedGrid) {
  auto msg = rotatedMap();
  const auto view = gridMapViewFromMessage(msg);
  tf2_ros::Buffer buffer(std::make_shared<rclcpp::Clock>(RCL_SYSTEM_TIME));

  // Start/goal are expressed in two independently translated/rotated frames.
  ASSERT_TRUE(buffer.setTransform(transform("odom", 2, -1, kPi / 2), "test", true));
  ASSERT_TRUE(buffer.setTransform(transform("goal_frame", 0, 0, 0), "test", true));
  const auto start = poseInFrame(stampedPose("odom", 0.25, 0.25, 0),
                                 msg.header.frame_id, buffer);
  // Goal is cell (4, 3): grid center (2.25, 1.75) -> map (0.25, 1.25).
  const auto goal = poseInFrame(stampedPose("goal_frame", 0.25, 1.25, -0.5),
                                msg.header.frame_id, buffer);
  int sx = 0, sy = 0, gx = 0, gy = 0;
  ASSERT_TRUE(view.worldToGrid(start.x, start.y, sx, sy));
  ASSERT_TRUE(view.worldToGrid(goal.x, goal.y, gx, gy));
  EXPECT_EQ(sx, 0);
  EXPECT_EQ(sy, 0);
  EXPECT_EQ(gx, 4);
  EXPECT_EQ(gy, 3);

  mjnav_planners::AStarPlanner astar(0.0);
  mjnav_planners::JpsPlanner jps(0.0);
  std::vector<mjnav_core::Pose2D> path;
  const auto check = [&](auto& planner) {
    planner.setMap(view);
    mjnav_core::PlanMetrics metrics;
    ASSERT_TRUE(planner.plan(start, goal, path, &metrics));
    ASSERT_FALSE(path.empty());
    EXPECT_NEAR(path.front().x, 1.75, 1e-12);
    EXPECT_NEAR(path.front().y, -0.75, 1e-12);
    EXPECT_NEAR(path.back().x, 0.25, 1e-12);
    EXPECT_NEAR(path.back().y, 1.25, 1e-12);
    EXPECT_NEAR(path.back().theta, -0.5, 1e-12);
    EXPECT_NEAR(metrics.path_length, 0.5 * (1 + 3 * std::sqrt(2.0)), 1e-12);
  };
  check(astar);
  check(jps);
}

}  // namespace
