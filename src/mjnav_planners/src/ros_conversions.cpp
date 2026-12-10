#include "ros_conversions.hpp"

#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>

#include <tf2/LinearMath/Matrix3x3.hpp>
#include <tf2/LinearMath/Quaternion.hpp>
#include <tf2/utils.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

namespace mjnav_planners::detail
{

  namespace
  {

    void requireFrameId(const std::string &frame)
    {
      if (frame.empty() || frame.front() == '/')
      {
        throw std::invalid_argument("frame_id must be nonempty and must not start with '/'");
      }
    }

    void requireFinitePosition(const geometry_msgs::msg::Point &p)
    {
      if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z))
      {
        throw std::invalid_argument("pose position must be finite");
      }
    }

    tf2::Quaternion normalizedQuaternion(const geometry_msgs::msg::Quaternion &msg)
    {
      tf2::Quaternion q;
      tf2::fromMsg(msg, q);
      const double norm2 = q.length2();
      if (!std::isfinite(norm2) || norm2 <= std::numeric_limits<double>::min())
      {
        throw std::invalid_argument("pose orientation must be a valid quaternion");
      }
      return q.normalize();
    }

  } // namespace

  mjnav_core::GridMapView gridMapViewFromMessage(const nav_msgs::msg::OccupancyGrid &msg)
  {
    requireFrameId(msg.header.frame_id);
    const auto w = msg.info.width;
    const auto h = msg.info.height;
    const uint64_t cells = static_cast<uint64_t>(w) * h;
    // Planner node indices are int. Check dimensions and message storage before
    // exposing the raw occupancy pointer to the pure C++ search layer.
    if (w == 0 || h == 0 || cells > std::numeric_limits<int>::max() ||
        msg.data.size() != cells)
    {
      throw std::invalid_argument("invalid OccupancyGrid dimensions or data size");
    }
    requireFinitePosition(msg.info.origin.position);
    const tf2::Quaternion q = normalizedQuaternion(msg.info.origin.orientation);
    double roll = 0.0, pitch = 0.0, yaw = 0.0;
    tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);
    constexpr double kPlanarTolerance = 1e-6;
    if (std::abs(roll) > kPlanarTolerance || std::abs(pitch) > kPlanarTolerance)
    {
      throw std::invalid_argument("OccupancyGrid origin is tilted; only planar grids are supported");
    }

    mjnav_core::GridMapView view;
    view.data = msg.data.data();
    view.width = static_cast<int>(w);
    view.height = static_cast<int>(h);
    view.resolution = msg.info.resolution;
    view.origin_x = msg.info.origin.position.x;
    view.origin_y = msg.info.origin.position.y;
    view.origin_yaw = yaw;
    if (!view.validGeometry())
    {
      throw std::invalid_argument("invalid OccupancyGrid resolution or origin");
    }
    return view;
  }

  mjnav_core::Pose2D poseInFrame(const geometry_msgs::msg::PoseStamped &input,
                                 const std::string &target_frame,
                                 const tf2_ros::BufferInterface &tf_buffer)
  {
    requireFrameId(input.header.frame_id);
    requireFrameId(target_frame);
    requireFinitePosition(input.pose.position);

    geometry_msgs::msg::PoseStamped pose = input;
    pose.pose.orientation = tf2::toMsg(normalizedQuaternion(pose.pose.orientation));
    if (pose.header.frame_id != target_frame)
    {
      // Do not block on ROS time (which may be paused in simulation). The TF
      // listener fills the buffer independently; an unavailable transform is
      // reported to the caller and the goal can be retried.
      pose = tf_buffer.transform(pose, target_frame);
    }
    requireFinitePosition(pose.pose.position);
    return {pose.pose.position.x, pose.pose.position.y,
            tf2::getYaw(normalizedQuaternion(pose.pose.orientation))};
  }

} // namespace mjnav_planners::detail
