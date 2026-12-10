#pragma once

#include <string>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <tf2_ros/buffer_interface.hpp>

#include "mjnav_core/pnc_types.hpp"

namespace mjnav_planners::detail
{

    // The caller must keep the OccupancyGrid message alive while using this view.
    // Throws std::invalid_argument for invalid or non-planar maps.
    mjnav_core::GridMapView gridMapViewFromMessage(const nav_msgs::msg::OccupancyGrid &msg);

    // Express the pose in the map message's frame at the input pose's timestamp.
    // A zero timestamp follows TF2's latest-transform convention. Missing transforms
    // throw rather than silently treating unrelated coordinates as identical.
    mjnav_core::Pose2D poseInFrame(const geometry_msgs::msg::PoseStamped &input,
                                   const std::string &target_frame,
                                   const tf2_ros::BufferInterface &tf_buffer);

} // namespace mjnav_planners::detail
