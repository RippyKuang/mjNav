#include <mujoco/mujoco.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <deque>
#include <filesystem>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rosgraph_msgs/msg/clock.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/empty.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include "mjnav_sim/mujoco_renderer.hpp"
#include "mjnav_sim/scene_composer.hpp"

namespace
{

  std::string stripPrefix(const std::string &s, const std::string &prefix)
  {
    if (!prefix.empty() && s.rfind(prefix, 0) == 0)
    {
      return s.substr(prefix.size());
    }
    return s;
  }

  std::vector<mjnav_sim::PathPoint3D> extractPathPoints(const nav_msgs::msg::Path &msg)
  {
    std::vector<mjnav_sim::PathPoint3D> pts;
    pts.reserve(msg.poses.size());
    for (const auto &ps : msg.poses)
    {
      pts.push_back({ps.pose.position.x, ps.pose.position.y, ps.pose.position.z});
    }
    return pts;
  }

  void getGeomRgba(const mjModel *m, int geom_id, float out_rgba[4])
  {
    const int mat_id = m->geom_matid[geom_id];
    if (mat_id >= 0 && mat_id < m->nmat)
    {
      for (int i = 0; i < 4; ++i)
        out_rgba[i] = m->mat_rgba[4 * mat_id + i];
    }
    else
    {
      for (int i = 0; i < 4; ++i)
        out_rgba[i] = m->geom_rgba[4 * geom_id + i];
    }
    if (out_rgba[3] <= 0.01f)
    {
      out_rgba[3] = 1.0f;
    }
  }

  void populateGeomShapeAndColor(const mjModel *m,
                                 int geom_id,
                                 visualization_msgs::msg::Marker &marker,
                                 bool clip_cylinder_ground)
  {
    float rgba[4] = {0.5f, 0.5f, 0.5f, 1.0f};
    getGeomRgba(m, geom_id, rgba);
    marker.color.r = rgba[0];
    marker.color.g = rgba[1];
    marker.color.b = rgba[2];
    marker.color.a = rgba[3];

    const mjtNum *sz = m->geom_size + 3 * geom_id;
    switch (m->geom_type[geom_id])
    {
    case mjGEOM_BOX:
      marker.type = visualization_msgs::msg::Marker::CUBE;
      marker.scale.x = 2.0 * sz[0];
      marker.scale.y = 2.0 * sz[1];
      marker.scale.z = 2.0 * sz[2];
      break;
    case mjGEOM_SPHERE:
      marker.type = visualization_msgs::msg::Marker::SPHERE;
      marker.scale.x = 2.0 * sz[0];
      marker.scale.y = 2.0 * sz[0];
      marker.scale.z = 2.0 * sz[0];
      break;
    case mjGEOM_CYLINDER:
    case mjGEOM_CAPSULE:
    {
      marker.type = visualization_msgs::msg::Marker::CYLINDER;
      const double r = sz[0];
      const double half_h = (m->geom_type[geom_id] == mjGEOM_CAPSULE) ? (sz[1] + r) : sz[1];
      marker.scale.x = 2.0 * r;
      marker.scale.y = 2.0 * r;
      if (clip_cylinder_ground)
      {
        const double gz = marker.pose.position.z;
        const double top = gz + half_h;
        const double bot = std::max(0.0, gz - half_h);
        const double height = std::max(0.02, top - bot);
        marker.scale.z = height;
        marker.pose.position.z = bot + 0.5 * height;
      }
      else
      {
        marker.scale.z = 2.0 * half_h;
      }
      break;
    }
    default:
      marker.type = visualization_msgs::msg::Marker::CUBE;
      marker.scale.x = std::max(0.05, 2.0 * sz[0]);
      marker.scale.y = std::max(0.05, 2.0 * sz[1]);
      marker.scale.z = std::max(0.05, 2.0 * sz[2]);
      break;
    }
  }

} // namespace

class MujocoSimNode : public rclcpp::Node
{
public:
  MujocoSimNode() : Node("mujoco_sim_node")
  {
    world_xml_ = declare_parameter<std::string>("world_xml", "");
    robot_xml_ = declare_parameter<std::string>("robot_xml", "");
    const std::string robot_type_str = declare_parameter<std::string>("robot_type", "auto");

    const bool auto_spawn = declare_parameter<bool>("auto_spawn", true);
    const double spawn_x = declare_parameter<double>("spawn_x", 0.0);
    const double spawn_y = declare_parameter<double>("spawn_y", 0.0);
    const double spawn_z_offset = declare_parameter<double>("spawn_z_offset", 0.0);
    const double spawn_yaw = declare_parameter<double>("spawn_yaw", 0.0);

    wheel_radius_ = declare_parameter<double>("wheel_radius", 0.08);
    wheel_base_ = declare_parameter<double>("wheel_base", 0.36);
    ackermann_wheelbase_ = declare_parameter<double>("ackermann_wheelbase", 0.50);
    max_steer_angle_ = declare_parameter<double>("max_steer_angle", 0.55);
    ackermann_cmd_mode_ = declare_parameter<std::string>("ackermann_cmd_mode", "twist");
    actuator_delay_s_ = declare_parameter<double>("actuator_delay_s", 0.08);
    pub_rate_hz_ = declare_parameter<double>("pub_rate_hz", 50.0);
    publish_clock_ = declare_parameter<bool>("publish_clock", true);

    enable_viewer_ = declare_parameter<bool>("enable_viewer", true);
    camera_follow_ = declare_parameter<bool>("camera_follow", false);
    viewer_width_ = declare_parameter<int>("viewer_width", 1280);
    viewer_height_ = declare_parameter<int>("viewer_height", 800);

    trajectory_min_dist_ = declare_parameter<double>("trajectory_min_dist", 0.03);
    trajectory_max_points_ = declare_parameter<int>("trajectory_max_points", 5000);

    snapshot_path_ = declare_parameter<std::string>("snapshot_path", "");
    snapshot_delay_s_ = declare_parameter<double>("snapshot_delay_s", 1.5);

    if (world_xml_.empty())
    {
      throw std::runtime_error("Parameter 'world_xml' must be provided.");
    }

    mjnav_sim::SceneConfig cfg;
    cfg.world_xml = world_xml_;
    cfg.robot_xml = robot_xml_;
    cfg.robot_type = mjnav_sim::parseRobotType(robot_type_str);
    cfg.auto_spawn = auto_spawn;
    cfg.spawn_x = spawn_x;
    cfg.spawn_y = spawn_y;
    cfg.spawn_z_offset = spawn_z_offset;
    cfg.spawn_yaw = spawn_yaw;

    scene_ = mjnav_sim::SceneComposer::compose(cfg);
    m_ = scene_.model;
    d_ = mj_makeData(m_);
    if (!d_)
    {
      mj_deleteModel(m_);
      scene_.model = nullptr;
      throw std::runtime_error("mj_makeData failed.");
    }
    mj_forward(m_, d_);

    is_robot_geom_.assign(static_cast<size_t>(m_->ngeom), 0);
    is_obstacle_geom_.assign(static_cast<size_t>(m_->ngeom), 0);
    for (int g : scene_.robot_geom_ids)
      is_robot_geom_[static_cast<size_t>(g)] = 1;
    for (int g : scene_.obstacle_geom_ids)
      is_obstacle_geom_[static_cast<size_t>(g)] = 1;

    for (int j = 0; j < m_->njnt; ++j)
    {
      if (m_->jnt_type[j] == mjJNT_HINGE || m_->jnt_type[j] == mjJNT_SLIDE)
      {
        const char *jname = mj_id2name(m_, mjOBJ_JOINT, j);
        std::string name = jname ? stripPrefix(jname, scene_.robot_prefix) : ("joint_" + std::to_string(j));
        joint_ids_.push_back(j);
        joint_names_.push_back(std::move(name));
      }
    }

    world_label_ = std::filesystem::path(world_xml_).filename().string();
    robot_label_ = robot_xml_.empty()
                       ? ("embedded (" + mjnav_sim::robotTypeName(scene_.resolved_type) + ")")
                       : (std::filesystem::path(robot_xml_).filename().string() + " (" +
                          mjnav_sim::robotTypeName(scene_.resolved_type) + ")");

    // Record initial spawn position in trajectory.
    trajectory_pts_.push_back({scene_.spawn_x, scene_.spawn_y, 0.04});

    // Subscriptions.
    cmd_sub_ = create_subscription<geometry_msgs::msg::Twist>(
        "/cmd_vel", 10, [this](const geometry_msgs::msg::Twist::SharedPtr msg)
        {
          std::lock_guard<std::mutex> lk(sim_mutex_);
          cmd_queue_.push_back({d_->time + actuator_delay_s_, msg->linear.x, msg->angular.z}); });

    global_path_sub_ = create_subscription<nav_msgs::msg::Path>(
        "/global_path", 10, [this](const nav_msgs::msg::Path::SharedPtr msg)
        {
          {
            std::lock_guard<std::mutex> lk(path_mutex_);
            global_path_pts_ = extractPathPoints(*msg);
          }
          publishPathMarkers(); });

    local_path_sub_ = create_subscription<nav_msgs::msg::Path>(
        "/local_path", 10, [this](const nav_msgs::msg::Path::SharedPtr msg)
        {
          std::lock_guard<std::mutex> lk(path_mutex_);
          local_path_pts_ = extractPathPoints(*msg); });

    auto latched_qos = rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable();
    ref_path_sub_ = create_subscription<nav_msgs::msg::Path>(
        "/barn_reference_path", latched_qos, [this](const nav_msgs::msg::Path::SharedPtr msg)
        {
          {
            std::lock_guard<std::mutex> lk(path_mutex_);
            ref_path_pts_ = extractPathPoints(*msg);
          }
          publishPathMarkers(); });

    clicked_point_sub_ = create_subscription<geometry_msgs::msg::PointStamped>(
        "/clicked_point", 10, [this](const geometry_msgs::msg::PointStamped::SharedPtr msg)
        { addDrawnPoint(msg->point.x, msg->point.y); });

    goal_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
        "/goal_pose", 10, [this](const geometry_msgs::msg::PoseStamped::SharedPtr msg)
        {
          const auto& q = msg->pose.orientation;
          const double yaw =
              std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
          {
            std::lock_guard<std::mutex> lk(path_mutex_);
            has_goal_ = true;
            goal_x_ = msg->pose.position.x;
            goal_y_ = msg->pose.position.y;
            goal_yaw_ = yaw;
          }
          publishPathMarkers(); });

    clear_paths_sub_ = create_subscription<std_msgs::msg::Empty>(
        "/clear_paths", 10, [this](const std_msgs::msg::Empty::SharedPtr)
        {
          clearDrawnPath();
          clearTrajectory(); });

    // Publishers.
    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("/odom", 10);
    clock_pub_ = create_publisher<rosgraph_msgs::msg::Clock>("/clock", 10);
    joint_state_pub_ = create_publisher<sensor_msgs::msg::JointState>("/joint_states", 10);
    marker_pub_ = create_publisher<visualization_msgs::msg::Marker>("/robot_marker", 10);
    robot_markers_pub_ =
        create_publisher<visualization_msgs::msg::MarkerArray>("/robot_markers", 10);
    world_markers_pub_ =
        create_publisher<visualization_msgs::msg::MarkerArray>("/world_markers", latched_qos);
    traj_pub_ = create_publisher<nav_msgs::msg::Path>("/robot_trajectory", latched_qos);
    drawn_path_pub_ = create_publisher<nav_msgs::msg::Path>("/drawn_path", latched_qos);
    path_markers_pub_ =
        create_publisher<visualization_msgs::msg::MarkerArray>("/path_markers", latched_qos);
    goal_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>("/goal_pose", 10);
    collision_pub_ = create_publisher<std_msgs::msg::Bool>("/sim/collision", 10);
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

    publishWorldMarkers();
    publishTrajectoryPath(currentSimStamp());
    publishDrawnPath();
    publishPathMarkers();

    const auto period = std::chrono::duration<double>(1.0 / std::max(1.0, pub_rate_hz_));
    timer_ = create_wall_timer(
        std::chrono::duration_cast<std::chrono::nanoseconds>(period),
        std::bind(&MujocoSimNode::onTimer, this));

    RCLCPP_INFO(get_logger(),
                "MuJoCo ROS 2 simulator ready | world=%s | robot=%s | spawn=(%.2f, %.2f, %.2f) | "
                "obstacles=%zu | viewer=%s",
                world_label_.c_str(), robot_label_.c_str(), scene_.spawn_x, scene_.spawn_y,
                scene_.spawn_yaw, scene_.obstacle_geom_ids.size(),
                enable_viewer_ ? "enabled" : "disabled");
  }

  ~MujocoSimNode() override
  {
    if (timer_)
      timer_->cancel();
    std::lock_guard<std::mutex> lk(sim_mutex_);
    if (d_)
    {
      mj_deleteData(d_);
      d_ = nullptr;
    }
    if (m_)
    {
      mj_deleteModel(m_);
      m_ = nullptr;
    }
  }

  bool viewerEnabled() const noexcept { return enable_viewer_; }
  const mjModel *model() const noexcept { return m_; }
  const mjData *data() const noexcept { return d_; }
  std::mutex &simMutex() noexcept { return sim_mutex_; }
  const mjnav_sim::ComposedScene &scene() const noexcept { return scene_; }
  int viewerWidth() const noexcept { return viewer_width_; }
  int viewerHeight() const noexcept { return viewer_height_; }
  bool cameraFollow() const noexcept { return camera_follow_; }
  const std::string &snapshotPath() const noexcept { return snapshot_path_; }
  double snapshotDelayS() const noexcept { return snapshot_delay_s_; }

  mjnav_sim::ViewerCallbacks makeViewerCallbacks()
  {
    mjnav_sim::ViewerCallbacks cb;
    cb.on_reset = [this]()
    { resetSimulation(); };
    cb.on_clear_trajectory = [this]()
    { clearTrajectory(); };
    cb.on_clear_drawn_path = [this]()
    { clearDrawnPath(); };
    cb.on_toggle_pause = [this]()
    { paused_.store(!paused_.load()); };
    cb.on_add_drawn_point = [this](double x, double y)
    { addDrawnPoint(x, y); };
    cb.on_set_goal_point = [this](double x, double y)
    { publishGoalPoint(x, y); };
    return cb;
  }

  mjnav_sim::RenderPaths snapshotRenderPaths()
  {
    std::lock_guard<std::mutex> lk(path_mutex_);
    mjnav_sim::RenderPaths rp;
    rp.trajectory = trajectory_pts_;
    rp.global_path = global_path_pts_;
    rp.local_path = local_path_pts_;
    rp.reference_path = ref_path_pts_;
    rp.drawn_path = drawn_path_pts_;
    rp.has_goal = has_goal_;
    rp.goal_x = goal_x_;
    rp.goal_y = goal_y_;
    rp.goal_yaw = goal_yaw_;
    return rp;
  }

  mjnav_sim::RenderHudState snapshotHudState()
  {
    std::lock_guard<std::mutex> lk(sim_mutex_);
    mjnav_sim::RenderHudState hud;
    hud.world_name = world_label_;
    hud.robot_name = robot_label_;
    hud.sim_time = d_->time;
    const int qa = scene_.root_qpos_adr;
    hud.x = d_->qpos[qa + 0];
    hud.y = d_->qpos[qa + 1];
    const double qw = d_->qpos[qa + 3];
    const double qx = d_->qpos[qa + 4];
    const double qy = d_->qpos[qa + 5];
    const double qz = d_->qpos[qa + 6];
    hud.yaw = std::atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz));
    hud.v = active_v_;
    hud.omega = active_omega_;
    hud.collision = in_collision_;
    hud.paused = paused_.load();
    return hud;
  }

  void addDrawnPoint(double x, double y)
  {
    {
      std::lock_guard<std::mutex> lk(path_mutex_);
      drawn_path_pts_.push_back({x, y, 0.05});
    }
    publishDrawnPath();
    publishPathMarkers();
    RCLCPP_INFO(get_logger(), "Added drawn path waypoint (%.2f, %.2f) [count=%zu]", x, y,
                drawn_path_pts_.size());
  }

  void clearDrawnPath()
  {
    {
      std::lock_guard<std::mutex> lk(path_mutex_);
      drawn_path_pts_.clear();
    }
    publishDrawnPath();
    publishPathMarkers();
  }

  void clearTrajectory()
  {
    double rx = 0.0, ry = 0.0;
    {
      std::lock_guard<std::mutex> lk(sim_mutex_);
      rx = d_->qpos[scene_.root_qpos_adr + 0];
      ry = d_->qpos[scene_.root_qpos_adr + 1];
    }
    {
      std::lock_guard<std::mutex> lk(path_mutex_);
      trajectory_pts_.clear();
      trajectory_pts_.push_back({rx, ry, 0.04});
    }
    publishTrajectoryPath(currentSimStamp());
  }

  void resetSimulation()
  {
    {
      std::lock_guard<std::mutex> lk(sim_mutex_);
      clock_time_offset_ += d_->time;
      mj_resetData(m_, d_);
      mj_forward(m_, d_);
      cmd_queue_.clear();
      active_v_ = 0.0;
      active_omega_ = 0.0;
      in_collision_ = false;
    }
    {
      std::lock_guard<std::mutex> lk(path_mutex_);
      trajectory_pts_.clear();
      trajectory_pts_.push_back({scene_.spawn_x, scene_.spawn_y, 0.04});
    }
    publishTrajectoryPath(currentSimStamp());
    RCLCPP_INFO(get_logger(), "Simulation reset to spawn (%.2f, %.2f, %.2f)", scene_.spawn_x,
                scene_.spawn_y, scene_.spawn_yaw);
  }

  void publishGoalPoint(double x, double y)
  {
    double yaw = 0.0;
    {
      std::lock_guard<std::mutex> lk(sim_mutex_);
      const int qa = scene_.root_qpos_adr;
      yaw = std::atan2(y - d_->qpos[qa + 1], x - d_->qpos[qa + 0]);
    }
    geometry_msgs::msg::PoseStamped goal;
    goal.header.stamp = currentSimStamp();
    goal.header.frame_id = "map";
    goal.pose.position.x = x;
    goal.pose.position.y = y;
    goal.pose.orientation.w = std::cos(0.5 * yaw);
    goal.pose.orientation.z = std::sin(0.5 * yaw);
    goal_pub_->publish(goal);
    RCLCPP_INFO(get_logger(), "Published /goal_pose (%.2f, %.2f, yaw=%.2f)", x, y, yaw);
  }

private:
  struct DelayedCmd
  {
    double apply_time;
    double v;
    double omega;
  };

  rclcpp::Time currentSimStamp()
  {
    std::lock_guard<std::mutex> lk(sim_mutex_);
    const double t = clock_time_offset_ + (d_ ? d_->time : 0.0);
    return rclcpp::Time(static_cast<int64_t>(t * 1e9), RCL_ROS_TIME);
  }

  void applyControlLocked()
  {
    if (scene_.resolved_type == mjnav_sim::RobotType::DDR)
    {
      d_->ctrl[scene_.left_wheel_act_id] =
          (active_v_ - 0.5 * wheel_base_ * active_omega_) / wheel_radius_;
      d_->ctrl[scene_.right_wheel_act_id] =
          (active_v_ + 0.5 * wheel_base_ * active_omega_) / wheel_radius_;
    }
    else
    {
      d_->ctrl[scene_.drive_vel_act_id] = active_v_ / wheel_radius_;
      double delta = 0.0;
      if (ackermann_cmd_mode_ == "direct_steer")
      {
        delta = std::clamp(active_omega_, -max_steer_angle_, max_steer_angle_);
      }
      else
      {
        if (std::abs(active_omega_) >= 1e-6)
        {
          const double v_sign = (active_v_ >= 0.0) ? 1.0 : -1.0;
          const double v_eff =
              (std::abs(active_v_) >= 0.05) ? active_v_ : std::copysign(0.15, v_sign);
          delta = std::clamp(std::atan(ackermann_wheelbase_ * active_omega_ / v_eff),
                             -max_steer_angle_, max_steer_angle_);
        }
      }
      d_->ctrl[scene_.steer_pos_act_id] = delta;
    }
  }

  void onTimer()
  {
    nav_msgs::msg::Odometry odom;
    geometry_msgs::msg::TransformStamped tf;
    sensor_msgs::msg::JointState js;
    visualization_msgs::msg::MarkerArray robot_markers;
    rclcpp::Time sim_stamp(0, 0, RCL_ROS_TIME);
    double rx = 0.0, ry = 0.0;
    bool collision = false;

    {
      std::lock_guard<std::mutex> lk(sim_mutex_);
      if (!m_ || !d_)
        return;

      if (!paused_.load())
      {
        const int substeps =
            std::max(1, static_cast<int>(std::round((1.0 / pub_rate_hz_) / m_->opt.timestep)));
        for (int s = 0; s < substeps; ++s)
        {
          while (!cmd_queue_.empty() && cmd_queue_.front().apply_time <= d_->time + 1e-9)
          {
            active_v_ = cmd_queue_.front().v;
            active_omega_ = cmd_queue_.front().omega;
            cmd_queue_.pop_front();
          }
          applyControlLocked();
          mj_step(m_, d_);
        }
      }

      for (int i = 0; i < d_->ncon; ++i)
      {
        const int g1 = d_->contact[i].geom1;
        const int g2 = d_->contact[i].geom2;
        if (g1 >= 0 && g2 >= 0 && g1 < m_->ngeom && g2 < m_->ngeom)
        {
          if ((is_robot_geom_[static_cast<size_t>(g1)] &&
               is_obstacle_geom_[static_cast<size_t>(g2)]) ||
              (is_robot_geom_[static_cast<size_t>(g2)] &&
               is_obstacle_geom_[static_cast<size_t>(g1)]))
          {
            collision = true;
            break;
          }
        }
      }
      in_collision_ = collision;

      const double t_total = clock_time_offset_ + d_->time;
      sim_stamp = rclcpp::Time(static_cast<int64_t>(t_total * 1e9), RCL_ROS_TIME);

      const int qa = scene_.root_qpos_adr;
      const int da = scene_.root_dof_adr;
      rx = d_->qpos[qa + 0];
      ry = d_->qpos[qa + 1];
      const double rz = d_->qpos[qa + 2];
      const double qw = d_->qpos[qa + 3];
      const double qx = d_->qpos[qa + 4];
      const double qy = d_->qpos[qa + 5];
      const double qz = d_->qpos[qa + 6];
      const double yaw =
          std::atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz));

      odom.header.stamp = sim_stamp;
      odom.header.frame_id = "odom";
      odom.child_frame_id = "base_link";
      odom.pose.pose.position.x = rx;
      odom.pose.pose.position.y = ry;
      odom.pose.pose.position.z = rz;
      odom.pose.pose.orientation.w = qw;
      odom.pose.pose.orientation.x = qx;
      odom.pose.pose.orientation.y = qy;
      odom.pose.pose.orientation.z = qz;
      odom.twist.twist.linear.x =
          d_->qvel[da + 0] * std::cos(yaw) + d_->qvel[da + 1] * std::sin(yaw);
      odom.twist.twist.angular.z = d_->qvel[da + 5];

      tf.header.stamp = sim_stamp;
      tf.header.frame_id = "odom";
      tf.child_frame_id = "base_link";
      tf.transform.translation.x = rx;
      tf.transform.translation.y = ry;
      tf.transform.translation.z = rz;
      tf.transform.rotation = odom.pose.pose.orientation;

      js.header.stamp = sim_stamp;
      js.name = joint_names_;
      js.position.reserve(joint_ids_.size());
      js.velocity.reserve(joint_ids_.size());
      for (int j : joint_ids_)
      {
        js.position.push_back(d_->qpos[m_->jnt_qposadr[j]]);
        js.velocity.push_back(d_->qvel[m_->jnt_dofadr[j]]);
      }

      robot_markers.markers.reserve(scene_.robot_geom_ids.size());
      for (size_t idx = 0; idx < scene_.robot_geom_ids.size(); ++idx)
      {
        const int gid = scene_.robot_geom_ids[idx];
        visualization_msgs::msg::Marker mk;
        mk.header.stamp = sim_stamp;
        mk.header.frame_id = "odom";
        mk.ns = "mjnav_robot_geoms";
        mk.id = static_cast<int>(idx);
        mk.action = visualization_msgs::msg::Marker::ADD;
        mk.pose.position.x = d_->geom_xpos[3 * gid + 0];
        mk.pose.position.y = d_->geom_xpos[3 * gid + 1];
        mk.pose.position.z = d_->geom_xpos[3 * gid + 2];
        mjtNum gq[4] = {1.0, 0.0, 0.0, 0.0};
        mju_mat2Quat(gq, d_->geom_xmat + 9 * gid);
        mk.pose.orientation.w = gq[0];
        mk.pose.orientation.x = gq[1];
        mk.pose.orientation.y = gq[2];
        mk.pose.orientation.z = gq[3];
        populateGeomShapeAndColor(m_, gid, mk, false);
        if (collision && gid == scene_.robot_geom_ids.front())
        {
          mk.color.r = 0.95f;
          mk.color.g = 0.20f;
          mk.color.b = 0.15f;
        }
        robot_markers.markers.push_back(std::move(mk));
      }
    }

    if (publish_clock_)
    {
      rosgraph_msgs::msg::Clock clk;
      clk.clock = sim_stamp;
      clock_pub_->publish(clk);
    }

    odom_pub_->publish(odom);
    tf_broadcaster_->sendTransform(tf);
    if (!js.name.empty())
    {
      joint_state_pub_->publish(js);
    }
    publishRobotMarker(sim_stamp, collision);
    robot_markers_pub_->publish(robot_markers);

    std_msgs::msg::Bool col_msg;
    col_msg.data = collision;
    collision_pub_->publish(col_msg);
    if (collision)
    {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 500,
                           "Robot obstacle collision at sim t=%.2fs!",
                           sim_stamp.seconds());
    }

    // Append to robot trajectory when moved >= trajectory_min_dist_.
    bool traj_updated = false;
    {
      std::lock_guard<std::mutex> lk(path_mutex_);
      if (trajectory_pts_.empty() ||
          std::hypot(rx - trajectory_pts_.back().x, ry - trajectory_pts_.back().y) >=
              trajectory_min_dist_)
      {
        trajectory_pts_.push_back({rx, ry, 0.04});
        if (trajectory_max_points_ > 0 &&
            static_cast<int>(trajectory_pts_.size()) > trajectory_max_points_)
        {
          trajectory_pts_.erase(trajectory_pts_.begin());
        }
        traj_updated = true;
      }
    }
    ++tick_count_;
    if (traj_updated || (tick_count_ % 25 == 0))
    {
      publishTrajectoryPath(sim_stamp);
    }
  }

  void publishRobotMarker(const rclcpp::Time &stamp, bool collision)
  {
    visualization_msgs::msg::Marker m;
    m.header.stamp = stamp;
    m.header.frame_id = "base_link";
    m.ns = "mjnav_robot";
    m.id = 0;
    m.type = visualization_msgs::msg::Marker::CUBE;
    m.action = visualization_msgs::msg::Marker::ADD;
    if (scene_.resolved_type == mjnav_sim::RobotType::Ackermann)
    {
      m.pose.position.x = 0.25;
      m.pose.position.z = 0.03;
      m.scale.x = 0.70;
      m.scale.y = 0.24;
      m.scale.z = 0.08;
    }
    else
    {
      m.scale.x = 0.40;
      m.scale.y = 0.30;
      m.scale.z = 0.10;
    }
    m.pose.orientation.w = 1.0;
    if (collision)
    {
      m.color.r = 0.95f;
      m.color.g = 0.18f;
      m.color.b = 0.15f;
    }
    else
    {
      m.color.r = 0.16f;
      m.color.g = 0.55f;
      m.color.b = 0.88f;
    }
    m.color.a = 0.95f;
    marker_pub_->publish(m);
  }

  void publishWorldMarkers()
  {
    visualization_msgs::msg::MarkerArray arr;
    visualization_msgs::msg::Marker clear_all;
    clear_all.action = visualization_msgs::msg::Marker::DELETEALL;
    arr.markers.push_back(clear_all);

    const rclcpp::Time zero_stamp(0, 0, RCL_ROS_TIME);
    for (size_t idx = 0; idx < scene_.obstacle_geom_ids.size(); ++idx)
    {
      const int gid = scene_.obstacle_geom_ids[idx];
      visualization_msgs::msg::Marker mk;
      mk.header.stamp = zero_stamp;
      mk.header.frame_id = "map";
      mk.ns = "world_obstacles";
      mk.id = static_cast<int>(idx);
      mk.action = visualization_msgs::msg::Marker::ADD;
      mk.pose.position.x = m_->geom_pos[3 * gid + 0];
      mk.pose.position.y = m_->geom_pos[3 * gid + 1];
      mk.pose.position.z = m_->geom_pos[3 * gid + 2];
      mk.pose.orientation.w = m_->geom_quat[4 * gid + 0];
      mk.pose.orientation.x = m_->geom_quat[4 * gid + 1];
      mk.pose.orientation.y = m_->geom_quat[4 * gid + 2];
      mk.pose.orientation.z = m_->geom_quat[4 * gid + 3];
      populateGeomShapeAndColor(m_, gid, mk, true);
      arr.markers.push_back(std::move(mk));
    }
    world_markers_pub_->publish(arr);
  }

  void publishPathMsg(const rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr &pub,
                      const std::vector<mjnav_sim::PathPoint3D> &pts,
                      const rclcpp::Time &stamp)
  {
    nav_msgs::msg::Path msg;
    msg.header.stamp = stamp;
    msg.header.frame_id = "map";
    msg.poses.reserve(pts.size());
    for (size_t i = 0; i < pts.size(); ++i)
    {
      geometry_msgs::msg::PoseStamped ps;
      ps.header = msg.header;
      ps.pose.position.x = pts[i].x;
      ps.pose.position.y = pts[i].y;
      ps.pose.position.z = pts[i].z;
      double yaw = 0.0;
      if (i + 1 < pts.size())
      {
        yaw = std::atan2(pts[i + 1].y - pts[i].y, pts[i + 1].x - pts[i].x);
      }
      else if (i > 0)
      {
        yaw = std::atan2(pts[i].y - pts[i - 1].y, pts[i].x - pts[i - 1].x);
      }
      ps.pose.orientation.w = std::cos(0.5 * yaw);
      ps.pose.orientation.z = std::sin(0.5 * yaw);
      msg.poses.push_back(std::move(ps));
    }
    pub->publish(msg);
  }

  void publishTrajectoryPath(const rclcpp::Time &stamp)
  {
    std::vector<mjnav_sim::PathPoint3D> copy;
    {
      std::lock_guard<std::mutex> lk(path_mutex_);
      copy = trajectory_pts_;
    }
    publishPathMsg(traj_pub_, copy, stamp);
  }

  void publishDrawnPath()
  {
    std::vector<mjnav_sim::PathPoint3D> copy;
    {
      std::lock_guard<std::mutex> lk(path_mutex_);
      copy = drawn_path_pts_;
    }
    publishPathMsg(drawn_path_pub_, copy, rclcpp::Time(0, 0, RCL_ROS_TIME));
  }

  void publishPathMarkers()
  {
    std::vector<mjnav_sim::PathPoint3D> ref_copy, global_copy, drawn_copy;
    bool has_goal = false;
    double gx = 0.0, gy = 0.0, gyaw = 0.0;
    {
      std::lock_guard<std::mutex> lk(path_mutex_);
      ref_copy = ref_path_pts_;
      global_copy = global_path_pts_;
      drawn_copy = drawn_path_pts_;
      has_goal = has_goal_;
      gx = goal_x_;
      gy = goal_y_;
      gyaw = goal_yaw_;
    }

    visualization_msgs::msg::MarkerArray arr;
    visualization_msgs::msg::Marker clear_all;
    clear_all.action = visualization_msgs::msg::Marker::DELETEALL;
    arr.markers.push_back(clear_all);

    const rclcpp::Time stamp(0, 0, RCL_ROS_TIME);
    int next_id = 1;

    auto addEndpointSphere = [&](const mjnav_sim::PathPoint3D &pt, const std::string &ns, float r,
                                 float g, float b, double scale)
    {
      visualization_msgs::msg::Marker mk;
      mk.header.stamp = stamp;
      mk.header.frame_id = "map";
      mk.ns = ns;
      mk.id = next_id++;
      mk.type = visualization_msgs::msg::Marker::SPHERE;
      mk.action = visualization_msgs::msg::Marker::ADD;
      mk.pose.position.x = pt.x;
      mk.pose.position.y = pt.y;
      mk.pose.position.z = 0.08;
      mk.pose.orientation.w = 1.0;
      mk.scale.x = scale;
      mk.scale.y = scale;
      mk.scale.z = scale;
      mk.color.r = r;
      mk.color.g = g;
      mk.color.b = b;
      mk.color.a = 0.95f;
      arr.markers.push_back(std::move(mk));
    };

    if (!ref_copy.empty())
    {
      addEndpointSphere(ref_copy.front(), "reference_endpoints", 0.1f, 0.95f, 0.25f, 0.14);
      addEndpointSphere(ref_copy.back(), "reference_endpoints", 0.15f, 0.68f, 1.0f, 0.16);
    }
    if (!global_copy.empty())
    {
      addEndpointSphere(global_copy.front(), "global_endpoints", 0.1f, 0.95f, 0.25f, 0.14);
      addEndpointSphere(global_copy.back(), "global_endpoints", 1.0f, 0.55f, 0.05f, 0.16);
    }
    if (!drawn_copy.empty())
    {
      visualization_msgs::msg::Marker spheres;
      spheres.header.stamp = stamp;
      spheres.header.frame_id = "map";
      spheres.ns = "drawn_waypoints";
      spheres.id = next_id++;
      spheres.type = visualization_msgs::msg::Marker::SPHERE_LIST;
      spheres.action = visualization_msgs::msg::Marker::ADD;
      spheres.pose.orientation.w = 1.0;
      spheres.scale.x = 0.11;
      spheres.scale.y = 0.11;
      spheres.scale.z = 0.11;
      spheres.color.r = 1.0f;
      spheres.color.g = 0.92f;
      spheres.color.b = 0.10f;
      spheres.color.a = 0.98f;

      visualization_msgs::msg::Marker line;
      line.header = spheres.header;
      line.ns = "drawn_line";
      line.id = next_id++;
      line.type = visualization_msgs::msg::Marker::LINE_STRIP;
      line.action = visualization_msgs::msg::Marker::ADD;
      line.pose.orientation.w = 1.0;
      line.scale.x = 0.05;
      line.color = spheres.color;

      for (const auto &pt : drawn_copy)
      {
        geometry_msgs::msg::Point gp;
        gp.x = pt.x;
        gp.y = pt.y;
        gp.z = 0.09;
        spheres.points.push_back(gp);
        line.points.push_back(gp);
      }
      arr.markers.push_back(std::move(spheres));
      if (line.points.size() >= 2)
      {
        arr.markers.push_back(std::move(line));
      }
    }

    if (has_goal)
    {
      visualization_msgs::msg::Marker goal_arrow;
      goal_arrow.header.stamp = stamp;
      goal_arrow.header.frame_id = "map";
      goal_arrow.ns = "goal_pose";
      goal_arrow.id = next_id++;
      goal_arrow.type = visualization_msgs::msg::Marker::ARROW;
      goal_arrow.action = visualization_msgs::msg::Marker::ADD;
      goal_arrow.pose.position.x = gx;
      goal_arrow.pose.position.y = gy;
      goal_arrow.pose.position.z = 0.12;
      goal_arrow.pose.orientation.w = std::cos(0.5 * gyaw);
      goal_arrow.pose.orientation.z = std::sin(0.5 * gyaw);
      goal_arrow.scale.x = 0.45;
      goal_arrow.scale.y = 0.08;
      goal_arrow.scale.z = 0.08;
      goal_arrow.color.r = 0.95f;
      goal_arrow.color.g = 0.20f;
      goal_arrow.color.b = 0.20f;
      goal_arrow.color.a = 0.98f;
      arr.markers.push_back(std::move(goal_arrow));
    }

    path_markers_pub_->publish(arr);
  }

  std::string world_xml_;
  std::string robot_xml_;
  std::string world_label_;
  std::string robot_label_;

  mjnav_sim::ComposedScene scene_;
  mjModel *m_{nullptr};
  mjData *d_{nullptr};
  std::mutex sim_mutex_;

  std::vector<uint8_t> is_robot_geom_;
  std::vector<uint8_t> is_obstacle_geom_;
  std::vector<int> joint_ids_;
  std::vector<std::string> joint_names_;

  double wheel_radius_{0.08};
  double wheel_base_{0.36};
  double ackermann_wheelbase_{0.50};
  double max_steer_angle_{0.55};
  std::string ackermann_cmd_mode_{"twist"};
  double actuator_delay_s_{0.08};
  double pub_rate_hz_{50.0};
  bool publish_clock_{true};

  bool enable_viewer_{true};
  bool camera_follow_{false};
  int viewer_width_{1280};
  int viewer_height_{800};

  double trajectory_min_dist_{0.03};
  int trajectory_max_points_{5000};
  std::string snapshot_path_;
  double snapshot_delay_s_{1.5};

  std::deque<DelayedCmd> cmd_queue_;
  double active_v_{0.0};
  double active_omega_{0.0};
  double clock_time_offset_{0.0};
  bool in_collision_{false};
  std::atomic<bool> paused_{false};
  uint64_t tick_count_{0};

  std::mutex path_mutex_;
  std::vector<mjnav_sim::PathPoint3D> trajectory_pts_;
  std::vector<mjnav_sim::PathPoint3D> global_path_pts_;
  std::vector<mjnav_sim::PathPoint3D> local_path_pts_;
  std::vector<mjnav_sim::PathPoint3D> ref_path_pts_;
  std::vector<mjnav_sim::PathPoint3D> drawn_path_pts_;
  bool has_goal_{false};
  double goal_x_{0.0};
  double goal_y_{0.0};
  double goal_yaw_{0.0};

  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr global_path_sub_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr local_path_sub_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr ref_path_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr clicked_point_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr clear_paths_sub_;

  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<rosgraph_msgs::msg::Clock>::SharedPtr clock_pub_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_state_pub_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr marker_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr robot_markers_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr world_markers_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr traj_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr drawn_path_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr path_markers_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr goal_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr collision_pub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<MujocoSimNode>();

  if (node->viewerEnabled())
  {
    mjnav_sim::MujocoRenderer renderer;
    const auto &scene = node->scene();
    const double distance = scene.is_barn_world ? 10.5 : 7.5;
    const double elevation = -50.0;
    const double azimuth = 90.0;

    if (renderer.init(node->model(), "mjNav MuJoCo Simulator", node->viewerWidth(),
                      node->viewerHeight(), scene.world_center_x, scene.world_center_y, distance,
                      elevation, azimuth, node->cameraFollow(), node->makeViewerCallbacks()))
    {
      rclcpp::executors::SingleThreadedExecutor exec;
      exec.add_node(node);
      std::thread ros_thread([&exec]()
                             { exec.spin(); });

      const auto start_wall = std::chrono::steady_clock::now();
      bool snapshot_saved = node->snapshotPath().empty();

      while (rclcpp::ok() && renderer.isOpen())
      {
        const auto paths = node->snapshotRenderPaths();
        const auto hud = node->snapshotHudState();
        renderer.renderOnce(node->model(), node->data(), node->simMutex(), scene.root_qpos_adr,
                            paths, hud);

        if (!snapshot_saved)
        {
          const double elapsed =
              std::chrono::duration<double>(std::chrono::steady_clock::now() - start_wall).count();
          if (elapsed >= node->snapshotDelayS())
          {
            if (renderer.saveSnapshotPPM(node->snapshotPath()))
            {
              RCLCPP_INFO(node->get_logger(), "Saved MuJoCo render snapshot to %s",
                          node->snapshotPath().c_str());
            }
            else
            {
              RCLCPP_WARN(node->get_logger(), "Failed to save snapshot to %s",
                          node->snapshotPath().c_str());
            }
            snapshot_saved = true;
          }
        }
      }

      rclcpp::shutdown();
      if (ros_thread.joinable())
        ros_thread.join();
      renderer.shutdown();
      return 0;
    }

    RCLCPP_WARN(node->get_logger(),
                "GLFW/OpenGL viewer initialization failed (no DISPLAY?); running headless.");
  }

  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
