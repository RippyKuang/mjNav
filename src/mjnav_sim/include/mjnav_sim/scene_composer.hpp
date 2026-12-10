#pragma once

#include <mujoco/mujoco.h>

#include <string>
#include <vector>

namespace mjnav_sim
{

  enum class RobotType
  {
    Auto,
    DDR,
    Ackermann,
  };

  struct SceneConfig
  {
    std::string world_xml;
    std::string robot_xml;
    RobotType robot_type{RobotType::Auto};
    double spawn_x{0.0};
    double spawn_y{0.0};
    double spawn_z_offset{0.0};
    double spawn_yaw{0.0};
    bool auto_spawn{true};
  };

  struct ComposedScene
  {
    mjModel *model{nullptr};
    RobotType resolved_type{RobotType::DDR};
    std::string robot_prefix;

    int root_body_id{-1};
    int root_jnt_id{-1};
    int root_qpos_adr{0};
    int root_dof_adr{0};

    // DDR actuators
    int left_wheel_act_id{-1};
    int right_wheel_act_id{-1};

    // Ackermann actuators
    int drive_vel_act_id{-1};
    int steer_pos_act_id{-1};

    std::vector<int> robot_geom_ids;
    std::vector<int> obstacle_geom_ids;
    std::vector<int> floor_geom_ids;

    double spawn_x{0.0};
    double spawn_y{0.0};
    double spawn_z{0.10};
    double spawn_yaw{0.0};

    double world_center_x{0.0};
    double world_center_y{0.0};
    bool is_barn_world{false};
  };

  RobotType parseRobotType(const std::string &type_str);
  std::string robotTypeName(RobotType type);

  class SceneComposer
  {
  public:
    /**
     * @brief Compose and compile a MuJoCo scene from a world XML and optional robot XML.
     *
     * When robot_xml is non-empty, uses MuJoCo's mjSpec API (mj_parseXML + mjs_attach)
     * to attach the robot's chassis subtree onto a spawn frame in world_xml, avoiding
     * duplicate floor/light clashes and preserving radian compiler semantics.
     */
    static ComposedScene compose(const SceneConfig &cfg);
  };

} // namespace mjnav_sim
