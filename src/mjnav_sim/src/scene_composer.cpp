#include "mjnav_sim/scene_composer.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>

namespace mjnav_sim
{

  namespace
  {

    std::string toLower(std::string s)
    {
      std::transform(s.begin(), s.end(), s.begin(),
                     [](unsigned char c)
                     { return static_cast<char>(std::tolower(c)); });
      return s;
    }

    int findObjId(const mjModel *m, mjtObj type, const std::string &prefix, const char *name)
    {
      if (!prefix.empty())
      {
        const std::string prefixed = prefix + name;
        int id = mj_name2id(m, type, prefixed.c_str());
        if (id >= 0)
          return id;
      }
      return mj_name2id(m, type, name);
    }

    bool detectBarnWorld(mjSpec *world_spec)
    {
      mjsBody *world_body = mjs_findBody(world_spec, "world");
      if (!world_body)
        return false;

      int cyl_count = 0;
      double min_x = std::numeric_limits<double>::infinity();
      double max_x = -std::numeric_limits<double>::infinity();
      double min_y = std::numeric_limits<double>::infinity();
      double max_y = -std::numeric_limits<double>::infinity();

      for (mjsElement *el = mjs_firstChild(world_body, mjOBJ_GEOM, 0); el != nullptr;
           el = mjs_nextChild(world_body, el, 0))
      {
        mjsGeom *geom = mjs_asGeom(el);
        if (!geom)
          continue;
        if (geom->type == mjGEOM_CYLINDER)
        {
          ++cyl_count;
          min_x = std::min(min_x, geom->pos[0]);
          max_x = std::max(max_x, geom->pos[0]);
          min_y = std::min(min_y, geom->pos[1]);
          max_y = std::max(max_y, geom->pos[1]);
        }
      }

      return cyl_count >= 50 && min_x >= -4.65 && max_x <= 0.15 && min_y >= 0.0 && max_y <= 9.8;
    }

  } // namespace

  RobotType parseRobotType(const std::string &type_str)
  {
    const std::string lower = toLower(type_str);
    if (lower.empty() || lower == "auto")
      return RobotType::Auto;
    if (lower == "ddr" || lower == "diff" || lower == "differential")
      return RobotType::DDR;
    if (lower == "ackermann" || lower == "car" || lower == "ack")
      return RobotType::Ackermann;
    throw std::runtime_error("Unsupported robot_type '" + type_str +
                             "'. Expected 'auto', 'ddr', or 'ackermann'.");
  }

  std::string robotTypeName(RobotType type)
  {
    switch (type)
    {
    case RobotType::Auto:
      return "auto";
    case RobotType::DDR:
      return "ddr";
    case RobotType::Ackermann:
      return "ackermann";
    }
    return "unknown";
  }

  ComposedScene SceneComposer::compose(const SceneConfig &cfg)
  {
    if (cfg.world_xml.empty())
    {
      throw std::runtime_error("SceneConfig.world_xml must not be empty.");
    }

    char err[1024] = {0};
    mjSpec *world_spec = mj_parseXML(cfg.world_xml.c_str(), nullptr, err, sizeof(err));
    if (!world_spec)
    {
      throw std::runtime_error("Failed to parse world XML '" + cfg.world_xml + "': " + err);
    }

    ComposedScene scene;
    scene.is_barn_world = detectBarnWorld(world_spec);

    constexpr double kPi = 3.14159265358979323846;
    double sx = cfg.spawn_x;
    double sy = cfg.spawn_y;
    double syaw = cfg.spawn_yaw;
    if (cfg.auto_spawn)
    {
      if (scene.is_barn_world)
      {
        sx = -2.25;
        sy = 3.0;
        syaw = 0.5 * kPi;
      }
      else
      {
        sx = 0.0;
        sy = 0.0;
        syaw = 0.0;
      }
    }

    mjModel *m = nullptr;
    if (!cfg.robot_xml.empty())
    {
      char rerr[1024] = {0};
      mjSpec *robot_spec = mj_parseXML(cfg.robot_xml.c_str(), nullptr, rerr, sizeof(rerr));
      if (!robot_spec)
      {
        mj_deleteSpec(world_spec);
        throw std::runtime_error("Failed to parse robot XML '" + cfg.robot_xml + "': " + rerr);
      }

      mjsBody *world_body = mjs_findBody(world_spec, "world");
      mjsBody *robot_world = mjs_findBody(robot_spec, "world");
      mjsElement *robot_body_el =
          robot_world ? mjs_firstChild(robot_world, mjOBJ_BODY, 0) : nullptr;
      if (!world_body || !robot_body_el)
      {
        mj_deleteSpec(robot_spec);
        mj_deleteSpec(world_spec);
        throw std::runtime_error("Robot XML '" + cfg.robot_xml +
                                 "' does not contain a root robot body under <worldbody>.");
      }

      mjsFrame *attach_frame = mjs_addFrame(world_body, nullptr);
      if (!attach_frame)
      {
        mj_deleteSpec(robot_spec);
        mj_deleteSpec(world_spec);
        throw std::runtime_error("mjs_addFrame failed while attaching robot to world.");
      }

      attach_frame->pos[0] = sx;
      attach_frame->pos[1] = sy;
      attach_frame->pos[2] = cfg.spawn_z_offset;
      // Set unit quaternion directly so frame orientation is invariant to compiler angle units.
      attach_frame->quat[0] = std::cos(0.5 * syaw);
      attach_frame->quat[1] = 0.0;
      attach_frame->quat[2] = 0.0;
      attach_frame->quat[3] = std::sin(0.5 * syaw);

      // Adopt robot's integrator/timestep/gravity so actuator dynamics remain numerically stable.
      world_spec->option.integrator = robot_spec->option.integrator;
      world_spec->option.timestep = robot_spec->option.timestep;
      world_spec->option.gravity[2] = robot_spec->option.gravity[2];

      scene.robot_prefix = "robot/";
      if (!mjs_attach(attach_frame->element, robot_body_el, scene.robot_prefix.c_str(), ""))
      {
        const char *spec_err = mjs_getError(world_spec);
        std::string msg = spec_err ? spec_err : "unknown mjs_attach error";
        mj_deleteSpec(robot_spec);
        mj_deleteSpec(world_spec);
        throw std::runtime_error("mjs_attach failed: " + msg);
      }

      m = mj_compile(world_spec, nullptr);
      if (!m)
      {
        const char *spec_err = mjs_getError(world_spec);
        std::string msg = spec_err ? spec_err : "unknown mj_compile error";
        mj_deleteSpec(robot_spec);
        mj_deleteSpec(world_spec);
        throw std::runtime_error("mj_compile failed after attaching robot: " + msg);
      }

      mj_deleteSpec(robot_spec);
      mj_deleteSpec(world_spec);
    }
    else
    {
      m = mj_compile(world_spec, nullptr);
      if (!m)
      {
        const char *spec_err = mjs_getError(world_spec);
        std::string msg = spec_err ? spec_err : "unknown mj_compile error";
        mj_deleteSpec(world_spec);
        throw std::runtime_error("mj_compile failed for standalone world: " + msg);
      }
      mj_deleteSpec(world_spec);
    }

    scene.model = m;

    // Locate root freejoint.
    scene.root_jnt_id = findObjId(m, mjOBJ_JOINT, scene.robot_prefix, "root");
    if (scene.root_jnt_id < 0)
    {
      for (int j = 0; j < m->njnt; ++j)
      {
        if (m->jnt_type[j] == mjJNT_FREE)
        {
          scene.root_jnt_id = j;
          break;
        }
      }
    }
    if (scene.root_jnt_id < 0 || m->jnt_type[scene.root_jnt_id] != mjJNT_FREE)
    {
      mj_deleteModel(m);
      throw std::runtime_error("Compiled scene does not contain a freejoint for the robot base.");
    }

    scene.root_body_id = m->jnt_bodyid[scene.root_jnt_id];
    scene.root_qpos_adr = m->jnt_qposadr[scene.root_jnt_id];
    scene.root_dof_adr = m->jnt_dofadr[scene.root_jnt_id];

    // For standalone worlds (where robot was not attached via frame), apply explicit spawn if requested.
    if (cfg.robot_xml.empty() && !cfg.auto_spawn)
    {
      m->qpos0[scene.root_qpos_adr + 0] = sx;
      m->qpos0[scene.root_qpos_adr + 1] = sy;
      m->qpos0[scene.root_qpos_adr + 2] += cfg.spawn_z_offset;
      m->qpos0[scene.root_qpos_adr + 3] = std::cos(0.5 * syaw);
      m->qpos0[scene.root_qpos_adr + 4] = 0.0;
      m->qpos0[scene.root_qpos_adr + 5] = 0.0;
      m->qpos0[scene.root_qpos_adr + 6] = std::sin(0.5 * syaw);
    }

    scene.spawn_x = m->qpos0[scene.root_qpos_adr + 0];
    scene.spawn_y = m->qpos0[scene.root_qpos_adr + 1];
    scene.spawn_z = m->qpos0[scene.root_qpos_adr + 2];
    {
      const double qw = m->qpos0[scene.root_qpos_adr + 3];
      const double qx = m->qpos0[scene.root_qpos_adr + 4];
      const double qy = m->qpos0[scene.root_qpos_adr + 5];
      const double qz = m->qpos0[scene.root_qpos_adr + 6];
      scene.spawn_yaw = std::atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz));
    }

    // Locate actuators and resolve robot type.
    scene.left_wheel_act_id = findObjId(m, mjOBJ_ACTUATOR, scene.robot_prefix, "left_wheel_vel");
    scene.right_wheel_act_id = findObjId(m, mjOBJ_ACTUATOR, scene.robot_prefix, "right_wheel_vel");
    scene.drive_vel_act_id = findObjId(m, mjOBJ_ACTUATOR, scene.robot_prefix, "drive_vel");
    scene.steer_pos_act_id = findObjId(m, mjOBJ_ACTUATOR, scene.robot_prefix, "steer_pos");

    const bool has_ddr = (scene.left_wheel_act_id >= 0 && scene.right_wheel_act_id >= 0);
    const bool has_ackermann = (scene.drive_vel_act_id >= 0 && scene.steer_pos_act_id >= 0);

    if (cfg.robot_type == RobotType::Auto)
    {
      if (has_ddr)
      {
        scene.resolved_type = RobotType::DDR;
      }
      else if (has_ackermann)
      {
        scene.resolved_type = RobotType::Ackermann;
      }
      else
      {
        mj_deleteModel(m);
        throw std::runtime_error(
            "Could not auto-detect robot actuators (expected left_wheel_vel/right_wheel_vel or "
            "drive_vel/steer_pos).");
      }
    }
    else if (cfg.robot_type == RobotType::DDR)
    {
      if (!has_ddr)
      {
        mj_deleteModel(m);
        throw std::runtime_error("Requested robot_type='ddr' but DDR actuators were not found.");
      }
      scene.resolved_type = RobotType::DDR;
    }
    else
    {
      if (!has_ackermann)
      {
        mj_deleteModel(m);
        throw std::runtime_error(
            "Requested robot_type='ackermann' but Ackermann actuators were not found.");
      }
      scene.resolved_type = RobotType::Ackermann;
    }

    // Classify geoms into floor, static world obstacles, and robot bodies.
    double min_ox = std::numeric_limits<double>::infinity();
    double max_ox = -std::numeric_limits<double>::infinity();
    double min_oy = std::numeric_limits<double>::infinity();
    double max_oy = -std::numeric_limits<double>::infinity();

    for (int g = 0; g < m->ngeom; ++g)
    {
      if (m->geom_type[g] == mjGEOM_PLANE)
      {
        scene.floor_geom_ids.push_back(g);
      }
      else if (m->geom_bodyid[g] == 0)
      {
        scene.obstacle_geom_ids.push_back(g);
        min_ox = std::min(min_ox, m->geom_pos[3 * g + 0]);
        max_ox = std::max(max_ox, m->geom_pos[3 * g + 0]);
        min_oy = std::min(min_oy, m->geom_pos[3 * g + 1]);
        max_oy = std::max(max_oy, m->geom_pos[3 * g + 1]);
      }
      else
      {
        scene.robot_geom_ids.push_back(g);
      }
    }

    if (scene.is_barn_world)
    {
      scene.world_center_x = -2.25;
      scene.world_center_y = 5.2;
    }
    else if (!scene.obstacle_geom_ids.empty())
    {
      scene.world_center_x = 0.5 * (min_ox + max_ox);
      scene.world_center_y = 0.5 * (min_oy + max_oy);
    }
    else
    {
      scene.world_center_x = scene.spawn_x;
      scene.world_center_y = scene.spawn_y;
    }

    return scene;
  }

} // namespace mjnav_sim
