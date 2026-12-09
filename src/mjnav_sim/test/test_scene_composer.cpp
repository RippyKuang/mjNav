#include "mjnav_sim/scene_composer.hpp"

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <stdexcept>
#include <string>

namespace {

void check(bool cond, const std::string& msg) {
  if (!cond) {
    throw std::runtime_error("Assertion failed: " + msg);
  }
}

bool checkFiniteState(const mjModel* m, const mjData* d) {
  for (int i = 0; i < m->nq; ++i) {
    if (!std::isfinite(d->qpos[i])) return false;
  }
  for (int i = 0; i < m->nv; ++i) {
    if (!std::isfinite(d->qvel[i])) return false;
  }
  return true;
}

double extractYaw(const mjData* d, int qpos_adr) {
  const double qw = d->qpos[qpos_adr + 3];
  const double qx = d->qpos[qpos_adr + 4];
  const double qy = d->qpos[qpos_adr + 5];
  const double qz = d->qpos[qpos_adr + 6];
  return std::atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz));
}

void testBarnWithDdr(const std::string& root) {
  mjnav_sim::SceneConfig cfg;
  cfg.world_xml = root + "/BARN_dataset/mjcf_worlds/world_1.xml";
  cfg.robot_xml = root + "/src/mjnav_sim/assets/ddr_robot.xml";
  cfg.robot_type = mjnav_sim::RobotType::Auto;
  cfg.auto_spawn = true;

  auto scene = mjnav_sim::SceneComposer::compose(cfg);
  check(scene.model != nullptr, "DDR scene model non-null");
  check(scene.is_barn_world, "world_1 detected as BARN world");
  check(scene.resolved_type == mjnav_sim::RobotType::DDR, "DDR auto-detected");
  check(scene.left_wheel_act_id >= 0 && scene.right_wheel_act_id >= 0, "DDR actuators present");
  check(!scene.obstacle_geom_ids.empty(), "DDR BARN world has obstacles");
  check(!scene.robot_geom_ids.empty(), "DDR robot geoms classified");

  // Verify ddr_robot.xml radian euler="1.5707963 0 0" preserved on left_wheel_geom.
  const int lwg = mj_name2id(scene.model, mjOBJ_GEOM, "robot/left_wheel_geom");
  check(lwg >= 0, "robot/left_wheel_geom found");
  const double qw = std::abs(scene.model->geom_quat[4 * lwg + 0]);
  const double qx = std::abs(scene.model->geom_quat[4 * lwg + 1]);
  check(std::abs(qw - 0.7071068) < 1e-2 && std::abs(qx - 0.7071068) < 1e-2,
        "left_wheel_geom quaternion matches 90 deg rotation (radians preserved)");

  mjData* d = mj_makeData(scene.model);
  mj_forward(scene.model, d);

  // Verify no robot-vs-obstacle collision at spawn.
  for (int i = 0; i < d->ncon; ++i) {
    const int g1 = d->contact[i].geom1;
    const int g2 = d->contact[i].geom2;
    const bool r1 = (scene.model->geom_bodyid[g1] > 0);
    const bool r2 = (scene.model->geom_bodyid[g2] > 0);
    const bool o1 = (scene.model->geom_bodyid[g1] == 0 && scene.model->geom_type[g1] != mjGEOM_PLANE);
    const bool o2 = (scene.model->geom_bodyid[g2] == 0 && scene.model->geom_type[g2] != mjGEOM_PLANE);
    check(!((r1 && o2) || (r2 && o1)), "No obstacle collision at BARN DDR spawn");
  }

  const double x0 = d->qpos[scene.root_qpos_adr + 0];
  const double y0 = d->qpos[scene.root_qpos_adr + 1];

  // Drive straight forward (+Y since yaw=+pi/2) at v=0.5 m/s for 1.5s.
  const double wheel_radius = 0.08;
  const double target_w = 0.5 / wheel_radius;
  const int steps = static_cast<int>(std::round(1.5 / scene.model->opt.timestep));
  for (int s = 0; s < steps; ++s) {
    d->ctrl[scene.left_wheel_act_id] = target_w;
    d->ctrl[scene.right_wheel_act_id] = target_w;
    mj_step(scene.model, d);
  }
  check(checkFiniteState(scene.model, d), "DDR state remains finite after 1.5s drive");

  const double dx = d->qpos[scene.root_qpos_adr + 0] - x0;
  const double dy = d->qpos[scene.root_qpos_adr + 1] - y0;
  std::cout << "[PASS] BARN world_1 + DDR: dx=" << dx << ", dy=" << dy << std::endl;
  check(dy > 0.50 && std::abs(dx) < 0.08, "DDR drove forward along +Y cleanly");

  mj_deleteData(d);
  mj_deleteModel(scene.model);
}

void testBarnWithAckermann(const std::string& root) {
  mjnav_sim::SceneConfig cfg;
  cfg.world_xml = root + "/BARN_dataset/mjcf_worlds/world_50.xml";
  cfg.robot_xml = root + "/src/mjnav_sim/assets/ackermann_robot.xml";
  cfg.robot_type = mjnav_sim::RobotType::Auto;
  cfg.auto_spawn = true;

  auto scene = mjnav_sim::SceneComposer::compose(cfg);
  check(scene.model != nullptr, "Ackermann scene model non-null");
  check(scene.is_barn_world, "world_50 detected as BARN world");
  check(scene.resolved_type == mjnav_sim::RobotType::Ackermann, "Ackermann auto-detected");
  check(scene.drive_vel_act_id >= 0 && scene.steer_pos_act_id >= 0, "Ackermann actuators present");
  check(scene.model->neq == 2, "Ackermann equality constraints preserved (neq == 2)");
  check(scene.model->ntendon == 1, "Ackermann rear_drive tendon preserved (ntendon == 1)");
  check(scene.model->nsensor == 7, "Ackermann 7 sensors preserved");

  const int steer_jnt = mj_name2id(scene.model, mjOBJ_JOINT, "robot/steer_center");
  check(steer_jnt >= 0, "robot/steer_center joint found");
  check(std::abs(scene.model->jnt_range[2 * steer_jnt + 0] - (-0.55)) < 1e-4 &&
            std::abs(scene.model->jnt_range[2 * steer_jnt + 1] - 0.55) < 1e-4,
        "steer_center range is [-0.55, 0.55] radians");

  mjData* d = mj_makeData(scene.model);
  mj_forward(scene.model, d);

  const double x0 = d->qpos[scene.root_qpos_adr + 0];
  const double y0 = d->qpos[scene.root_qpos_adr + 1];
  const double yaw0 = extractYaw(d, scene.root_qpos_adr);

  // Drive at v=0.8 m/s and omega=0.4 rad/s (delta = atan(0.5 * 0.4 / 0.8) = atan(0.25) rad) for 2.0s.
  const double v = 0.8;
  const double omega = 0.4;
  const double wheel_radius = 0.08;
  const double delta = std::atan(0.50 * omega / v);
  const int steps = static_cast<int>(std::round(2.0 / scene.model->opt.timestep));
  for (int s = 0; s < steps; ++s) {
    d->ctrl[scene.drive_vel_act_id] = v / wheel_radius;
    d->ctrl[scene.steer_pos_act_id] = delta;
    mj_step(scene.model, d);
  }
  check(checkFiniteState(scene.model, d), "Ackermann state remains finite after 2.0s turn");

  const double dist = std::hypot(d->qpos[scene.root_qpos_adr + 0] - x0,
                                 d->qpos[scene.root_qpos_adr + 1] - y0);
  const double yaw1 = extractYaw(d, scene.root_qpos_adr);
  double dyaw = yaw1 - yaw0;
  while (dyaw > M_PI) dyaw -= 2.0 * M_PI;
  while (dyaw < -M_PI) dyaw += 2.0 * M_PI;

  std::cout << "[PASS] BARN world_50 + Ackermann: dist=" << dist << ", dyaw=" << dyaw << std::endl;
  check(dist > 1.0 && dyaw > 0.30, "Ackermann drove forward and turned left cleanly");

  mj_deleteData(d);
  mj_deleteModel(scene.model);
}

void testWorldDemoStandalone(const std::string& root) {
  mjnav_sim::SceneConfig cfg;
  cfg.world_xml = root + "/src/mjnav_sim/assets/world_demo.xml";
  cfg.robot_xml = "";
  cfg.robot_type = mjnav_sim::RobotType::Auto;
  cfg.auto_spawn = true;

  auto scene = mjnav_sim::SceneComposer::compose(cfg);
  check(scene.model != nullptr, "world_demo standalone model non-null");
  check(!scene.is_barn_world, "world_demo is not BARN world");
  check(scene.resolved_type == mjnav_sim::RobotType::DDR, "world_demo DDR detected");
  check(scene.obstacle_geom_ids.size() == 3, "world_demo has 3 obstacle geoms");
  std::cout << "[PASS] world_demo standalone: obstacles=" << scene.obstacle_geom_ids.size()
            << std::endl;
  mj_deleteModel(scene.model);
}

}  // namespace

int main(int argc, char** argv) {
  std::string root = "/home/kuang/project/mjNav";
  if (argc > 1) {
    root = argv[1];
  } else if (const char* env_root = std::getenv("MJNAV_ROOT")) {
    root = env_root;
  }

  try {
    testBarnWithDdr(root);
    testBarnWithAckermann(root);
    testWorldDemoStandalone(root);
    std::cout << "All scene composer checks PASSED." << std::endl;
    return 0;
  } catch (const std::exception& e) {
    std::cerr << "TEST FAILED: " << e.what() << std::endl;
    return 1;
  }
}
