#include "mjnav_sim/mujoco_renderer.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <sstream>
#include <utility>
#include <vector>

namespace mjnav_sim
{

  namespace
  {

    constexpr int kMaxSceneGeoms = 10000;
    constexpr int kReservedGeomMargin = 16;

    void noopErrorCallback(int, const char *) {}

  } // namespace

  MujocoRenderer::~MujocoRenderer() { shutdown(); }

  bool MujocoRenderer::init(const mjModel *m,
                            const std::string &title,
                            int width,
                            int height,
                            double lookat_x,
                            double lookat_y,
                            double distance,
                            double elevation,
                            double azimuth,
                            bool camera_follow,
                            ViewerCallbacks callbacks)
  {
    if (!m)
      return false;
    model_ = m;
    callbacks_ = std::move(callbacks);
    follow_robot_ = camera_follow;

    glfwSetErrorCallback(noopErrorCallback);
    if (!glfwInit())
    {
      return false;
    }

    window_ = glfwCreateWindow(width, height, title.c_str(), nullptr, nullptr);
    if (!window_)
    {
      glfwTerminate();
      return false;
    }

    glfwMakeContextCurrent(window_);
    glfwSwapInterval(1);

    mjv_defaultCamera(&cam_);
    mjv_defaultOption(&opt_);
    mjv_defaultScene(&scn_);
    mjr_defaultContext(&con_);

    cam_.type = mjCAMERA_FREE;
    cam_.lookat[0] = lookat_x;
    cam_.lookat[1] = lookat_y;
    cam_.lookat[2] = 0.05;
    cam_.distance = distance;
    cam_.elevation = elevation;
    cam_.azimuth = azimuth;

    mjv_makeScene(m, &scn_, kMaxSceneGeoms);
    mjr_makeContext(m, &con_, mjFONTSCALE_150);

    glfwSetWindowUserPointer(window_, this);
    glfwSetMouseButtonCallback(window_, &MujocoRenderer::mouseButtonCallback);
    glfwSetCursorPosCallback(window_, &MujocoRenderer::cursorPosCallback);
    glfwSetScrollCallback(window_, &MujocoRenderer::scrollCallback);
    glfwSetKeyCallback(window_, &MujocoRenderer::keyCallback);

    initialized_ = true;
    return true;
  }

  void MujocoRenderer::shutdown()
  {
    if (!initialized_)
      return;
    mjr_freeContext(&con_);
    mjv_freeScene(&scn_);
    if (window_)
    {
      glfwDestroyWindow(window_);
      window_ = nullptr;
    }
    glfwTerminate();
    initialized_ = false;
  }

  bool MujocoRenderer::isOpen() const noexcept
  {
    return initialized_ && window_ && !glfwWindowShouldClose(window_);
  }

  void MujocoRenderer::renderOnce(const mjModel *m,
                                  const mjData *d,
                                  std::mutex &sim_mutex,
                                  int root_qpos_adr,
                                  const RenderPaths &paths,
                                  const RenderHudState &hud)
  {
    if (!isOpen() || !m || !d)
      return;

    glfwPollEvents();

    int win_w = 1, win_h = 1;
    glfwGetWindowSize(window_, &win_w, &win_h);
    int fb_w = 1, fb_h = 1;
    glfwGetFramebufferSize(window_, &fb_w, &fb_h);
    last_viewport_ = {0, 0, fb_w, fb_h};

    PendingPickMode pick_mode = PendingPickMode::None;
    double pick_x = 0.0;
    double pick_y = 0.0;
    bool pick_valid = false;

    {
      std::lock_guard<std::mutex> lk(sim_mutex);
      if (follow_robot_ && root_qpos_adr >= 0 && root_qpos_adr + 1 < m->nq)
      {
        cam_.lookat[0] = d->qpos[root_qpos_adr + 0];
        cam_.lookat[1] = d->qpos[root_qpos_adr + 1];
      }

      mjv_updateScene(m, const_cast<mjData *>(d), &opt_, nullptr, &cam_, mjCAT_ALL, &scn_);

      if (pending_pick_mode_ != PendingPickMode::None && win_h > 0)
      {
        mjtNum selpnt[3] = {0.0, 0.0, 0.0};
        int geomid[1] = {-1};
        int flexid[1] = {-1};
        int skinid[1] = {-1};
        const double aspect = static_cast<double>(fb_w) / std::max(1, fb_h);
        const int sel_body = mjv_select(m, d, &opt_, aspect, pending_pick_relx_, pending_pick_rely_,
                                        &scn_, selpnt, geomid, flexid, skinid);
        if (sel_body >= 0 && std::isfinite(selpnt[0]) && std::isfinite(selpnt[1]))
        {
          pick_mode = pending_pick_mode_;
          pick_x = selpnt[0];
          pick_y = selpnt[1];
          pick_valid = true;
        }
        pending_pick_mode_ = PendingPickMode::None;
      }
    }

    if (pick_valid)
    {
      if (pick_mode == PendingPickMode::DrawPoint && callbacks_.on_add_drawn_point)
      {
        callbacks_.on_add_drawn_point(pick_x, pick_y);
      }
      else if (pick_mode == PendingPickMode::GoalPoint && callbacks_.on_set_goal_point)
      {
        callbacks_.on_set_goal_point(pick_x, pick_y);
      }
    }

    if (show_paths_)
    {
      appendDecorGeoms(paths);
    }

    mjr_render(last_viewport_, &scn_, &con_);

    char left_buf[512];
    std::snprintf(
        left_buf, sizeof(left_buf),
        "World: %s\nRobot: %s\nTime:  %.2f s  [%s]\nPose:  (%.2f, %.2f) m  yaw=%.2f rad\n"
        "Cmd:   v=%.2f m/s  w=%.2f rad/s\nPaths: ref=%zu  traj=%zu  global=%zu  local=%zu  drawn=%zu",
        hud.world_name.c_str(), hud.robot_name.c_str(), hud.sim_time,
        hud.collision ? "COLLISION!" : (hud.paused ? "PAUSED" : "RUNNING"), hud.x, hud.y, hud.yaw,
        hud.v, hud.omega, paths.reference_path.size(), paths.trajectory.size(),
        paths.global_path.size(), paths.local_path.size(), paths.drawn_path.size());

    const char *help_buf =
        "Shift+LClick: Draw | Ctrl+LClick: Goal | F: Follow | T: Top | V: Paths | Space: Pause | "
        "R: Reset | C/X: Clear";

    mjr_overlay(mjFONT_NORMAL, mjGRID_TOPLEFT, last_viewport_, left_buf, nullptr, &con_);
    mjr_overlay(mjFONT_NORMAL, mjGRID_BOTTOMLEFT, last_viewport_, help_buf, nullptr, &con_);

    glfwSwapBuffers(window_);
  }

  bool MujocoRenderer::saveSnapshotPPM(const std::string &path)
  {
    if (!isOpen() || last_viewport_.width <= 0 || last_viewport_.height <= 0)
    {
      return false;
    }
    const int w = last_viewport_.width;
    const int h = last_viewport_.height;
    std::vector<unsigned char> rgb(static_cast<size_t>(w) * h * 3);
    mjr_readPixels(rgb.data(), nullptr, last_viewport_, &con_);

    std::ofstream out(path, std::ios::binary);
    if (!out.is_open())
      return false;
    out << "P6\n"
        << w << " " << h << "\n255\n";
    // OpenGL origin is bottom-left; flip rows so image top is row 0.
    for (int row = h - 1; row >= 0; --row)
    {
      out.write(reinterpret_cast<const char *>(rgb.data() + static_cast<size_t>(row) * w * 3),
                static_cast<std::streamsize>(w) * 3);
    }
    return out.good();
  }

  void MujocoRenderer::appendDecorGeoms(const RenderPaths &paths)
  {
    static constexpr float kRefColor[4] = {0.15f, 0.68f, 1.00f, 0.85f};
    static constexpr float kTrajColor[4] = {0.10f, 0.90f, 0.35f, 0.95f};
    static constexpr float kGlobalColor[4] = {1.00f, 0.55f, 0.05f, 0.95f};
    static constexpr float kLocalColor[4] = {0.95f, 0.15f, 0.85f, 0.95f};
    static constexpr float kDrawnColor[4] = {1.00f, 0.92f, 0.10f, 0.98f};
    static constexpr float kGoalColor[4] = {0.95f, 0.20f, 0.20f, 0.95f};

    addPathCapsules(paths.reference_path, 0.035, 0.018, kRefColor, true, false);
    addPathCapsules(paths.trajectory, 0.045, 0.020, kTrajColor, false, false);
    addPathCapsules(paths.global_path, 0.060, 0.024, kGlobalColor, true, false);
    addPathCapsules(paths.local_path, 0.075, 0.022, kLocalColor, false, false);
    addPathCapsules(paths.drawn_path, 0.085, 0.024, kDrawnColor, true, true);

    if (paths.has_goal && scn_.ngeom < scn_.maxgeom - 4)
    {
      const mjtNum p_bot[3] = {paths.goal_x, paths.goal_y, 0.02};
      const mjtNum p_top[3] = {paths.goal_x, paths.goal_y, 0.42};
      mjvGeom *post = &scn_.geoms[scn_.ngeom++];
      mjv_initGeom(post, mjGEOM_CYLINDER, nullptr, nullptr, nullptr, kGoalColor);
      post->category = mjCAT_DECOR;
      mjv_connector(post, mjGEOM_CYLINDER, 0.045, p_bot, p_top);

      const mjtNum arrow_from[3] = {paths.goal_x, paths.goal_y, 0.36};
      const mjtNum arrow_to[3] = {paths.goal_x + 0.35 * std::cos(paths.goal_yaw),
                                  paths.goal_y + 0.35 * std::sin(paths.goal_yaw), 0.36};
      mjvGeom *arrow = &scn_.geoms[scn_.ngeom++];
      mjv_initGeom(arrow, mjGEOM_CAPSULE, nullptr, nullptr, nullptr, kGoalColor);
      arrow->category = mjCAT_DECOR;
      mjv_connector(arrow, mjGEOM_CAPSULE, 0.022, arrow_from, arrow_to);
    }
  }

  void MujocoRenderer::addPathCapsules(const std::vector<PathPoint3D> &pts,
                                       double z_override,
                                       double radius,
                                       const float rgba[4],
                                       bool add_endpoints,
                                       bool add_waypoints)
  {
    if (pts.empty() || scn_.ngeom >= scn_.maxgeom - kReservedGeomMargin)
      return;

    if (pts.size() == 1)
    {
      addSphereGeom(pts.front().x, pts.front().y, z_override, radius * 2.2, rgba);
      return;
    }

    const int budget = std::max(1, (scn_.maxgeom - kReservedGeomMargin) - scn_.ngeom);
    const size_t n_seg = pts.size() - 1;
    const size_t stride =
        std::max<size_t>(1, (n_seg + static_cast<size_t>(budget) - 1) / static_cast<size_t>(budget));

    size_t prev_idx = 0;
    for (size_t i = stride; i < pts.size(); i += stride)
    {
      if (scn_.ngeom >= scn_.maxgeom - kReservedGeomMargin)
        break;
      const auto &a = pts[prev_idx];
      const auto &b = pts[i];
      const double dist = std::hypot(b.x - a.x, b.y - a.y);
      if (dist > 1e-4)
      {
        const mjtNum from[3] = {a.x, a.y, z_override};
        const mjtNum to[3] = {b.x, b.y, z_override};
        mjvGeom *g = &scn_.geoms[scn_.ngeom++];
        mjv_initGeom(g, mjGEOM_CAPSULE, nullptr, nullptr, nullptr, rgba);
        g->category = mjCAT_DECOR;
        mjv_connector(g, mjGEOM_CAPSULE, radius, from, to);
      }
      prev_idx = i;
    }

    if (prev_idx != pts.size() - 1 && scn_.ngeom < scn_.maxgeom - kReservedGeomMargin)
    {
      const auto &a = pts[prev_idx];
      const auto &b = pts.back();
      if (std::hypot(b.x - a.x, b.y - a.y) > 1e-4)
      {
        const mjtNum from[3] = {a.x, a.y, z_override};
        const mjtNum to[3] = {b.x, b.y, z_override};
        mjvGeom *g = &scn_.geoms[scn_.ngeom++];
        mjv_initGeom(g, mjGEOM_CAPSULE, nullptr, nullptr, nullptr, rgba);
        g->category = mjCAT_DECOR;
        mjv_connector(g, mjGEOM_CAPSULE, radius, from, to);
      }
    }

    if (add_waypoints)
    {
      for (size_t i = 0; i < pts.size(); i += stride)
      {
        if (scn_.ngeom >= scn_.maxgeom - kReservedGeomMargin)
          break;
        addSphereGeom(pts[i].x, pts[i].y, z_override + 0.005, radius * 1.8, rgba);
      }
    }
    else if (add_endpoints)
    {
      static constexpr float kStartGreen[4] = {0.10f, 0.95f, 0.25f, 0.98f};
      addSphereGeom(pts.front().x, pts.front().y, z_override + 0.01, radius * 2.2, kStartGreen);
      addSphereGeom(pts.back().x, pts.back().y, z_override + 0.01, radius * 2.2, rgba);
    }
  }

  void MujocoRenderer::addSphereGeom(
      double x, double y, double z, double radius, const float rgba[4])
  {
    if (scn_.ngeom >= scn_.maxgeom - kReservedGeomMargin)
      return;
    const mjtNum size[3] = {radius, 0.0, 0.0};
    const mjtNum pos[3] = {x, y, z};
    mjvGeom *g = &scn_.geoms[scn_.ngeom++];
    mjv_initGeom(g, mjGEOM_SPHERE, size, pos, nullptr, rgba);
    g->category = mjCAT_DECOR;
  }

  void MujocoRenderer::mouseButtonCallback(GLFWwindow *window, int button, int act, int mods)
  {
    if (auto *self = static_cast<MujocoRenderer *>(glfwGetWindowUserPointer(window)))
    {
      self->handleMouseButton(button, act, mods);
    }
  }

  void MujocoRenderer::cursorPosCallback(GLFWwindow *window, double xpos, double ypos)
  {
    if (auto *self = static_cast<MujocoRenderer *>(glfwGetWindowUserPointer(window)))
    {
      self->handleCursorPos(xpos, ypos);
    }
  }

  void MujocoRenderer::scrollCallback(GLFWwindow *window, double xoffset, double yoffset)
  {
    if (auto *self = static_cast<MujocoRenderer *>(glfwGetWindowUserPointer(window)))
    {
      self->handleScroll(xoffset, yoffset);
    }
  }

  void MujocoRenderer::keyCallback(GLFWwindow *window, int key, int scancode, int act, int mods)
  {
    if (auto *self = static_cast<MujocoRenderer *>(glfwGetWindowUserPointer(window)))
    {
      self->handleKey(key, scancode, act, mods);
    }
  }

  void MujocoRenderer::handleMouseButton(int button, int act, int mods)
  {
    glfwGetCursorPos(window_, &lastx_, &lasty_);

    if (act == GLFW_PRESS && button == GLFW_MOUSE_BUTTON_LEFT)
    {
      int win_w = 1, win_h = 1;
      glfwGetWindowSize(window_, &win_w, &win_h);
      if (win_w > 0 && win_h > 0)
      {
        if ((mods & GLFW_MOD_SHIFT) != 0)
        {
          pending_pick_mode_ = PendingPickMode::DrawPoint;
          pending_pick_relx_ = lastx_ / win_w;
          pending_pick_rely_ = 1.0 - lasty_ / win_h;
          return;
        }
        if ((mods & GLFW_MOD_CONTROL) != 0)
        {
          pending_pick_mode_ = PendingPickMode::GoalPoint;
          pending_pick_relx_ = lastx_ / win_w;
          pending_pick_rely_ = 1.0 - lasty_ / win_h;
          return;
        }
      }
    }

    button_left_ = (glfwGetMouseButton(window_, GLFW_MOUSE_BUTTON_LEFT) == GLFW_PRESS);
    button_middle_ = (glfwGetMouseButton(window_, GLFW_MOUSE_BUTTON_MIDDLE) == GLFW_PRESS);
    button_right_ = (glfwGetMouseButton(window_, GLFW_MOUSE_BUTTON_RIGHT) == GLFW_PRESS);
  }

  void MujocoRenderer::handleCursorPos(double xpos, double ypos)
  {
    if (!button_left_ && !button_middle_ && !button_right_)
      return;

    const double dx = xpos - lastx_;
    const double dy = ypos - lasty_;
    lastx_ = xpos;
    lasty_ = ypos;

    int width = 1, height = 1;
    glfwGetWindowSize(window_, &width, &height);
    if (height <= 0)
      return;

    const bool mod_shift = (glfwGetKey(window_, GLFW_KEY_LEFT_SHIFT) == GLFW_PRESS ||
                            glfwGetKey(window_, GLFW_KEY_RIGHT_SHIFT) == GLFW_PRESS);
    mjtMouse action = mjMOUSE_NONE;
    if (button_right_)
    {
      action = mod_shift ? mjMOUSE_MOVE_H : mjMOUSE_MOVE_V;
    }
    else if (button_left_)
    {
      action = mod_shift ? mjMOUSE_ROTATE_H : mjMOUSE_ROTATE_V;
    }
    else
    {
      action = mjMOUSE_ZOOM;
    }

    mjv_moveCamera(model_, action, dx / height, dy / height, &scn_, &cam_);
  }

  void MujocoRenderer::handleScroll(double /*xoffset*/, double yoffset)
  {
    mjv_moveCamera(model_, mjMOUSE_ZOOM, 0.0, -0.05 * yoffset, &scn_, &cam_);
  }

  void MujocoRenderer::handleKey(int key, int /*scancode*/, int act, int /*mods*/)
  {
    if (act != GLFW_PRESS)
      return;

    switch (key)
    {
    case GLFW_KEY_ESCAPE:
      glfwSetWindowShouldClose(window_, GLFW_TRUE);
      break;
    case GLFW_KEY_F:
      follow_robot_ = !follow_robot_;
      break;
    case GLFW_KEY_T:
      top_down_mode_ = !top_down_mode_;
      if (top_down_mode_)
      {
        cam_.elevation = -89.0;
        cam_.azimuth = 90.0;
        cam_.distance = 11.0;
      }
      else
      {
        cam_.elevation = -50.0;
        cam_.azimuth = 90.0;
        cam_.distance = 9.5;
      }
      break;
    case GLFW_KEY_V:
      show_paths_ = !show_paths_;
      break;
    case GLFW_KEY_SPACE:
      if (callbacks_.on_toggle_pause)
        callbacks_.on_toggle_pause();
      break;
    case GLFW_KEY_R:
      if (callbacks_.on_reset)
        callbacks_.on_reset();
      break;
    case GLFW_KEY_C:
      if (callbacks_.on_clear_trajectory)
        callbacks_.on_clear_trajectory();
      break;
    case GLFW_KEY_X:
      if (callbacks_.on_clear_drawn_path)
        callbacks_.on_clear_drawn_path();
      break;
    default:
      break;
    }
  }

} // namespace mjnav_sim
