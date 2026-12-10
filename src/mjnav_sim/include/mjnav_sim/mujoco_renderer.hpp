#pragma once

#include <GLFW/glfw3.h>
#include <mujoco/mujoco.h>

#include <functional>
#include <mutex>
#include <string>
#include <vector>

namespace mjnav_sim
{

  struct PathPoint3D
  {
    double x{0.0};
    double y{0.0};
    double z{0.0};
  };

  struct RenderPaths
  {
    std::vector<PathPoint3D> trajectory;
    std::vector<PathPoint3D> global_path;
    std::vector<PathPoint3D> local_path;
    std::vector<PathPoint3D> reference_path;
    std::vector<PathPoint3D> drawn_path;

    bool has_goal{false};
    double goal_x{0.0};
    double goal_y{0.0};
    double goal_yaw{0.0};
  };

  struct RenderHudState
  {
    std::string world_name;
    std::string robot_name;
    double sim_time{0.0};
    double x{0.0};
    double y{0.0};
    double yaw{0.0};
    double v{0.0};
    double omega{0.0};
    bool collision{false};
    bool paused{false};
  };

  struct ViewerCallbacks
  {
    std::function<void()> on_reset;
    std::function<void()> on_clear_trajectory;
    std::function<void()> on_clear_drawn_path;
    std::function<void()> on_toggle_pause;
    std::function<void(double, double)> on_add_drawn_point;
    std::function<void(double, double)> on_set_goal_point;
  };

  class MujocoRenderer
  {
  public:
    MujocoRenderer() = default;
    ~MujocoRenderer();

    MujocoRenderer(const MujocoRenderer &) = delete;
    MujocoRenderer &operator=(const MujocoRenderer &) = delete;

    bool init(const mjModel *m,
              const std::string &title,
              int width,
              int height,
              double lookat_x,
              double lookat_y,
              double distance,
              double elevation,
              double azimuth,
              bool camera_follow,
              ViewerCallbacks callbacks);

    void shutdown();

    bool isInitialized() const noexcept { return initialized_; }
    bool isOpen() const noexcept;

    void renderOnce(const mjModel *m,
                    const mjData *d,
                    std::mutex &sim_mutex,
                    int root_qpos_adr,
                    const RenderPaths &paths,
                    const RenderHudState &hud);

    bool saveSnapshotPPM(const std::string &path);

  private:
    static void mouseButtonCallback(GLFWwindow *window, int button, int act, int mods);
    static void cursorPosCallback(GLFWwindow *window, double xpos, double ypos);
    static void scrollCallback(GLFWwindow *window, double xoffset, double yoffset);
    static void keyCallback(GLFWwindow *window, int key, int scancode, int act, int mods);

    void handleMouseButton(int button, int act, int mods);
    void handleCursorPos(double xpos, double ypos);
    void handleScroll(double xoffset, double yoffset);
    void handleKey(int key, int scancode, int act, int mods);

    void appendDecorGeoms(const RenderPaths &paths);
    void addPathCapsules(const std::vector<PathPoint3D> &pts,
                         double z_override,
                         double radius,
                         const float rgba[4],
                         bool add_endpoints,
                         bool add_waypoints);
    void addSphereGeom(double x, double y, double z, double radius, const float rgba[4]);

    GLFWwindow *window_{nullptr};
    mjvCamera cam_{};
    mjvOption opt_{};
    mjvScene scn_{};
    mjrContext con_{};
    const mjModel *model_{nullptr};

    ViewerCallbacks callbacks_;
    bool initialized_{false};
    bool follow_robot_{false};
    bool top_down_mode_{false};
    bool show_paths_{true};

    bool button_left_{false};
    bool button_middle_{false};
    bool button_right_{false};
    double lastx_{0.0};
    double lasty_{0.0};

    enum class PendingPickMode
    {
      None,
      DrawPoint,
      GoalPoint
    };
    PendingPickMode pending_pick_mode_{PendingPickMode::None};
    double pending_pick_relx_{0.0};
    double pending_pick_rely_{0.0};

    mjrRect last_viewport_{0, 0, 0, 0};
  };

} // namespace mjnav_sim
