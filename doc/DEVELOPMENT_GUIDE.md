# mjNav 二次开发实战手册（Development Guide）

> 本文档面向需要在 `mjNav` 上**动手写新算法、接新车型、加传感器或做 BARN 批量评测**的开发者，提供可直接落地的模板代码、接口约束与检查清单。若需理解底层原理（ELF 符号隔离、`mjSpec` 拼装、CRTP 设计），请先阅读 [仓库架构导读 (REPO_GUIDE.md)](REPO_GUIDE.md)。

---

## 1. 开发环境与高频命令速查

### 1.1 清理 Conda 冲突的干净 Shell 环境

本机默认 Conda（Python 3.11）会与 ROS 2 Jazzy（系统 Python 3.12）冲突。建议在 `~/.bashrc` 中加一个快捷函数（或每次在干净子 shell 中执行）：

```bash
mjnav_env() {
  unset CONDA_PREFIX CONDA_DEFAULT_ENV CONDA_SHLVL
  export PATH=/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin
  source /opt/ros/jazzy/setup.bash
  if [ -f /home/kuang/project/mjNav/install/setup.bash ]; then
    source /home/kuang/project/mjNav/install/setup.bash
  fi
}
```

### 1.2 高频编译、测试与启动命令

```bash
cd /home/kuang/project/mjNav
mjnav_env

# 1. 全量编译（带调试符号与帧指针，方便 perf / Hotspot 剖析）
colcon build --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo -DCMAKE_CXX_FLAGS="-fno-omit-frame-pointer"

# 2. 单包增量编译（改算法只编 planners，秒级完成）
colcon build --packages-select mjnav_planners --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo

# 3. 跑脱离 ROS 的场景组合与物理单元测试
./build/mjnav_sim/test_scene_composer /home/kuang/project/mjNav

# 4. 启动仿真 + MuJoCo 3D + RViz2（按需切地图、车型、全局规划器）
ros2 launch mjnav_sim mjnav_sim.launch.py \
  barn_world_id:=1 robot_model:=ddr planner_type:=astar inflation_radius:=0.20

# 5. 无界面高速运行（适合离线自动化测试/跑 299 张图）
ros2 launch mjnav_sim mjnav_sim.launch.py \
  barn_world_id:=50 robot_model:=ackermann enable_viewer:=false enable_rviz:=false
```

---

## 2. 实战一：新增 CRTP 全局规划器（以 `mjnav_planners` 为例）

### 2.1 接口契约

所有全局规划器都必须继承 [BaseGlobalPlanner&lt;Derived&gt;](../src/mjnav_core/include/mjnav_core/base_global_planner.hpp)（**零虚函数表、NVI `*Impl` 模式**）：

- **必须实现**的 3 个 `public` 方法：
  - `std::string nameImpl() const`
  - `void setMapImpl(const mjnav_core::GridMapView& map)`
  - `bool planImpl(const mjnav_core::Pose2D& start, const mjnav_core::Pose2D& goal, std::vector<mjnav_core::Pose2D>& out_path, mjnav_core::PlanMetrics* metrics = nullptr)`
- **禁止**使用 `virtual` / `override`，因为 [global_planner_node.hpp](../src/mjnav_planners/include/mjnav_planners/global_planner_node.hpp#L21-L24) 会在编译期执行 `static_assert(!std::is_polymorphic_v<YourPlanner>)`。

### 2.2 可直接拷贝的最小 CRTP 模板

在 `src/mjnav_planners/include/mjnav_planners/my_planner.hpp` 新建文件：

```cpp
#pragma once

#include <chrono>
#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

#include "mjnav_core/base_global_planner.hpp"

namespace mjnav_planners {

class MyPlanner final : public mjnav_core::BaseGlobalPlanner<MyPlanner> {
 public:
  explicit MyPlanner(double inflation_radius_m = 0.22)
      : inflation_radius_m_(inflation_radius_m) {}

  std::string nameImpl() const { return "My_Planner"; }

  void setMapImpl(const mjnav_core::GridMapView& map) {
    map_ = map;
    // 注意：barn_map_node 发布的 /map 是 0.05m 未膨胀地图！
    // 请在这里预先构建膨胀栅格或 ESDF，避免在 planImpl() 里做内存分配。
    const size_t n = static_cast<size_t>(map_.width) * static_cast<size_t>(map_.height);
    inflated_.assign(n, 0);
    // ... 按 inflation_radius_m_ 填充 inflated_ ...
  }

  bool planImpl(const mjnav_core::Pose2D& start,
                const mjnav_core::Pose2D& goal,
                std::vector<mjnav_core::Pose2D>& out_path,
                mjnav_core::PlanMetrics* metrics = nullptr) {
    const auto t0 = std::chrono::steady_clock::now();
    out_path.clear();
    if (metrics) *metrics = mjnav_core::PlanMetrics{};

    int sx = 0, sy = 0, gx = 0, gy = 0;
    if (!map_.worldToGrid(start.x, start.y, sx, sy) ||
        !map_.worldToGrid(goal.x, goal.y, gx, gy)) {
      return false;
    }

    // TODO: 在此实现搜索，并将结果按起->终顺序填入 out_path（别忘了给每个点计算 theta）
    if (metrics) {
      metrics->compute_time_ms =
          std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
      metrics->success = !out_path.empty();
    }
    return !out_path.empty();
  }

 private:
  double inflation_radius_m_{0.22};
  mjnav_core::GridMapView map_;
  std::vector<uint8_t> inflated_;
};

}  // namespace mjnav_planners
```

> **JPS 实现参考**：[jps_planner.hpp](../src/mjnav_planners/include/mjnav_planners/jps_planner.hpp) 与 [jps_planner.cpp](../src/mjnav_planners/src/jps_planner.cpp) 已完成严格不切角的 JPS。A* 和 JPS 共用 [InflatedGrid](../src/mjnav_planners/include/mjnav_planners/detail/grid_search_utils.hpp)，保持占据判断、圆形膨胀和邻域规则一致。JPS 在 `setMapImpl` 预分配节点池与索引堆，通过 `search_id_` 懒重置支持重复搜索；调用方也预留输出路径容量时，规划热路径无需堆分配。算法输入与输出坐标均属于地图消息的 frame，TF2 转换在 ROS 包装层完成，旋转栅格原点由 `GridMapView` 处理。

### 2.3 注册进 `mjnav_planners` 库与 `global_planner_node`

1. 若你按 `.hpp` + `.cpp` 拆分实现，先把新 `.cpp` 加入 [src/mjnav_planners/CMakeLists.txt](../src/mjnav_planners/CMakeLists.txt) 的 `add_library(${PROJECT_NAME} ...)`。
2. 在 [global_planner_node.hpp](../src/mjnav_planners/include/mjnav_planners/global_planner_node.hpp) 引入头文件并添加：
   - 编译期断言：`static_assert(!std::is_polymorphic_v<MyPlanner>);`
   - 变体类型：`using PlannerVariant = std::variant<AStarPlanner, JpsPlanner, MyPlanner>;`
3. 在 [global_planner_node.cpp](../src/mjnav_planners/src/global_planner_node.cpp) 的 `makePlanner(...)` 中添加 `if (planner_type == "my") return MyPlanner(inflation_radius);`。
4. 启动测试时直接传参，无需改 launch 文件：
   ```bash
   ros2 launch mjnav_sim mjnav_sim.launch.py planner_type:=my inflation_radius:=0.22
   ```

### 2.4 脱离 ROS 的离线基准测试（推荐做 JPS vs A* 对比）

现有回归用例在 [test_planners.cpp](../src/mjnav_planners/test/test_planners.cpp)，包括小图穷举、随机地图与 Dijkstra 最短路径对照、重复搜索和斜向禁切角等；[test_ros_conversions.cpp](../src/mjnav_planners/test/test_ros_conversions.cpp) 验证不同 frame、时间戳和旋转栅格的处理。运行：

```bash
colcon test --packages-select mjnav_planners
colcon test-result --verbose
```

基准对比应使用相同膨胀半径、栅格和起终点；`expanded_nodes` 对 JPS 表示从 Open 堆弹出的跳点数量，不包含射线探测经过的所有栅格。

在 `src/mjnav_planners/CMakeLists.txt` 增加一个纯 C++ 测试目标（直接链接 `${PROJECT_NAME}` 与 `mjnav_core`，不依赖 `rclcpp`），直接读入 `BARN_dataset/grid_files/grid_*.npy` 做百倍速循环压测与 `perf` 火焰图分析：

```cmake
add_executable(bench_planners test/bench_planners.cpp)
target_include_directories(bench_planners PRIVATE include)
target_link_libraries(bench_planners ${PROJECT_NAME})
```

---

## 3. 实战二：构建 Local Optimizer + Controller + Safety Shield 闭环 (`pnc_node`)

`mjnav_sim` 目前已经把全局规划（`/global_path`）与底层物理仿真（`/cmd_vel` ↔ `/odom`）打通；中间的 **局部优化 (`BaseLocalOptimizer`) + 轨迹跟踪 (`BaseController`) + 安全盾 (`BaseSafetyShield`)** 建议合在一个单进程 `pnc_node` 里，数据链路如下：

```mermaid
flowchart LR
    Map["/map (TransientLocal)"] --> PNC["pnc_node"]
    Global["/global_path 或 /barn_reference_path"] --> PNC
    Odom["/odom + /sim/collision"] --> PNC
    PNC -->|"零拷贝 Trajectory"| Ctrl["BaseController + BaseSafetyShield"]
    PNC -->|"/local_path (品红可视化)"| Sim["mujoco_sim_node & RViz2"]
    Ctrl -->|"/cmd_vel (20~50Hz)"| Sim
```

### 3.1 为什么强烈建议把 Local + Control + Shield 放在同一个节点？

[Trajectory](../src/mjnav_core/include/mjnav_core/pnc_types.hpp#L28-L55) 带有时间 `t`、弧长 `s`、曲率 `kappa`、线/角速度 `v, omega`、加速度 `ax, ay`、加加速度 `jx, jy` 和倒车标志 `direction`。标准 `nav_msgs/msg/Path` 只存位姿没有速度/曲率/时间戳；把三者放在同一节点内，控制器可直接零拷贝读取完整 `Trajectory`，同时节点只向外发 `/local_path` 供 MuJoCo 和 RViz2 渲染。

### 3.2 跟踪控制器 CRTP 示例（Pure Pursuit）

新建 `src/mjnav_planners/include/mjnav_planners/pure_pursuit_controller.hpp`：

```cpp
#pragma once

#include <algorithm>
#include <cmath>
#include <string>

#include "mjnav_core/base_controller.hpp"

namespace mjnav_planners {

class PurePursuitController final : public mjnav_core::BaseController<PurePursuitController> {
 public:
  PurePursuitController(double lookahead_m = 0.45, double nominal_v = 0.55, double max_omega = 1.5)
      : lookahead_m_(lookahead_m), nominal_v_(nominal_v), max_omega_(max_omega) {}

  std::string nameImpl() const { return "PurePursuit_2D"; }

  void setReferenceTrajectoryImpl(const mjnav_core::Trajectory& traj) { traj_ = traj; }

  bool computeControlImpl(const mjnav_core::Pose2D& pose,
                          const mjnav_core::Twist2D& /*twist*/,
                          double /*current_time_sec*/,
                          mjnav_core::ControlCmd& out_cmd,
                          mjnav_core::PlanMetrics* /*metrics*/ = nullptr) {
    out_cmd = {};
    if (traj_.empty()) return false;

    const auto& goal = traj_.points.back();
    const double dist_goal = std::hypot(goal.x - pose.x, goal.y - pose.y);
    if (dist_goal < 0.15) {
      out_cmd.v = 0.0;
      out_cmd.omega = 0.0;
      return true;
    }

    // 1. 寻找距离当前位置最近的参考点，再沿路径向前找 lookahead 目标点
    size_t nearest = 0;
    double best_d = 1e9;
    for (size_t i = 0; i < traj_.points.size(); ++i) {
      const double d = std::hypot(traj_.points[i].x - pose.x, traj_.points[i].y - pose.y);
      if (d < best_d) {
        best_d = d;
        nearest = i;
      }
    }

    size_t target_idx = nearest;
    while (target_idx + 1 < traj_.points.size()) {
      const double d =
          std::hypot(traj_.points[target_idx].x - pose.x, traj_.points[target_idx].y - pose.y);
      if (d >= lookahead_m_) break;
      ++target_idx;
    }

    const auto& tp = traj_.points[target_idx];
    const double dx = tp.x - pose.x;
    const double dy = tp.y - pose.y;
    const double alpha = std::atan2(dy, dx) - pose.theta;
    const double err_yaw = std::atan2(std::sin(alpha), std::cos(alpha));
    const double ld = std::max(0.15, std::hypot(dx, dy));

    // 原地转向阈值：航向偏差过大时先低速/原地对准
    if (std::abs(err_yaw) > 0.85) {
      out_cmd.v = 0.0;
      out_cmd.omega = std::clamp(2.0 * err_yaw, -max_omega_, max_omega_);
      return true;
    }

    const double v_cmd = (tp.v > 0.05) ? tp.v : nominal_v_;
    const double kappa = 2.0 * std::sin(err_yaw) / ld;
    out_cmd.v = v_cmd * std::min(1.0, dist_goal / 0.45);
    out_cmd.omega = std::clamp(out_cmd.v * kappa, -max_omega_, max_omega_);
    return true;
  }

 private:
  double lookahead_m_{0.45};
  double nominal_v_{0.55};
  double max_omega_{1.5};
  mjnav_core::Trajectory traj_;
};

}  // namespace mjnav_planners
```

### 3.3 控制节点 `pnc_node.cpp` 核心接线要点

编写 `src/mjnav_planners/src/pnc_node.cpp` 时务必注意以下 4 点，否则极易踩坑：

1. **订阅 Latched 话题的 QoS**：`/map`、`/barn_reference_path`、`/drawn_path` 都是 `Transient Local + Reliable`。订阅端必须写成：
   ```cpp
   auto latched_qos = rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable();
   ```
   而 `/global_path` 是 `Volatile`（默认 QoS `10`）。
2. **使用仿真时间**：传给 `computeControl(..., this->now().seconds(), ...)`，并在 launch 中把 `use_sim_time` 设为与全局一致（默认为 `true`）。
3. **80ms 执行器延迟补偿**：[mujoco_sim_node.cpp](../src/mjnav_sim/src/mujoco_sim_node.cpp#L139) 默认有 `actuator_delay_s = 0.08`。做 MPC/LQR 时应先用当前状态 `(x, y, theta)` 与当前速度 `(v, omega)` 前向积分 80ms 再求最优控制；前期调 Pure Pursuit 可先在 launch 里临时把延迟调低排查问题。
4. **碰撞停机保护**：订阅 `/sim/collision`（`std_msgs/msg/Bool`），若发现 `true` 可立即输出零速度或触发重规划。

### 3.4 修改构建配置

- [src/mjnav_planners/package.xml](../src/mjnav_planners/package.xml) 增加 `<depend>std_msgs</depend>`。
- [src/mjnav_planners/CMakeLists.txt](../src/mjnav_planners/CMakeLists.txt) 增加：
  ```cmake
  find_package(std_msgs REQUIRED)
  add_executable(pnc_node src/pnc_node.cpp)
  target_include_directories(pnc_node PRIVATE include)
  ament_target_dependencies(pnc_node rclcpp geometry_msgs nav_msgs std_msgs mjnav_core)
  install(TARGETS global_planner_node pnc_node DESTINATION lib/${PROJECT_NAME})
  ```
- [mjnav_sim.launch.py](../src/mjnav_sim/launch/mjnav_sim.launch.py) 的 `nodes` 列表加入 `pnc_node`（传入 `{"use_sim_time": use_sim_time}`）。

---

## 4. 实战三：接入新机器人 MJCF 模型与自定义运动学

### 4.1 编写可被 `SceneComposer` 无缝挂载的机器人 XML

要让自己的机器人资产（例如全向轮、麦克纳姆轮或四轮转向车）能被 [SceneComposer::compose](../src/mjnav_sim/src/scene_composer.cpp#L78) 自动挂载到任意 BARN 世界中，XML 请遵守以下 5 条规范：

1. **只保留一个主根 `<body>`**：`SceneComposer` 会取机器人 `<worldbody>` 下的**第一个直接子 `<body>`** 并跳过其他元素（如地板和灯光）。因此所有车轮、传感器、连杆必须嵌套在这个唯一的根 `<body>` 下面。
2. **根 `<body>` 带 `<freejoint name="root"/>`**：用于发布 `/odom` 和 `/tf`（如 [ddr_robot.xml](../src/mjnav_sim/assets/ddr_robot.xml#L15-L16) 与 [ackermann_robot.xml](../src/mjnav_sim/assets/ackermann_robot.xml#L58-L59)）。
3. **显式声明角度制与隐式积分**：在模型顶部写 `<compiler angle="radian" .../>` 和 `<option timestep="0.001" integrator="implicitfast"/>`，`SceneComposer` 会自动把你的积分器与步长同步给世界。
4. **用 `contype` / `conaffinity` 避免自碰撞**：参考 [ackermann_robot.xml](../src/mjnav_sim/assets/ackermann_robot.xml#L27-L35)，把车体和轮胎设成 `contype="2" conaffinity="1"`，环境默认是 `contype="1" conaffinity="1"`，这样车体只与地面/障碍碰撞，轮胎不会与车架互相顶死。
5. **命名约定**：不需要手动加 `"robot/"` 前缀——`mjs_attach(..., "robot/", "")` 会自动为你的 body、joint、geom、actuator、material、tendon、equality 加上 `"robot/"` 前缀隔离命名空间。

### 4.2 扩展新的运动学控制律（例如全向底盘 `Omni`）

需要改动 3 处：
1. [scene_composer.hpp](../src/mjnav_sim/include/mjnav_sim/scene_composer.hpp#L10-L43)：在 `enum class RobotType` 增加枚举值（如 `Omni`），并在 `ComposedScene` 增加对应执行器 ID 字段（如 `vx_act_id`、`vy_act_id`、`yaw_act_id`）。
2. [scene_composer.cpp](../src/mjnav_sim/src/scene_composer.cpp#L57-L76,L192-L218)：在 `parseRobotType`、`robotTypeName` 和执行器自动识别分支里加入检测逻辑（用 `findObjId(m, mjOBJ_ACTUATOR, scene.robot_prefix, ...)`）。
3. [mujoco_sim_node.cpp](../src/mjnav_sim/src/mujoco_sim_node.cpp#L452-L474)：在 `applyControlLocked()` 中补充新枚举对应的控制律映射（若需要 Y 方向速度，将 `/cmd_vel` 的 `msg->linear.y` 一并存入 `DelayedCmd`）。

---

## 5. 实战四：新增 MuJoCo 传感器（如 2D LiDAR）与自定义渲染图层

### 5.1 调用新的 MuJoCo C API（及 `tinyxml2` ODR 注意事项）

目前 `mujoco_sim_node` 和 `barn_map_node` 在 [CMakeLists.txt](../src/mjnav_sim/CMakeLists.txt#L31-L55) 中直接链接 `${MUJOCO_LIBRARY}`（并在其前用 `--no-as-needed` 预链接系统 `tinyxml2::tinyxml2` 解决 FastDDS 冲突）。因此：
- 你可以**直接调用**任何 MuJoCo C API（如 `mj_ray`、`mj_multiRay`、`mj_rne`），无需维护额外的函数转发垫片。
- **唯一禁忌**：不要在连接了 ROS 2 的节点里调用 MuJoCo 的 XML 写出函数（如 `mj_saveLastXML`），因为预链接使 MuJoCo 与系统 `libtinyxml2.so.10` 共用符号，写出接口会因 `v10`/`v11` ABI 差异崩溃（读取 `mj_loadXML` / `mj_parseXML` 完全正常）。如果以后你在 `mjnav_sim` 新建一个连接 MuJoCo 和 ROS 2 的可执行文件，记得同样加上 `target_link_options(<target> PRIVATE ${MJNAV_TINYXML2_PRELINK})`。

### 5.2 添加 2D LiDAR (`/scan`) 建议步骤

1. 在 `mujoco_sim_node.cpp` 持有 `sim_mutex_` 期间，以机器人当前位置 `(rx, ry, rz + 0.15)` 为起点、排除机器人自身根体 `scene_.root_body_id`（或设置只检测 `geom_bodyid == 0` 静态障碍），按角度步长循环调用 `mj_ray` 填充 `sensor_msgs::msg::LaserScan` 并在解锁后发布到 `/scan`（`CMakeLists.txt` 与 `package.xml` 中已包含 `sensor_msgs`）。

### 5.3 在 MuJoCo 3D 窗口与 RViz2 增加自定义可视化图层

例如想把局部优化生成的**安全飞行/行车凸多边形走廊**（[HalfSpace2D](../src/mjnav_core/include/mjnav_core/pnc_types.hpp#L58-L62)）或采样树（RRT*）画出来：

- **MuJoCo 3D 渲染**：在 [mujoco_renderer.hpp](../src/mjnav_sim/include/mjnav_sim/mujoco_renderer.hpp#L19-L30) 的 `RenderPaths` 中加入顶点列表字段，然后在 [MujocoRenderer::appendDecorGeoms](../src/mjnav_sim/src/mujoco_renderer.cpp#L198-L228) 中按 `addPathCapsules(...)` 模式注入 `mjCAT_DECOR` 几何体。**务必保留 `scn_.ngeom < scn_.maxgeom - kReservedGeomMargin` 边界判断**，避免超限越界。
- **RViz2 渲染**：在节点里发布 `visualization_msgs::msg::MarkerArray`（`LINE_LIST` 表示边或凸包边界），首条消息前带一个 `Marker::DELETEALL` 清除上一帧残影。

---

## 6. 实战五：BARN 299 场景 Headless 批量评测脚本思路

利用新增的 `enable_viewer:=false`、`enable_rviz:=false` 和 `/sim/collision` 话题，可以零图形开销在后台跑完 `BARN_dataset/mjcf_worlds/world_1..299.xml`（注意没有 `world_0.xml`）：

1. 循环 `wid` 从 `1` 到 `299`（或按需抽取子集），以子进程启动：
   ```bash
   ros2 launch mjnav_sim mjnav_sim.launch.py \
     barn_world_id:=${wid} robot_model:=ddr planner_type:=astar \
     enable_viewer:=false enable_rviz:=false
   ```
2. 评测脚本等待 `/map` 和 `/odom` 就绪后，往 `/goal_pose` 发终点 `(-2.25, 10.2)`（或读 `BARN_dataset/path_files/path_${wid}.npy` 最后一个点转换后的坐标 `(-4.5 + (r + 0.5) * 0.15, 5.1 + (c + 0.5) * 0.15)` 稍微往 `+Y` 延伸至自由区）。
3. 记录 3 个关键指标直至到达目标、碰撞或超时：
   - **是否成功到达**：`odom` 到目标距离 `< 0.3m`（或进入 `y >= 9.6` 安全终点区）；
   - **是否碰撞**：监听 `/sim/collision` 是否曾出现 `true`；
   - **导航耗时与平滑度**：基于 `/clock` 仿真时间戳（而非墙上时间）计算 $T_{\text{nav}}$，按 BARN 论文公式计算归一化得分 $s_i = \frac{1}{2} \mathbb{I}(\text{succ}) \cdot \frac{\text{OT}_i}{\max(\text{AT}_i, 2\,\text{OT}_i)}$。

---

## 7. 修改或提交代码前的自检清单

- [ ] **`mjnav_core` 洁癖**：确认未引入任何 `rclcpp` / ROS 消息头文件，所有新基类均为 CRTP 且无 `virtual`。
- [ ] **无虚表校验**：所有新增规划器/控制器均通过 `static_assert(!std::is_polymorphic_v<T>)`。
- [ ] **符号顺序校验**：修改 `mjnav_sim` 的链接项后，运行 `readelf -d install/mjnav_sim/lib/mjnav_sim/mujoco_sim_node | grep NEEDED` 确认 `libtinyxml2.so.10` 排在 `libmujoco.so` 之前。
- [ ] **零警告编译**：`colcon build --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo` 无报错无新增警告。
- [ ] **单元测试与实机验证**：运行 `./build/mjnav_sim/test_scene_composer /home/kuang/project/mjNav` 全绿，并用 `ros2 launch mjnav_sim mjnav_sim.launch.py` 验证 RViz2 与 MuJoCo 3D 视图均正常联动。
- [ ] **只读资产未被污染**：确认 `BARN_dataset/` 下没有任何新增或修改文件。
