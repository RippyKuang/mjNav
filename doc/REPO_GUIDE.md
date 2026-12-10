# mjNav 仓库深度导读（Repo Guide）

> 这份文档面向正在阅读或二次开发 `mjNav` 源码的开发者，重点把**为什么这样设计**、**底层 C++ / MuJoCo / ELF 技巧的原理**，以及**各个包之间如何严丝合缝地对接**拆开讲透。具体的动手扩展模板与踩坑指南请看 [二次开发实战手册 (DEVELOPMENT_GUIDE.md)](DEVELOPMENT_GUIDE.md)。

---

## 1. 仓库全景与建议阅读顺序

`mjNav` 采用经典的三层架构，将**零依赖算法接口**、**Gazebo 替代仿真桥**和**算法实现沙盒**彻底拆开：

```text
mjNav/
├── BARN_dataset/                     # ICRA BARN 300 个场景数据集（只读资产，代码绝不修改它）
│   ├── mjcf_worlds/world_1..299.xml  # 纯环境障碍 MJCF（注意：没有 world_0.xml）
│   ├── grid_files/grid_0..299.npy    # 30x30 栅格真值（0=空闲, 1=障碍）
│   └── path_files/path_0..299.npy    # (N, 2) 参考路径点 (row, col)
├── doc/
│   └── REPO_GUIDE.md                 # 本文档
└── src/
    ├── mjnav_core/                   # 第 1 层：Header-only 纯 C++17 CRTP 接口与零拷贝类型
    ├── mjnav_planners/               # 第 2 层：算法实现（Naive A*, JPS）与规划 ROS 节点
    └── mjnav_sim/                    # 第 3 层：MuJoCo 动态拼装、3D GLFW 渲染、地图服务与 RViz2 桥
```

### 整体数据流与控制流

```mermaid
flowchart LR
    BARN["BARN_dataset (mjcf_worlds / grid / path)"] --> MapNode["barn_map_node"]
    BARN --> Composer["SceneComposer (mjSpec)"]
    Assets["assets (ddr / ackermann XML)"] --> Composer
    Composer --> SimNode["mujoco_sim_node"]
    SimNode -->|"RenderPaths / HudState"| Renderer["MujocoRenderer (GLFW + OpenGL)"]
    Renderer -->|"Shift+Click / Ctrl+Click"| SimNode

    MapNode -->|"/map (TransientLocal)"| PlannerNode["global_planner_node (CRTP + variant)"]
    MapNode -->|"/barn_reference_path"| SimNode
    SimNode -->|"/odom, /clock, /tf, /joint_states"| PlannerNode
    SimNode -->|"/world_markers, /robot_markers, /path_markers"| RViz["RViz2"]
    SimNode -->|"/drawn_path, /robot_trajectory"| RViz
    SimNode -->|"/goal_pose"| PlannerNode
    PlannerNode -->|"/global_path"| SimNode
    PlannerNode -->|"/global_path"| RViz
    RViz -->|"/clicked_point, /goal_pose"| SimNode
```

### 推荐阅读顺序（从易到深）

1. **接口与数据结构**：[pnc_types.hpp](../src/mjnav_core/include/mjnav_core/pnc_types.hpp) → 4 个 CRTP 基类（`base_*.hpp`）
2. **算法与派发**：[astar_planner.hpp](../src/mjnav_planners/include/mjnav_planners/astar_planner.hpp) → [jps_planner.hpp](../src/mjnav_planners/include/mjnav_planners/jps_planner.hpp) → [global_planner_node.cpp](../src/mjnav_planners/src/global_planner_node.cpp)
3. **场景组合与地图对齐**：[scene_composer.cpp](../src/mjnav_sim/src/scene_composer.cpp) → [barn_map_node.cpp](../src/mjnav_sim/src/barn_map_node.cpp)
4. **3D 渲染与 ROS 仿真主循环**：[mujoco_renderer.cpp](../src/mjnav_sim/src/mujoco_renderer.cpp) → [mujoco_sim_node.cpp](../src/mjnav_sim/src/mujoco_sim_node.cpp)
5. **构建与依赖兼容**：[CMakeLists.txt](../src/mjnav_sim/CMakeLists.txt) → [package.xml](../src/mjnav_sim/package.xml)

---

## 2. 六大“硬核设计”逐行解密

仓库里真正“看起来像炫技、其实每个都是被工程问题逼出来的”地方，一共以下 6 处。

---

### 解密 1：[CMakeLists.txt](../src/mjnav_sim/CMakeLists.txt#L31-L55) —— 为什么用 `--no-as-needed` 提前链接 `tinyxml2`？

如果你读 [CMakeLists.txt](../src/mjnav_sim/CMakeLists.txt#L18-L55)，会看到 `mujoco_sim_node` 和 `barn_map_node` 上多了一条看似奇怪的链接选项：

```cmake
set(MJNAV_TINYXML2_PRELINK
  "-Wl,--no-as-needed,$<TARGET_FILE:tinyxml2::tinyxml2>,--as-needed"
)
```

#### 背后踩过的真坑：ELF 全局符号表下的 `tinyxml2` v10 vs v11 ABI 碰撞

1. 本机系统安装的 `/usr/local/lib/libmujoco.so.3.7.0` 在编译时静态打包了 MuJoCo 自带的 **`tinyxml2 11.0.0`**，并且把 `_ZN8tinyxml2...` 符号**导出了全局动态符号表**。
2. ROS 2 Jazzy 的默认中间件 `rmw_fastrtps_cpp` 会在 `rclcpp::Node` 构造期间通过 `dlopen` 加载 FastDDS，而 FastDDS 依赖 Ubuntu 系统的 **`libtinyxml2.so.10`（10.0.0）**。
3. 两个版本的 `tinyxml2` 对象大小不一致（本机实测：`v10` `sizeof(XMLDocument) = 776`，`v11` `sizeof(XMLDocument) = 880`，因为 `DynArray` 下标分别是 `int` 和 `size_t`）。
4. 若直接只写 `target_link_libraries(... ${MUJOCO_LIBRARY})`，Linux 动态链接器会先把 MuJoCo 的 `tinyxml2 v11` 放进进程全局符号表；随后 FastDDS 拿着 `v10` 的对象大小去调 `v11` 的构造函数，直接在 `rclcpp::Node` 构造时 `SIGSEGV`（退出码 `-11`）。

#### 为什么这一句就能解决（借鉴自 `rxdu/mujoco_sim_ros2`）？

- 通过 `--no-as-needed,$<TARGET_FILE:tinyxml2::tinyxml2>,--as-needed` 强制把系统 `libtinyxml2.so.10` 放进可执行文件 **`DT_NEEDED` 最靠前的位置**（即使节点代码本身不直接调用任何 `tinyxml2` API，也不被链接器 `--as-needed` 优化掉）。
- 运行时 `libtinyxml2.so.10` 抢先占住全局 `tinyxml2` 符号表，FastDDS 和 `mj_loadXML` / `mj_parseXML` 都绑定到同一份系统库，节点无需额外维护垫片即可直接链接 `${MUJOCO_LIBRARY}`。
- **唯一注意事项**：由于 `libmujoco.so.3.7.0` 内部仍有一部分基于 `v11` 布局的代码，禁止在 ROS 节点里调用 MuJoCo 的 **XML 写出 API**（例如 `mj_saveLastXML`，其内部 `mj_XMLPrinter` 继承自 `XMLPrinter`，混用 `v10`/`v11` ABI 会触发 `SIGSEGV`）；日常读取 MJCF（`mj_loadXML`、`mj_parseXML`、`mj_compile`）以及所有仿真/渲染/射线 API 完全不受影响。

---

### 解密 2：`scene_composer.cpp` —— 用 MuJoCo 3.7 `mjSpec` 动态拼装世界与机器人

`BARN_dataset/mjcf_worlds/world_*.xml` 只包含地面 `ground_plane`（材质名 `ground_mat`）、太阳光 `sun` 和一堆静态 `unit_cylinder_*`，**没有任何机器人，也没有 `<compiler angle="radian"/>`**。如果暴力用 `<include>` 拼接 `ddr_robot.xml` 或 `ackermann_robot.xml`，会一次性踩中 4 个雷：

1. **地面重复冲突**：世界和机器人 XML 里各自都有 `<geom name="floor" .../>` / `ground_plane`，物理碰撞翻倍或重名报错。
2. **材质名碰撞**：`world_*.xml` 和 `ackermann_robot.xml` 都定义了 `<material name="ground_mat"/>`，直接合并报 `repeated name 'ground_mat' in material`。
3. **角度制不一致（最隐蔽的坑）**：`ddr_robot.xml` 写了 `<compiler angle="radian"/>`，里面车轮写了 `euler="1.5707963 0 0"`（90°）。如果按 MuJoCo 默认的 `degree` 解析，轮子会变成几乎横躺着贴在地上（仅转 1.57°）。
4. **默认原点撞墙**：BARN 世界的 `(0, 0)` 坐标正好有一根边界柱子（`unit_cylinder_0` 在 `(-0.075, 0.075)`）！如果把车直接放在 `(0, 0)`，一出生就卡在墙里。

#### `SceneComposer::compose` 的解法（[scene_composer.cpp](../src/mjnav_sim/src/scene_composer.cpp#L78-L246)）

```text
world_*.xml ─▶ mj_parseXML ─▶ world_spec ──┐
                                           ├─▶ mjs_attach(attach_frame, robot_body, "robot/", "") ─▶ mj_compile ─▶ mjModel*
robot_*.xml ─▶ mj_parseXML ─▶ robot_spec ──┘
                └─ 只取 worldbody 的第一个子 body（跳过自带 floor/light）
```

关键技巧拆解：
- **自动识别 BARN 世界**（`detectBarnWorld`，[第 29-55 行](../src/mjnav_sim/src/scene_composer.cpp#L29-L55)）：统计世界体下的圆柱体数量 ≥ 50 且坐标落在 `x ∈ [-4.65, 0.15]`、`y ∈ [0.0, 9.8]`，自动标记 `is_barn_world = true`，并将 `auto_spawn` 放到安全起步走廊中心 **`(-2.25, 3.0, yaw = +pi/2)`**，车头正朝向 `+Y` 障碍区。
- **跳过机器人 XML 的地板与灯光**（[第 118-126 行](../src/mjnav_sim/src/scene_composer.cpp#L118-L126)）：只取 `robot_world` 的第一个子 `mjOBJ_BODY`（即 `chassis` 或 `base_link`），连带它的子树、关节、轮子、驱动器、`equality`（阿克曼四连杆）、`tendon`（差速后驱）、`sensor` 一起挂进世界。
- **绕开 `degree`/`radian` 坑**（[第 137-143 行](../src/mjnav_sim/src/scene_composer.cpp#L137-L143)）：挂载框 `attach_frame->quat` 直接用 $\cos(\psi/2), 0, 0, \sin(\psi/2)$ 写死单位四元数，不受外层 `<compiler angle="..."/>` 影响；同时通过 `mjSpec` 附件各自保留其子 Spec 自身的编译器属性（`test_scene_composer` 验证了 `robot/left_wheel_geom` 四元数依然精确为 `0.7071`）。
- **强制 `"robot/"` 前缀隔离**（[第 150 行](../src/mjnav_sim/src/scene_composer.cpp#L150)）：所有附加资产自动变成 `robot/ground_mat`、`robot/chassis`、`robot/steer_center`，彻底杜绝和任何世界 XML 的名字冲突。
- **同步积分器与步长**（[第 145-147 行](../src/mjnav_sim/src/scene_composer.cpp#L145-L147)）：把 `robot_spec->option` 的 `integrator`（`implicitfast`）和 `timestep` 拷给 `world_spec`，防止 `world_*.xml` 默认显式欧拉导致轮速伺服发散。
- **自动识别车型与几何分类**（[第 192-235 行](../src/mjnav_sim/src/scene_composer.cpp#L192-L235)）：不写死任何 geom ID 顺序，编译后遍历所有执行器（有 `left_wheel_vel`/`right_wheel_vel` 判为 DDR，有 `drive_vel`/`steer_pos` 判为 Ackermann），并把所有 geom 按 `geom_type == mjGEOM_PLANE` / `geom_bodyid == 0` / `geom_bodyid > 0` 自动归类为地面、静态障碍、机器人连杆。

---

### 解密 3：`mujoco_renderer.cpp` —— 多线程防死锁、3D 路径注入与屏幕拾取

#### 1) 线程分工（X11/OpenGL 铁律）
Linux 下 X11 + OpenGL/GLFW 上下文**必须**在创建它的主线程中做 `glfwPollEvents()` 和 `mjr_render()`。因此在 [mujoco_sim_node.cpp](../src/mjnav_sim/src/mujoco_sim_node.cpp#L938-L983)：
- **工作线程**：`rclcpp::executors::SingleThreadedExecutor` 跑 ROS 2 回调和 `50 Hz` 物理步进定时器 `onTimer()`；
- **主线程**：跑 GLFW 渲染循环 `renderer.renderOnce(...)`。

#### 2) 极短临界区锁（防卡顿 & 防死锁）
看 [mujoco_renderer.cpp](../src/mjnav_sim/src/mujoco_renderer.cpp#L117-L156)：
- `sim_mutex_` **只包住** `mjv_updateScene` 和 `mjv_select`（微秒级内存拷贝与射线求交）。
- `mjr_render()` 和 `glfwSwapBuffers()`（耗时且可能阻塞垂直同步）**在锁外执行**，不会拖慢 `50 Hz` 物理步进。
- **鼠标 `Shift+左键`/`Ctrl+左键` 延迟拾取**：GLFW 鼠标回调里**不直接调用** `mjv_select`（因为 GLFW 回调时 `sim_mutex_` 未加锁且 `mjvScene` 可能不完整），而是仅记录 `pending_pick_mode_` 和归一化坐标 `pending_pick_relx_`, `pending_pick_rely_ = 1.0 - lasty_ / win_h`（注意 OpenGL 的 Y 轴从下往上，和 GLFW 从上往下相反！[第 329-340 行](../src/mjnav_sim/src/mujoco_renderer.cpp#L329-L340)）。真正求交放在 `renderOnce()` 加锁期间，且在**解锁之后**再触发 `callbacks_.on_add_drawn_point` / `on_set_goal_point`（否则回调里如果再获取 `sim_mutex_` 会直接死锁）。

#### 3) 零静态 XML 侵入的 3D 路径绘制（[mujoco_renderer.cpp](../src/mjnav_sim/src/mujoco_renderer.cpp#L198-L299)）
MuJoCo 允许在 `mjv_updateScene()` 之后、`mjr_render()` 之前，直接往 `scn_.geoms` 数组末尾追加 `category = mjCAT_DECOR` 的纯视觉几何体（不参与任何物理碰撞）：
- `mjv_initGeom` + `mjv_connector(g, mjGEOM_CAPSULE, radius, from, to)` 可以自动算出任意两点之间的胶囊体位置、长度和旋转矩阵。
- **分层高度 + 预算抽稀**：
  - 5 条路径按不同高度叠放，防止 Z-fighting 闪烁：`/barn_reference_path` (`z=0.035`, 天蓝) → `/robot_trajectory` (`z=0.045`, 绿) → `/global_path` (`z=0.060`, 橙) → `/local_path` (`z=0.075`, 品红) → `/drawn_path` (`z=0.085`, 黄)。
  - `addPathCapsules` 会根据 `scn_.maxgeom - 16 - scn_.ngeom` 的剩余几何体预算自动计算步长 `stride`（[第 243-246 行](../src/mjnav_sim/src/mujoco_renderer.cpp#L243-L246)），即使跑了几万步轨迹也绝对不会爆 `mjvScene` 数组上限。
- **离屏截图字节翻转**（`saveSnapshotPPM`，[第 178-196 行](../src/mjnav_sim/src/mujoco_renderer.cpp#L178-L196)）：OpenGL `mjr_readPixels` 读出的像素第 0 行在图像底部，写出 PPM 时必须按 `row = h - 1` 倒序写入。

---

### 解密 4：BARN 数据集坐标系与 `barn_map_node.cpp` 混合光栅化

BARN 数据集里几个文件之间的坐标系极易搞混，源码里的对齐关系是用脚本逐一实测对齐过的：

```text
       x = -4.5                     x = 0.0
         ┌────────────────────────────┐ y = 9.6
         │  30 x 30 障碍物区           │
         │  (对应 grid_i.npy.T)        │
         │  iy = 34..63               │
         ├────────────────────────────┤ y = 5.1
         │  无内部障碍起步走廊         │
         │  (仅左右墙 x=-4.425/-0.075) │  ◀── 机器人默认生在 (-2.25, 3.0), yaw = +pi/2
         │  iy = 1..33                │
         └────────────────────────────┘ y = 0.075 (底墙 iy=0)
```

关键细节都在 [barn_map_node.cpp](../src/mjnav_sim/src/barn_map_node.cpp#L190-L435)：
1. **为什么要“MJCF 几何 + `.npy` 栅格”双源叠加？**
   - `BARN_dataset/mjcf_worlds/world_*.xml` 为了减少 Gazebo/MuJoCo 碰撞体数量，**把成块障碍物内部掏空了**（只保留外壳圆柱）。如果只光栅化 XML，规划器可能会看到障碍物内部是“空心”的；如果只加载 `grid_*.npy`（30×30），又会丢失下方 `y ∈ [0.0, 5.1]` 的起步走廊和左右边界墙。
   - 因此 `rasterizeMjcfWorld`（[第 190-360 行](../src/mjnav_sim/src/barn_map_node.cpp#L190-L360)）先从 XML 完整光栅化整个场景并向外扩 `padding = 1.5m`（确保终点之外 `y = 10.5` 也在 `/map` 边界内），当检测到是 BARN 场景且提供了 `grid_*.npy` 时，再把 `grid[r, c]` 的实心内部精确覆盖填成 `100`。
2. **`grid_i.npy` / `path_i.npy` 与世界坐标的精确换算**（[第 332-333、395-406 行](../src/mjnav_sim/src/barn_map_node.cpp#L395-L406)）：
   - `grid` 的行号 `r ∈ [0, 29]` 对应世界 **X 轴**，列号 `c ∈ [0, 29]` 对应世界 **Y 轴**（刚好与 `world_i.xml` 转置 + 平移 `5.1m`）：
     $$x_w = -4.5 + (r + 0.5) \times 0.15, \quad y_w = 5.1 + (c + 0.5) \times 0.15$$
   - `loadBarnPathNpy` 用零依赖二进制解析器直接读 NumPy `.npy` 头（支持 `|b1`/`|u1`/`|i1`/`<i4`/`<i8`/`<f4`/`<f8`），去重相邻重复索引并转到 `map` 坐标系发布 `/barn_reference_path`。

---

### 解密 5：CRTP 静态多态 + `std::variant`/`std::visit` 无虚表派发

为了让算法层做到**零虚函数表（vtable）、可被编译器内联**，同时又保留 ROS 启动参数动态切算法的灵活性，`mjnav_core` 和 `mjnav_planners` 组合使用了 **CRTP + `std::variant`**。

#### 1) NVI `*Impl` 模式（[base_global_planner.hpp](../src/mjnav_core/include/mjnav_core/base_global_planner.hpp)）

```cpp
template <typename Derived>
class BaseGlobalPlanner {
 public:
  void setMap(const GridMapView& map) { derived().setMapImpl(map); }
 protected:
  BaseGlobalPlanner() = default;
  ~BaseGlobalPlanner() = default;  // 非 virtual 但 protected，防多态 delete 和外部切片
 private:
  Derived& derived() noexcept { return static_cast<Derived&>(*this); }
};
```

为什么接口名是 `setMap()` 而派生类实现叫 `setMapImpl()`？
- 如果基类和派生类都叫 `setMap`，一旦你在派生类里漏写了 `setMap`，调用 `derived().setMap()` 会**无限递归调回基类自己直到栈溢出**；拆成 `setMap` → `setMapImpl` 后，漏写任何方法会**在编译期直接报错**。

#### 2) 零虚表容器与编译期契约校验（[global_planner_node.hpp](../src/mjnav_planners/include/mjnav_planners/global_planner_node.hpp#L20-L39) / [global_planner_node.cpp](../src/mjnav_planners/src/global_planner_node.cpp#L14-L36)）

- 在 `global_planner_node.hpp` 中不用 `std::unique_ptr<Base>`（因为那必须有虚表），而是用栈内连续内存的代数类型：
  ```cpp
  using PlannerVariant = std::variant<AStarPlanner, JpsPlanner>;
  ```
- 用 `static_assert(!std::is_polymorphic_v<...>)`（[global_planner_node.hpp 第 21-24 行](../src/mjnav_planners/include/mjnav_planners/global_planner_node.hpp#L21-L24)）让编译器证明两个规划器类型绝对不含虚表指针。
- `std::visit` 里的泛型 lambda 调用了受 `mjnav_core::BaseGlobalPlanner<Derived>&` 约束的辅助函数模板（`setPlannerMap`、`runPlanner` 等，[global_planner_node.cpp 第 14-34 行](../src/mjnav_planners/src/global_planner_node.cpp#L14-L34)）：即使某个新加进 `PlannerVariant` 的类忘了继承 `BaseGlobalPlanner<T>`，编译会当场拒绝通过。

---

### 解密 6：`mujoco_sim_node.cpp` 的物理控制、单调时钟与 RViz2 对齐

1. **80ms 执行器延迟队列**（`DelayedCmd`，[mujoco_sim_node.cpp](../src/mjnav_sim/src/mujoco_sim_node.cpp#L191,L492-L499)）：收到 `/cmd_vel` 不立刻生效，而是按 `d_->time + actuator_delay_s_` 压入队列，在物理子步中到点弹出，逼真模拟真实底盘通信与电机响应滞后。
2. **DDR 与 Ackermann 的统一速度映射**（`applyControlLocked`，[第 452-474 行](../src/mjnav_sim/src/mujoco_sim_node.cpp#L452-L474)）：
   - DDR：$\omega_L = (v - \frac{W}{2}\omega)/R$，$\omega_R = (v + \frac{W}{2}\omega)/R$。
   - Ackermann 默认 `twist` 模式：由 $\delta = \operatorname{clamp}(\arctan(L\omega / v_{\text{eff}}), \pm 0.55)$ 转换前轮转角（低速 $|v| < 0.05$ 时用带符号下限 `0.15 m/s` 防止除零）；也可切为 `direct_steer` 直接将 `Twist.angular.z` 作为前轮转角。
3. **重置时的单调时钟保护**（`clock_time_offset_`，[第 403、520 行](../src/mjnav_sim/src/mujoco_sim_node.cpp#L403)）：按 `R` 重置仿真时 `mj_resetData` 会把 `d_->time` 清零。如果 ROS `/clock` 倒退，RViz2 和 `tf2` 缓存会直接报错丢帧；因此复位前把旧的 `d_->time` 累加到 `clock_time_offset_`，保证对外 `/clock` 永远单调递增。
4. **RViz2 高保真几何与 QoS 对齐**：
   - `/robot_markers`（[第 564-589 行](../src/mjnav_sim/src/mujoco_sim_node.cpp#L564-L589)）：每帧调用 `mju_mat2Quat` 把 MuJoCo 实时连杆姿态（包含车轮自转、前轮阿克曼转向）转成 RViz `MarkerArray`。
   - `/world_markers`（[第 669-696 行](../src/mjnav_sim/src/mujoco_sim_node.cpp#L669-L696)）：由于 `world_*.xml` 里 `size="0.075 0.5"` 的柱子中心放在 `z=0`（一半陷在地下），[第 81-87 行](../src/mjnav_sim/src/mujoco_sim_node.cpp#L81-L87) 自动裁剪 `z < 0` 部分让柱子齐整地站在 RViz2 网格上。
   - **QoS 匹配**：所有一次/低频发布的状态话题（`/map`、`/world_markers`、`/barn_reference_path`、`/robot_trajectory`、`/drawn_path`、`/path_markers`）均使用 `Transient Local + Reliable`，并在 [mjnav.rviz](../src/mjnav_sim/config/mjnav.rviz) 中逐一配对 `Durability Policy: Transient Local`，避免 RViz2 晚启动收不到地图和历史路径。

---

## 3. 逐文件导读手册

### `mjnav_core`（纯算法契约层）
| 文件 | 职责与要点 |
| :--- | :--- |
| [pnc_types.hpp](../src/mjnav_core/include/mjnav_core/pnc_types.hpp) | 定义 `Pose2D`、`Twist2D`、`ControlCmd`、`TrajectoryPoint`、`Trajectory`、`HalfSpace2D`、`GridMapView`（零拷贝封装 `OccupancyGrid::data`）、`PlanMetrics`、`LocalEnvContext` |
| [base_global_planner.hpp](../src/mjnav_core/include/mjnav_core/base_global_planner.hpp) | CRTP 全局规划基类 `BaseGlobalPlanner<Derived>` |
| [base_local_optimizer.hpp](../src/mjnav_core/include/mjnav_core/base_local_optimizer.hpp) | CRTP 局部轨迹优化基类 `BaseLocalOptimizer<Derived>` |
| [base_controller.hpp](../src/mjnav_core/include/mjnav_core/base_controller.hpp) | CRTP 跟踪控制器基类 `BaseController<Derived>` |
| [base_safety_shield.hpp](../src/mjnav_core/include/mjnav_core/base_safety_shield.hpp) | CRTP 安全盾/CBF 滤波基类 `BaseSafetyShield<Derived>` |

### `mjnav_planners`（规划算法与 ROS 包装层）
| 文件 | 职责与要点 |
| :--- | :--- |
| [astar_planner.hpp](../src/mjnav_planners/include/mjnav_planners/astar_planner.hpp) / [astar_planner.cpp](../src/mjnav_planners/src/astar_planner.cpp) | Naive 2D A*（8 邻域严格不切角、Octile 启发式与相同 `f` 值的 `g` 决胜） |
| [jps_planner.hpp](../src/mjnav_planners/include/mjnav_planners/jps_planner.hpp) / [jps_planner.cpp](../src/mjnav_planners/src/jps_planner.cpp) | 严格不切角的 JPS（自然/强制邻居剪枝、跳点扫描、预分配索引堆、`search_id_` 懒重置与稠密路径回溯） |
| [grid_search_utils.hpp](../src/mjnav_planners/include/mjnav_planners/detail/grid_search_utils.hpp) | A* 与 JPS 共用的圆形障碍膨胀、邻域约束和路径端点处理 |
| [global_planner_node.hpp](../src/mjnav_planners/include/mjnav_planners/global_planner_node.hpp) / [global_planner_node.cpp](../src/mjnav_planners/src/global_planner_node.cpp) | `PlannerVariant` + `std::visit` 包装节点，用 TF2 将带时间戳的 `/odom`、`/goal_pose` 转到 `/map` 的实际 frame，并在该 frame 发布 `/global_path` |
| [ros_conversions.cpp](../src/mjnav_planners/src/ros_conversions.cpp) | ROS 消息转换与校验，支持带平面 yaw 的栅格原点，拒绝无效地图和不可变换的位姿 |

### `mjnav_sim`（仿真、渲染与地图层）
| 文件 | 职责与要点 |
| :--- | :--- |
| [scene_composer.hpp](../src/mjnav_sim/include/mjnav_sim/scene_composer.hpp) / [scene_composer.cpp](../src/mjnav_sim/src/scene_composer.cpp) | 基于 `mjSpec` 组合任意世界 XML 与资产机器人 XML，自动识别 BARN 与车型 |
| [mujoco_renderer.hpp](../src/mjnav_sim/include/mjnav_sim/mujoco_renderer.hpp) / [mujoco_renderer.cpp](../src/mjnav_sim/src/mujoco_renderer.cpp) | GLFW 窗口、相机交互、`Shift+Click` 绘路径、`Ctrl+Click` 设目标、5 层 3D 胶囊路径注入与 HUD |
| [mujoco_sim_node.cpp](../src/mjnav_sim/src/mujoco_sim_node.cpp) | 主仿真节点（`50 Hz` 物理、`/cmd_vel` 延迟队列、`/odom`/`/tf`/`/joint_states`/`/robot_markers`/`/world_markers`/`/drawn_path`/`/path_markers`） |
| [CMakeLists.txt](../src/mjnav_sim/CMakeLists.txt) | 通过 `tinyxml2_vendor` + `--no-as-needed` 提前链接系统 `libtinyxml2.so.10`，避免与 `libmujoco.so` 的 `tinyxml2` 符号冲突 |
| [barn_map_node.cpp](../src/mjnav_sim/src/barn_map_node.cpp) | MJCF 几何光栅化 + BARN `grid_*.npy` 内部补全 + `path_*.npy` 解析发布 |
| [mjnav_sim.launch.py](../src/mjnav_sim/launch/mjnav_sim.launch.py) | 使用 `OpaqueFunction` 自动发现 `BARN_dataset`、防 `world_demo.xml` 重复挂载机器人并透传所有参数 |
| [mjnav.rviz](../src/mjnav_sim/config/mjnav.rviz) | RViz2 预设布局（含 `Orbit` 视角、`PublishPoint` 绘图工具与全套 `Transient Local` 话题订阅） |
| [test_scene_composer.cpp](../src/mjnav_sim/test/test_scene_composer.cpp) | 脱离 ROS 的 C++ 物理/组合单元测试（校验角度单位、无碰撞出生点、DDR 直行与 Ackermann 转向约束） |

---

## 4. 二次开发速查与常见排坑

### 如何在 `mjnav_planners` 新增一个 CRTP 全局规划器？
1. 在 `src/mjnav_planners/include/mjnav_planners/` 新建头文件，继承 `mjnav_core::BaseGlobalPlanner<YourPlanner>`，实现 `nameImpl()`、`setMapImpl(...)`、`planImpl(...)`。
2. 在 [global_planner_node.cpp](../src/mjnav_planners/src/global_planner_node.cpp) 做 3 处改动：
   - 加入 `static_assert(!std::is_polymorphic_v<YourPlanner>)`；
   - 把 `YourPlanner` 加入 `using PlannerVariant = std::variant<..., YourPlanner>;`；
   - 在 `makePlanner(...)` 增加一个分支。

### 如何继续开发局部规划 (`BaseLocalOptimizer`) 与控制 (`BaseController`)？
- 建议在 `mjnav_planners` 新建单一进程 `pnc_node.cpp`，用 `std::variant` 同时持有局部优化器、控制器和安全盾：局部优化产出的高阶 `mjnav_core::Trajectory`（含时间 `t`、曲率 `kappa`、速度 `v`、加加速度）可在节点内部**零拷贝**直接喂给控制器，同时只向外发 `/local_path` 给 MuJoCo/RViz2 显示、发 `/cmd_vel` 驱动仿真器。
- **使用 Ackermann 直接控制前轮转角时**：启动时给 `mujoco_sim_node` 传入 `ackermann_cmd_mode:=direct_steer`，此时 `/cmd_vel` 的 `angular.z` 会直接映射为 `steer_pos`（弧度）。

### 常见环境与运行坑点
1. **Conda Python 与 ROS 2 Jazzy 冲突**：系统 ROS 2 Jazzy 编译/运行使用系统 Python 3.12；如果终端激活了 Conda（如 Python 3.11），`colcon build` 或 `ros2 launch` 可能报错找不到 `ament`/`rclpy`。编译和启动前清理 Conda 环境变量并 `source /opt/ros/jazzy/setup.bash`。
2. **BARN 有效编号范围**：`BARN_dataset/mjcf_worlds/` 下只存在 **`world_1.xml` 到 `world_299.xml`**（没有 `world_0.xml`）。
3. **自己写节点订阅 `/map` 收不到数据**：务必把订阅端 QoS 设为 `rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable()`，否则会在 `barn_map_node` 发布之后才建链从而错过 latched 消息。
