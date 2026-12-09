# mjNav (ROS 2 + MuJoCo + RViz2)

Clean ROS 2 `colcon` workspace using **MuJoCo** as a lightweight drop-in replacement for Gazebo, paired with **MuJoCo 3D rendering**, **RViz2** visualization, and **ICRA BARN** `mjcf_worlds`.

> 📖 Detailed architecture & source-reading guide: [doc/REPO_GUIDE.md](doc/REPO_GUIDE.md) | 🛠️ Secondary development manual: [doc/DEVELOPMENT_GUIDE.md](doc/DEVELOPMENT_GUIDE.md)

## Workspace Layout

```text
mjNav/
├── BARN_dataset/     # ICRA BARN worlds (mjcf_worlds/world_1..299.xml, grid_files/, path_files/)
└── src/
    ├── mjnav_core/       # CRTP static interfaces (Global / Local / Control / Safety) & zero-copy types
    ├── mjnav_sim/        # Dynamic mjSpec scene composer, MuJoCo 3D viewer + path drawing, RViz2 bridge & map server
    └── mjnav_planners/   # Hands-on algorithm sandbox (Day 01 JPS starts as // TODO skeleton)
```

## Build & Run

1. Export your MuJoCo C/C++ SDK path if not installed system-wide in `/usr/local`:
```bash
export MUJOCO_ROOT=$HOME/opt/mujoco
export LD_LIBRARY_PATH=$MUJOCO_ROOT/lib:$LD_LIBRARY_PATH
```

2. Build the ROS 2 workspace (ensure ROS 2 Jazzy is sourced without an active Conda Python conflict):
```bash
cd mjNav
colcon build --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo -DCMAKE_CXX_FLAGS="-fno-omit-frame-pointer"
source install/setup.bash
```

3. Launch a BARN `mjcf_worlds` scene with an asset robot (`ddr` or `ackermann`) + MuJoCo 3D viewer + RViz2:
```bash
# Default: BARN world_1.xml + assets/ddr_robot.xml
ros2 launch mjnav_sim mjnav_sim.launch.py

# Choose another BARN world (1..299) and/or Ackermann vehicle:
ros2 launch mjnav_sim mjnav_sim.launch.py barn_world_id:=50 robot_model:=ackermann

# Or load custom MJCF world + robot XML directly:
ros2 launch mjnav_sim mjnav_sim.launch.py \
  world_xml:=$(pwd)/BARN_dataset/mjcf_worlds/world_12.xml \
  robot_xml:=$(pwd)/src/mjnav_sim/assets/ackermann_robot.xml
```

4. Test `/cmd_vel` driving in both MuJoCo 3D viewer and RViz2:
```bash
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.5}, angular: {z: 0.25}}"
```

## MuJoCo 3D Viewer & Path Drawing Controls

- **Mouse Drag**: Left = orbit, Right = pan, Middle / Scroll = zoom
- **`Shift + Left-Click`**: Draw/append custom 3D path waypoints (syncs to `/drawn_path` & `/path_markers`)
- **`Ctrl + Left-Click`**: Set navigation goal (publishes `/goal_pose` to RViz2 & planner)
- **`F`**: Toggle camera follow-robot mode
- **`T`**: Toggle top-down vs angled perspective view
- **`V`**: Toggle 3D path overlays
- **`Space`**: Pause / resume physics
- **`R`**: Reset robot to spawn & clear driven trajectory
- **`C` / `X`**: Clear driven trajectory / clear custom drawn path

## ROS 2 / RViz2 Topics

| Topic | Type | Description |
| :--- | :--- | :--- |
| `/clock` | `rosgraph_msgs/msg/Clock` | Monotonic simulation clock |
| `/odom` | `nav_msgs/msg/Odometry` | Robot pose & body-frame twist (`odom -> base_link`) |
| `/tf` | `tf2_msgs/msg/TFMessage` | Dynamic `odom -> base_link` transform (`map -> odom` static) |
| `/joint_states` | `sensor_msgs/msg/JointState` | Wheel / steering joint angles and velocities |
| `/map` | `nav_msgs/msg/OccupancyGrid` | Latched 2D map rasterized from `mjcf_worlds` + `grid_*.npy` |
| `/world_markers` | `visualization_msgs/msg/MarkerArray` | Latched 3D obstacle geometry markers in `map` |
| `/robot_markers` | `visualization_msgs/msg/MarkerArray` | Live 3D chassis, wheel, and steering link markers in `odom` |
| `/robot_marker` | `visualization_msgs/msg/Marker` | Simplified chassis bounding marker in `base_link` |
| `/robot_trajectory` | `nav_msgs/msg/Path` | Actual driven robot trajectory (green) |
| `/barn_reference_path` | `nav_msgs/msg/Path` | Ground-truth BARN reference path from `path_*.npy` (sky-blue) |
| `/global_path` | `nav_msgs/msg/Path` | Planner global path (orange, subscribed & rendered in MuJoCo) |
| `/local_path` | `nav_msgs/msg/Path` | Local planner trajectory (magenta, subscribed & rendered in MuJoCo) |
| `/drawn_path` | `nav_msgs/msg/Path` | User-drawn waypoints via `Shift+Click` or RViz2 `/clicked_point` (yellow) |
| `/path_markers` | `visualization_msgs/msg/MarkerArray` | Waypoint spheres, line strip, and `/goal_pose` arrow |
| `/sim/collision` | `std_msgs/msg/Bool` | Real-time robot-vs-obstacle contact flag |

## Day 01 Task
Open `src/mjnav_planners/include/mjnav_planners/jps_planner.hpp` and complete the `// TODO(Day 01)` sections, then click **2D Goal Pose** in RViz2 (or **`Ctrl + Left-Click`** in MuJoCo) to visualize `/global_path`.
