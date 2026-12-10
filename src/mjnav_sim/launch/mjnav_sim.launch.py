import os
import re
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _as_bool(val: str) -> bool:
    return val.strip().lower() in ("1", "true", "yes", "on")


def _find_barn_dataset_dir(explicit_dir: str, pkg_share: Path) -> Path | None:
    candidates = []
    if explicit_dir:
        candidates.append(Path(explicit_dir))
    env_dir = os.environ.get("MJNAV_BARN_DIR", "")
    if env_dir:
        candidates.append(Path(env_dir))
    candidates.append(Path.cwd() / "BARN_dataset")

    for parent in [pkg_share, *pkg_share.parents]:
        candidates.append(parent / "BARN_dataset")

    for cand in candidates:
        if (cand / "mjcf_worlds").is_dir():
            return cand.resolve()
    return None


def _world_embeds_robot(world_xml: Path) -> bool:
    try:
        text = world_xml.read_text(encoding="utf-8", errors="ignore")
    except OSError:
        return False
    return ("<freejoint" in text) or ("<include" in text)


def _launch_setup(context, *args, **kwargs):
    pkg_share = Path(get_package_share_directory("mjnav_sim"))
    assets_dir = pkg_share / "assets"
    rviz_cfg = str(pkg_share / "config" / "mjnav.rviz")

    barn_world_id = LaunchConfiguration("barn_world_id").perform(context).strip()
    barn_dataset_arg = LaunchConfiguration("barn_dataset_dir").perform(context).strip()
    world_xml_arg = LaunchConfiguration("world_xml").perform(context).strip()
    robot_model_arg = LaunchConfiguration("robot_model").perform(context).strip()
    robot_xml_arg = LaunchConfiguration("robot_xml").perform(context).strip()
    robot_type_arg = LaunchConfiguration("robot_type").perform(context).strip()
    barn_npy_arg = LaunchConfiguration("barn_npy").perform(context).strip()
    barn_path_npy_arg = LaunchConfiguration("barn_path_npy").perform(context).strip()

    spawn_x_str = LaunchConfiguration("spawn_x").perform(context).strip()
    spawn_y_str = LaunchConfiguration("spawn_y").perform(context).strip()
    spawn_yaw_str = LaunchConfiguration("spawn_yaw").perform(context).strip()

    enable_viewer = _as_bool(LaunchConfiguration("enable_viewer").perform(context))
    enable_rviz = _as_bool(LaunchConfiguration("enable_rviz").perform(context))
    camera_follow = _as_bool(LaunchConfiguration("camera_follow").perform(context))
    use_sim_time = _as_bool(LaunchConfiguration("use_sim_time").perform(context))
    snapshot_path = LaunchConfiguration("snapshot_path").perform(context).strip()
    planner_type = LaunchConfiguration("planner_type").perform(context).strip() or "astar"
    inflation_radius = float(LaunchConfiguration("inflation_radius").perform(context) or "0.20")

    barn_dir = _find_barn_dataset_dir(barn_dataset_arg, pkg_share)

    # Resolve world_xml.
    if world_xml_arg:
        world_xml = Path(world_xml_arg).expanduser().resolve()
    elif barn_dir and barn_world_id:
        candidate = barn_dir / "mjcf_worlds" / f"world_{barn_world_id}.xml"
        if candidate.is_file():
            world_xml = candidate
        else:
            raise FileNotFoundError(
                f"BARN world file not found: {candidate} "
                "(valid BARN mjcf_worlds IDs are typically 1..299)"
            )
    else:
        world_xml = (assets_dir / "world_demo.xml").resolve()

    # Resolve robot_xml.
    if robot_xml_arg:
        robot_xml = str(Path(robot_xml_arg).expanduser().resolve())
    else:
        key = robot_model_arg.lower()
        if key in ("none", "embedded", ""):
            robot_xml = ""
        elif key == "ddr":
            robot_xml = "" if _world_embeds_robot(world_xml) else str((assets_dir / "ddr_robot.xml").resolve())
        elif key == "ackermann":
            robot_xml = "" if _world_embeds_robot(world_xml) else str((assets_dir / "ackermann_robot.xml").resolve())
        else:
            robot_xml = str(Path(robot_model_arg).expanduser().resolve())

    # Auto-infer BARN grid & path .npy files only when world_xml is a BARN world_<id>.xml file.
    inferred_id = ""
    m_id = re.match(r"^world_(\d+)\.xml$", world_xml.name)
    if m_id:
        inferred_id = m_id.group(1)

    barn_npy = barn_npy_arg
    if not barn_npy and barn_dir and inferred_id:
        cand_grid = barn_dir / "grid_files" / f"grid_{inferred_id}.npy"
        if cand_grid.is_file():
            barn_npy = str(cand_grid)

    barn_path_npy = barn_path_npy_arg
    if not barn_path_npy and barn_dir and inferred_id:
        cand_path = barn_dir / "path_files" / f"path_{inferred_id}.npy"
        if cand_path.is_file():
            barn_path_npy = str(cand_path)

    has_explicit_spawn = any(s != "" for s in (spawn_x_str, spawn_y_str, spawn_yaw_str))
    sim_params = {
        "world_xml": str(world_xml),
        "robot_xml": robot_xml,
        "robot_type": robot_type_arg or "auto",
        "auto_spawn": not has_explicit_spawn,
        "spawn_x": float(spawn_x_str) if spawn_x_str else 0.0,
        "spawn_y": float(spawn_y_str) if spawn_y_str else 0.0,
        "spawn_yaw": float(spawn_yaw_str) if spawn_yaw_str else 0.0,
        "enable_viewer": enable_viewer,
        "camera_follow": camera_follow,
        "snapshot_path": snapshot_path,
    }

    nodes = [
        Node(
            package="mjnav_sim",
            executable="mujoco_sim_node",
            name="mujoco_sim_node",
            output="screen",
            parameters=[sim_params],
        ),
        Node(
            package="mjnav_sim",
            executable="barn_map_node",
            name="barn_map_node",
            output="screen",
            parameters=[
                {
                    "world_xml": str(world_xml),
                    "barn_npy": barn_npy,
                    "barn_path_npy": barn_path_npy,
                    "use_sim_time": use_sim_time,
                }
            ],
        ),
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="map_to_odom_tf",
            arguments=[
                "--x", "0",
                "--y", "0",
                "--z", "0",
                "--roll", "0",
                "--pitch", "0",
                "--yaw", "0",
                "--frame-id", "map",
                "--child-frame-id", "odom",
            ],
            parameters=[{"use_sim_time": use_sim_time}],
        ),
        Node(
            package="mjnav_planners",
            executable="global_planner_node",
            name="global_planner_node",
            output="screen",
            parameters=[
                {
                    "planner_type": planner_type,
                    "inflation_radius": inflation_radius,
                    "use_sim_time": use_sim_time,
                }
            ],
        ),
    ]

    if enable_rviz:
        nodes.append(
            Node(
                package="rviz2",
                executable="rviz2",
                name="rviz2",
                arguments=["-d", rviz_cfg],
                parameters=[{"use_sim_time": use_sim_time}],
            )
        )

    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("barn_world_id", default_value="1",
                              description="BARN dataset world ID (1..299)"),
        DeclareLaunchArgument("barn_dataset_dir", default_value="",
                              description="Optional path to BARN_dataset directory"),
        DeclareLaunchArgument("world_xml", default_value="",
                              description="Override MJCF world XML path"),
        DeclareLaunchArgument("robot_model", default_value="ddr",
                              description="Robot preset ('ddr', 'ackermann', 'none') or XML path"),
        DeclareLaunchArgument("robot_xml", default_value="",
                              description="Explicit robot MJCF XML path override"),
        DeclareLaunchArgument("robot_type", default_value="auto",
                              description="Controller kinematics: auto, ddr, or ackermann"),
        DeclareLaunchArgument("barn_npy", default_value="",
                              description="Override BARN grid_i.npy path"),
        DeclareLaunchArgument("barn_path_npy", default_value="",
                              description="Override BARN path_i.npy path"),
        DeclareLaunchArgument("spawn_x", default_value=""),
        DeclareLaunchArgument("spawn_y", default_value=""),
        DeclareLaunchArgument("spawn_yaw", default_value=""),
        DeclareLaunchArgument("enable_viewer", default_value="true"),
        DeclareLaunchArgument("enable_rviz", default_value="true"),
        DeclareLaunchArgument("camera_follow", default_value="false"),
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        DeclareLaunchArgument("snapshot_path", default_value=""),
        DeclareLaunchArgument("planner_type", default_value="astar",
                              description="Global planner type: astar or jps"),
        DeclareLaunchArgument("inflation_radius", default_value="0.20",
                              description="Obstacle inflation radius in meters for A* and JPS"),
        OpaqueFunction(function=_launch_setup),
    ])
