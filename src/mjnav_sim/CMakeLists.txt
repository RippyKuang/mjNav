cmake_minimum_required(VERSION 3.16)
project(mjnav_sim LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rosgraph_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(OpenGL REQUIRED)
find_package(glfw3 REQUIRED)
find_package(tinyxml2_vendor REQUIRED)
find_package(TinyXML2 REQUIRED)

# Locate MuJoCo C/C++ SDK via MUJOCO_ROOT env var or CMake cache
set(MUJOCO_ROOT "$ENV{MUJOCO_ROOT}" CACHE PATH "Path to MuJoCo release directory")
find_path(MUJOCO_INCLUDE_DIR mujoco/mujoco.h
  HINTS ${MUJOCO_ROOT}/include /usr/local/include
  REQUIRED
)
find_library(MUJOCO_LIBRARY mujoco
  HINTS ${MUJOCO_ROOT}/lib /usr/local/lib
  REQUIRED
)

# Force system tinyxml2 into an early DT_NEEDED entry before libmujoco.so so ROS 2 FastDDS
# binds its XMLDocument objects to system libtinyxml2.so.10 instead of MuJoCo's bundled copy.
# Note: with mixed tinyxml2 v10/v11 ABIs, avoid calling MuJoCo XML writer APIs (mj_saveLastXML).
set(MJNAV_TINYXML2_PRELINK
  "-Wl,--no-as-needed,$<TARGET_FILE:tinyxml2::tinyxml2>,--as-needed"
)

add_executable(mujoco_sim_node
  src/mujoco_sim_node.cpp
  src/scene_composer.cpp
  src/mujoco_renderer.cpp
)
target_include_directories(mujoco_sim_node PRIVATE include ${MUJOCO_INCLUDE_DIR})
target_link_options(mujoco_sim_node PRIVATE ${MJNAV_TINYXML2_PRELINK})
target_link_libraries(mujoco_sim_node ${MUJOCO_LIBRARY} glfw OpenGL::GL)
ament_target_dependencies(mujoco_sim_node
  rclcpp geometry_msgs nav_msgs rosgraph_msgs sensor_msgs std_msgs visualization_msgs tf2_ros
)

add_executable(barn_map_node src/barn_map_node.cpp)
target_include_directories(barn_map_node PRIVATE ${MUJOCO_INCLUDE_DIR})
target_link_options(barn_map_node PRIVATE ${MJNAV_TINYXML2_PRELINK})
target_link_libraries(barn_map_node ${MUJOCO_LIBRARY})
ament_target_dependencies(barn_map_node rclcpp geometry_msgs nav_msgs)

add_executable(test_scene_composer
  test/test_scene_composer.cpp
  src/scene_composer.cpp
)
target_include_directories(test_scene_composer PRIVATE include ${MUJOCO_INCLUDE_DIR})
target_link_libraries(test_scene_composer ${MUJOCO_LIBRARY})

install(TARGETS mujoco_sim_node barn_map_node test_scene_composer
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY assets config launch scripts
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
