cmake_minimum_required(VERSION 3.16)
project(mjnav_planners LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(mjnav_core REQUIRED)

# Pure-C++ planner library (zero ROS dependency; usable directly in offline benchmarks)
add_library(${PROJECT_NAME}
  src/astar_planner.cpp
  src/jps_planner.cpp
  src/grid_search_utils.cpp
  src/dubins_rs_curve.cpp
  src/rs_heuristic_lut.cpp
  src/kinodynamic_astar_planner.cpp
  src/topo_prm_planner.cpp
)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(${PROJECT_NAME} mjnav_core)

add_executable(global_planner_node
  src/global_planner_node.cpp
  src/ros_conversions.cpp
)
target_include_directories(global_planner_node PRIVATE include)
target_link_libraries(global_planner_node ${PROJECT_NAME})
ament_target_dependencies(global_planner_node
  rclcpp geometry_msgs nav_msgs tf2 tf2_ros tf2_geometry_msgs mjnav_core
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_planners test/test_planners.cpp)
  target_link_libraries(test_planners ${PROJECT_NAME})

  ament_add_gtest(test_ros_conversions test/test_ros_conversions.cpp src/ros_conversions.cpp)
  target_include_directories(test_ros_conversions PRIVATE src)
  target_link_libraries(test_ros_conversions ${PROJECT_NAME})
  ament_target_dependencies(test_ros_conversions
    rclcpp geometry_msgs nav_msgs tf2 tf2_ros tf2_geometry_msgs mjnav_core
  )
endif()

install(TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(TARGETS global_planner_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_include_directories(include)
ament_export_dependencies(mjnav_core)
ament_package()
