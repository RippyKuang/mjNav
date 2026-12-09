cmake_minimum_required(VERSION 3.16)
project(mjnav_planners LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(mjnav_core REQUIRED)

add_executable(global_planner_node src/global_planner_node.cpp)
target_include_directories(global_planner_node PRIVATE include)
ament_target_dependencies(global_planner_node rclcpp geometry_msgs nav_msgs mjnav_core)

install(TARGETS global_planner_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)

ament_package()
