cmake_minimum_required(VERSION 3.8)
project(waypoint_detection)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)

add_executable(waypoint_navigator_node src/waypoint_navigator_node.cpp)
ament_target_dependencies(waypoint_navigator_node
  rclcpp
  geometry_msgs
  nav_msgs
  std_msgs
  sensor_msgs
)

# --- Waypoint Monitor ---
add_executable(waypoint_monitor_node src/waypoint_monitor_node.cpp)
ament_target_dependencies(waypoint_monitor_node
  rclcpp
  nav_msgs
  std_msgs
)

add_executable(waypoint_marker_node src/waypoint_marker_node.cpp)
ament_target_dependencies(waypoint_marker_node
  rclcpp 
  visualization_msgs 
  std_msgs 
  geometry_msgs
)

install(
  DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

install(
  DIRECTORY rviz
  DESTINATION share/${PROJECT_NAME}
)

# Install rules
install(TARGETS
  waypoint_navigator_node
  waypoint_monitor_node
  waypoint_marker_node
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
