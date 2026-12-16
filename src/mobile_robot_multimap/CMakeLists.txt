# ==============================================================================
# Milestone 10 (Final) — mobile_robot_multimap CMake Build Configuration
# ------------------------------------------------------------------------------
# Author & Maintainer: Rahul Ramasamy
# GitHub: https://github.com/rahul-r-joshua
# Portfolio: https://rahul-r-joshua.github.io/portfolio/
# LinkedIn: https://www.linkedin.com/in/rahul-ramasamy-in/
# Email: rahul.r.joshua123@gmail.com
#
# Workshop Edition for ROS 2 Mobile Robotics Workshop.
# Builds wormhole_db_lib, multi_map_navigator (Door, Zone, BatteryGuard & Patrol),
# battery_dock_manager, multi_map_client, wormhole_recorder, Python modules & assets.
# ==============================================================================

cmake_minimum_required(VERSION 3.8)
project(mobile_robot_multimap)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(interactive_markers REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc calib3d aruco)
find_package(nav2_msgs REQUIRED)
find_package(mobile_robot_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(SQLite3 REQUIRED)

include_directories(include)

add_library(wormhole_db_lib
  src/wormhole_db.cpp
)
target_link_libraries(wormhole_db_lib
  SQLite::SQLite3
)

add_executable(multi_map_navigator
  src/multi_map_navigator.cpp
  src/door_manager.cpp
  src/zone_manager.cpp
  src/battery_guard.cpp
  src/patrol_manager.cpp
)
ament_target_dependencies(multi_map_navigator
  rclcpp
  rclcpp_action
  std_msgs
  std_srvs
  geometry_msgs
  sensor_msgs
  visualization_msgs
  interactive_markers
  nav2_msgs
  mobile_robot_msgs
  tf2
  tf2_ros
)
target_link_libraries(multi_map_navigator
  wormhole_db_lib
)
target_compile_definitions(multi_map_navigator PRIVATE
  HAS_DOOR_MANAGER=1
  HAS_ZONE_MANAGER=1
  HAS_BATTERY_GUARD=1
  HAS_PATROL_MANAGER=1
)

add_executable(battery_dock_manager
  src/battery_dock_manager.cpp
)
ament_target_dependencies(battery_dock_manager
  rclcpp
  rclcpp_action
  std_msgs
  std_srvs
  geometry_msgs
  nav_msgs
  sensor_msgs
  visualization_msgs
  interactive_markers
  cv_bridge
  mobile_robot_msgs
  tf2
  tf2_ros
)
target_link_libraries(battery_dock_manager
  ${OpenCV_LIBRARIES}
)

add_executable(multi_map_client
  src/multi_map_client.cpp
)
ament_target_dependencies(multi_map_client
  rclcpp
  rclcpp_action
  geometry_msgs
  mobile_robot_msgs
)

add_executable(wormhole_recorder
  src/wormhole_recorder.cpp
)
ament_target_dependencies(wormhole_recorder
  ament_index_cpp
  rclcpp
  geometry_msgs
  mobile_robot_msgs
  tf2
  tf2_ros
)
target_link_libraries(wormhole_recorder
  wormhole_db_lib
  SQLite::SQLite3
)

install(TARGETS
  wormhole_db_lib
  multi_map_navigator
  battery_dock_manager
  multi_map_client
  wormhole_recorder
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

ament_python_install_package(${PROJECT_NAME})

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY database launch config rviz maps worlds models
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/multi_map_navigator.py
  scripts/battery_dock_manager.py
  scripts/send_multimap_goal.py
  scripts/wormhole_recorder.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
