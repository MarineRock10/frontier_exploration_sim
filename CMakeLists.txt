cmake_minimum_required(VERSION 3.8)
project(frontier_exploration_sim)

# Default to C99
if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()

# Default to C++17 (updated from C++14 for better ROS2 support)
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

# Add executable for scan_to_pointcloud node
add_executable(scan_to_pointcloud src/scan_to_pointcloud.cpp)
ament_target_dependencies(scan_to_pointcloud
  rclcpp
  sensor_msgs
  nav_msgs
  tf2_geometry_msgs
)

# Install the executable
install(TARGETS scan_to_pointcloud
  DESTINATION lib/${PROJECT_NAME}
)

# Include models, maps and worlds folder in install directory
install(DIRECTORY worlds launch
  DESTINATION share/${PROJECT_NAME}/
)

ament_package()