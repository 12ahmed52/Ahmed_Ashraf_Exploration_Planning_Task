cmake_minimum_required(VERSION 3.8)
project(occupancy_grid_generation)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# -----------------------------
# Find dependencies
# -----------------------------
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(grid_map_ros REQUIRED)
find_package(grid_map_msgs REQUIRED)
find_package(grid_map_core REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(PCL REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_sensor_msgs REQUIRED)

# -----------------------------
# Include directories
# -----------------------------
include_directories(
  include
  ${PCL_INCLUDE_DIRS}
)

# -----------------------------
# Executable
# -----------------------------
add_executable(occupancy_grid_generation_node
  src/occupancy_grid_generation_node.cpp
  src/main.cpp
)

ament_target_dependencies(occupancy_grid_generation_node
  rclcpp
  sensor_msgs
  nav_msgs
  grid_map_ros
  grid_map_msgs
  grid_map_core
  pcl_conversions
  tf2
  tf2_ros
  tf2_sensor_msgs
)

target_link_libraries(occupancy_grid_generation_node
  ${PCL_LIBRARIES}
)

# -----------------------------
# Install
# -----------------------------
install(TARGETS
  occupancy_grid_generation_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include/
)

# -----------------------------
# Testing
# -----------------------------
if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
