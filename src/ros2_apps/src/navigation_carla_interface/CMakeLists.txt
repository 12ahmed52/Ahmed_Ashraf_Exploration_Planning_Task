cmake_minimum_required(VERSION 3.8)
project(navigation_carla_interface)

# Enable warnings for GCC or Clang
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Find ROS 2 dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(visualization_msgs)
find_package(carla_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(ackermann_msgs REQUIRED)

# Set paths to external libraries
set(NAVIGATION_INTERFACES_PATH "../../../../install/navigation_libs/navigation_interfaces")
set(NAVIGATION_LONGITUDINAL_CONTROLLER_PATH "../../../../install/navigation_libs/navigation_longitudinal_controller")
# Include headers
include_directories(
  include
  ${NAVIGATION_INTERFACES_PATH}/include/navigation_interfaces
  ${NAVIGATION_LONGITUDINAL_CONTROLLER_PATH}/include/navigation_longitudinal_controller
)

# Find the precompiled libraries

find_library(NAVIGATION_INTERFACES_LIB
  NAMES navigation_interfaces
  PATHS ${NAVIGATION_INTERFACES_PATH}/libs
)

find_library(NAVIGATION_LONGITUDINAL_CONTROLLER_LIB
  NAMES navigation_longitudinal_controller
  PATHS ${NAVIGATION_LONGITUDINAL_CONTROLLER_PATH}/libs
)

# Declare the executable
add_executable(navigation_carla_interface
  src/navigation_carla_interface_node.cpp
  src/main.cpp
)

# Declare ROS2 and other dependencies
ament_target_dependencies(navigation_carla_interface
  rclcpp
  nav_msgs
  geometry_msgs
  sensor_msgs
  carla_msgs
  ackermann_msgs
  visualization_msgs
)

# Link external libraries
target_link_libraries(navigation_carla_interface
  ${NAVIGATION_INTERFACES_LIB}
  ${NAVIGATION_LONGITUDINAL_CONTROLLER_LIB}
)

# Install the executable
install(TARGETS navigation_carla_interface
  DESTINATION lib/${PROJECT_NAME}
)

# Install headers (if any)
install(DIRECTORY include/
  DESTINATION include
)

ament_package()
