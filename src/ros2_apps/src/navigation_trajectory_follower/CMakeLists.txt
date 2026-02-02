cmake_minimum_required(VERSION 3.8)
project(navigation_trajectory_follower)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(ackermann_msgs REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

set(NAVIGATION_INTERFACES_PATH "../../../../install/navigation_libs/navigation_interfaces")
set(NAVIGATION_LATERAL_CONTROLLER_PATH "../../../../install/navigation_libs/navigation_lateral_controller")
include_directories(
  include
  ${NAVIGATION_INTERFACES_PATH}/include/navigation_interfaces
  ${NAVIGATION_LATERAL_CONTROLLER_PATH}/include/navigation_lateral_controller
  )

find_library(NAVIGATION_INTERFACES_LIB
  NAMES navigation_interfaces
  PATHS ${NAVIGATION_INTERFACES_PATH}/libs
)

find_library(NAVIGATION_LATERAL_CONTROLLER_LIB
  NAMES navigation_lateral_controller
  PATHS ${NAVIGATION_LATERAL_CONTROLLER_PATH}/libs
)


add_executable(navigation_trajectory_follower_node
  src/navigation_trajectory_follower_node.cpp
  src/main.cpp
)

target_link_libraries(navigation_trajectory_follower_node
  ${NAVIGATION_INTERFACES_LIB}
  ${NAVIGATION_LATERAL_CONTROLLER_LIB}

)

ament_target_dependencies(navigation_trajectory_follower_node
  rclcpp
  nav_msgs
  geometry_msgs
  sensor_msgs
  tf2
  tf2_geometry_msgs
  ackermann_msgs
)

# Install the executable and include directories
install(TARGETS navigation_trajectory_follower_node
  DESTINATION lib/${PROJECT_NAME}
)

# Install the headers if necessary
install(DIRECTORY include/
  DESTINATION include
)

ament_package()

