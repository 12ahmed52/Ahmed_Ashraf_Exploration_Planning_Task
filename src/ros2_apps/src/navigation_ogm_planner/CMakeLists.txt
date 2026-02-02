cmake_minimum_required(VERSION 3.8)
project(navigation_ogm_planner)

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
find_package(tf2_geometry_msgs REQUIRED)

set(NAVIGATION_INTERFACES_PATH "../../../../install/navigation_libs/navigation_interfaces")
set(NAVIGATION_OGM_PLANNER_PATH "../../../../install/navigation_libs/navigation_ogm_planners")
set(NAVIGATION_VELOCITY_PROFILE_PATH "../../../../install/navigation_libs/navigation_velocity_profile")
include_directories(
  include
  ${NAVIGATION_INTERFACES_PATH}/include/navigation_interfaces
  ${NAVIGATION_OGM_PLANNER_PATH}/include/navigation_ogm_planners
  ${NAVIGATION_VELOCITY_PROFILE_PATH}/include/navigation_velocity_profile
  )

find_library(NAVIGATION_INTERFACES_LIB
  NAMES navigation_interfaces
  PATHS ${NAVIGATION_INTERFACES_PATH}/libs
)

find_library(NAVIGATION_OGM_PLANNER_LIB
  NAMES navigation_ogm_planners
  PATHS ${NAVIGATION_OGM_PLANNER_PATH}/libs
)

find_library(NAVIGATION_VELOCITY_PROFILE_LIB
  NAMES navigation_velocity_profile
  PATHS ${NAVIGATION_VELOCITY_PROFILE_PATH}/libs
)

add_executable(navigation_ogm_planner_node
  src/navigation_ogm_planner_node.cpp
  src/main.cpp
)

target_link_libraries(navigation_ogm_planner_node
  ${NAVIGATION_INTERFACES_LIB}
  ${NAVIGATION_OGM_PLANNER_LIB}
  ${NAVIGATION_VELOCITY_PROFILE_LIB}

)

ament_target_dependencies(navigation_ogm_planner_node
  rclcpp
  nav_msgs
  geometry_msgs
  sensor_msgs
  tf2
  tf2_geometry_msgs
)

# Install the executable and include directories
install(TARGETS navigation_ogm_planner_node
  DESTINATION lib/${PROJECT_NAME}
)

# Install the headers if necessary
install(DIRECTORY include/
  DESTINATION include
)

ament_package()

