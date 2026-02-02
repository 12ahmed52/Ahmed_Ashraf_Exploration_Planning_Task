cmake_minimum_required(VERSION 3.8)
project(navigation_exploration)

# Compiler options
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(NAVIGATION_INTERFACES_PATH "../../../../install/navigation_libs/navigation_interfaces")
set(NAVIGATION_EXPLORATION_PATH "../../../../install/navigation_libs/navigation_exploration")
# -----------------------------
# Find dependencies
# -----------------------------
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

find_package(OpenCV REQUIRED)

# -----------------------------
# Include directories
# -----------------------------
include_directories(
  include
  ${NAVIGATION_EXPLORATION_PATH}/include/navigation_exploration
  ${NAVIGATION_INTERFACES_PATH}/include/navigation_interfaces
  ${OpenCV_INCLUDE_DIRS}
)

find_library(NAVIGATION_EXPLORATION_LIB
  NAMES navigation_exploration
  PATHS ${NAVIGATION_EXPLORATION_PATH}/libs
)

find_library(NAVIGATION_INTERFACES_LIB
  NAMES navigation_interfaces
  PATHS ${NAVIGATION_INTERFACES_PATH}/libs
)



# -----------------------------
# Create executable
# -----------------------------
add_executable(navigation_exploration_node
  src/navigation_exploration_node.cpp
  src/main.cpp
)

# -----------------------------
# Link dependencies
# -----------------------------
ament_target_dependencies(navigation_exploration_node
  rclcpp
  nav_msgs
  geometry_msgs
)

target_link_libraries(navigation_exploration_node
${NAVIGATION_EXPLORATION_LIB}
${NAVIGATION_INTERFACES_LIB}
${OpenCV_LIBS})


# -----------------------------
# Install targets
# -----------------------------
install(TARGETS navigation_exploration_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include/
)

# -----------------------------
# Testing (optional)
# -----------------------------
if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

# -----------------------------
# Package export
# -----------------------------
ament_package()
