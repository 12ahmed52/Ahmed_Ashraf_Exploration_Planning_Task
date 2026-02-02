message("############# Navigation Lateral Controller Library CMake ##################")

# -----------------------
# Build navigation_lateral_controller library
# -----------------------
add_library(navigation_lateral_controller SHARED
    src/pure_pursuit.cpp
    src/adaptive_pure_pursuit.cpp
)

# -----------------------
# Include directories
# -----------------------
target_include_directories(navigation_lateral_controller PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)

# -----------------------
# Link dependencies
# -----------------------
target_link_libraries(navigation_lateral_controller PUBLIC
    navigation_interfaces
)

# -----------------------
# Install rules
# -----------------------
install(
    TARGETS navigation_lateral_controller
    LIBRARY DESTINATION ${CMAKE_INSTALL_PREFIX}/navigation_libs/navigation_lateral_controller/libs
)

install(
    DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/include/
    DESTINATION ${CMAKE_INSTALL_PREFIX}/navigation_libs/navigation_lateral_controller/include/navigation_lateral_controller
)
