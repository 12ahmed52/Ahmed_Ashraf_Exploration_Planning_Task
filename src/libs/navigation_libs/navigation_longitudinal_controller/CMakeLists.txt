message("############# Navigation Longitudinal Controller Library CMake ##################")

# -----------------------
# Build navigation_longitudinal_controller library
# -----------------------
add_library(navigation_longitudinal_controller SHARED
    src/pid.cpp
)

# -----------------------
# Include directories
# -----------------------
target_include_directories(navigation_longitudinal_controller PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)

# -----------------------
# Link dependencies
# -----------------------
target_link_libraries(navigation_longitudinal_controller PUBLIC
    navigation_interfaces
)

# -----------------------
# Install rules
# -----------------------
install(
    TARGETS navigation_longitudinal_controller
    LIBRARY DESTINATION ${CMAKE_INSTALL_PREFIX}/navigation_libs/navigation_longitudinal_controller/libs
)

install(
    DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/include/
    DESTINATION ${CMAKE_INSTALL_PREFIX}/navigation_libs/navigation_longitudinal_controller/include/navigation_longitudinal_controller
)
