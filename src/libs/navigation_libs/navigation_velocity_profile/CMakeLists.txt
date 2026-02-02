message("############# Navigation Velocity Profile Library CMake ##################")

# -----------------------
# Build navigation_velocity_profile library
# -----------------------
add_library(navigation_velocity_profile SHARED
    src/s_curve_velocity_profile.cpp
)

# -----------------------
# Include directories
# -----------------------
target_include_directories(navigation_velocity_profile PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)

# -----------------------
# Link dependencies
# -----------------------
target_link_libraries(navigation_velocity_profile PUBLIC
    navigation_interfaces
)

# -----------------------
# Install rules
# -----------------------
install(
    TARGETS navigation_velocity_profile
    LIBRARY DESTINATION ${CMAKE_INSTALL_PREFIX}/navigation_libs/navigation_velocity_profile/libs
)

install(
    DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/include/
    DESTINATION ${CMAKE_INSTALL_PREFIX}/navigation_libs/navigation_velocity_profile/include/navigation_velocity_profile
)
