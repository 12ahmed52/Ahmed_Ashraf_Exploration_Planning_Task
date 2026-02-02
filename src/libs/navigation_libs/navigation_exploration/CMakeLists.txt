message("############# Navigation Exploration Library CMake ##################")

# -----------------------
# Build navigation_exploration library
# -----------------------

add_library(navigation_exploration SHARED
    src/navigation_exploration.cpp
)

# -----------------------
# Include directories
# -----------------------
target_include_directories(navigation_exploration PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)

# -----------------------
# Link dependencies
# -----------------------
target_link_libraries(navigation_exploration PUBLIC
    navigation_interfaces
)

# -----------------------
# Install rules
# -----------------------
install(
    TARGETS navigation_exploration
    LIBRARY DESTINATION ${CMAKE_INSTALL_PREFIX}/navigation_libs/navigation_exploration/libs
)

install(
    DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/include/
    DESTINATION ${CMAKE_INSTALL_PREFIX}/navigation_libs/navigation_exploration/include/navigation_exploration
)
