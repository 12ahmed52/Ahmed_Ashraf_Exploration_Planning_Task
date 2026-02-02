message("############# Navigation Ogm Planners Library CMake ##################")

# -----------------------
# Build navigation_ogm_planners library
# -----------------------
add_library(navigation_ogm_planners SHARED
    src/dubins.cpp
    src/rs_path.cpp
    src/hybrid_a_star.cpp
)

# -----------------------
# Include directories
# -----------------------
target_include_directories(navigation_ogm_planners PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)

# -----------------------
# Link dependencies
# -----------------------
target_link_libraries(navigation_ogm_planners PUBLIC
    navigation_interfaces
)

# -----------------------
# Install rules
# -----------------------
install(
    TARGETS navigation_ogm_planners
    LIBRARY DESTINATION ${CMAKE_INSTALL_PREFIX}/navigation_libs/navigation_ogm_planners/libs
)

install(
    DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/include/
    DESTINATION ${CMAKE_INSTALL_PREFIX}/navigation_libs/navigation_ogm_planners/include/navigation_ogm_planners
)
