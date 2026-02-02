message("############# Navigation Interfaces Library CMake ##################")

# -----------------------
# Build navigation_interfaces library
# -----------------------
add_library(navigation_interfaces SHARED
    src/navigation_interfaces.cpp
)

# -----------------------
# Include directories
# -----------------------
target_include_directories(navigation_interfaces PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)

# -----------------------
# Install rules
# -----------------------
install(
    TARGETS navigation_interfaces
    LIBRARY DESTINATION ${CMAKE_INSTALL_PREFIX}/navigation_libs/navigation_interfaces/libs
)

install(
    DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/include/
    DESTINATION ${CMAKE_INSTALL_PREFIX}/navigation_libs/navigation_interfaces/include/navigation_interfaces
)
