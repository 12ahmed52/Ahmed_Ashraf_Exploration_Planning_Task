cmake_minimum_required(VERSION 3.10)

# -----------------------
# Project Settings
# -----------------------
project(exploration_navigation
    VERSION 0.1
    DESCRIPTION "Exploration Navigation"
    LANGUAGES C CXX
)

# -----------------------
# C++ Standard
# -----------------------
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# -----------------------
# Build Type
# -----------------------
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Debug CACHE STRING "Choose the build type (Debug or Release)" FORCE)
endif()

# -----------------------
# Export compile commands
# -----------------------
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# -----------------------
# Install directories
# -----------------------
set(CMAKE_INSTALL_PREFIX ${CMAKE_CURRENT_SOURCE_DIR}/install)

# -----------------------
# Subdirectories
# -----------------------
add_subdirectory(src/libs/navigation_libs)
