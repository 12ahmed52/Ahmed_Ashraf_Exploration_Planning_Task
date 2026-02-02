message("############# Navigation Libs CMake ##################")

# -----------------------
# List of navigation libraries
# -----------------------
set(NAV_LIBS
    navigation_interfaces
    # navigation_common_utils
    navigation_ogm_planners
    navigation_velocity_profile
    navigation_lateral_controller
    navigation_longitudinal_controller
    navigation_exploration

)

# -----------------------
# Add subdirectories
# -----------------------
foreach(lib ${NAV_LIBS})
    add_subdirectory(${lib})
endforeach()
