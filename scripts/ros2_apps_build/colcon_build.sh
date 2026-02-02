cd ../../src/ros2_apps

export COLCON_DEFAULTS_FILE=../../scripts/ros2_apps_build/config_colcon.yaml
export COLCON_LOG_PATH=../../logs/build_logs/ros2_apps_build

colcon build --symlink-install --parallel-workers 4
