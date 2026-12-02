#!/usr/bin/env bash
set -eo pipefail

source /opt/ros/jazzy/setup.bash
export ROS_LOG_DIR=/tmp/so101-ros-logs

case "${1:-start}" in
    start)
        # The source package is mounted read-only. Keep colcon output in the container.
        mkdir -p /tmp/so101-gazebo
        cd /tmp/so101-gazebo
        colcon build --base-paths /workspace/src --packages-select scara_topload_description
        source install/setup.bash

        launch=(ros2 launch scara_topload_description gazebo.launch.py)
        if [ "${GAZEBO_HEADLESS:-false}" = true ]; then
            exec "${launch[@]}" headless:=true
        fi
        exec /bin/bash /opt/so101-run/desktop.sh gazebo "${launch[@]}"
        ;;
    *)
        source /tmp/so101-gazebo/install/setup.bash
        exec "$@"
        ;;
esac
