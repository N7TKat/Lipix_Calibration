#!/bin/bash

set -e

# ROS 2 environment + livox_ros_driver2
source "/opt/ros/jazzy/setup.bash"
source "/home/ws_livox/install/setup.bash"

echo "================Docker Env Ready================"

cd /home/ros2_ws

exec "$@"
