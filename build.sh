#!/bin/bash
# Builds without the venv on the path, because its newer setuptools can break colcon
set -e
cd "$(dirname "$0")"
unset PYTHONPATH AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH
source /opt/ros/lyrical/setup.bash
colcon build --base-paths src
