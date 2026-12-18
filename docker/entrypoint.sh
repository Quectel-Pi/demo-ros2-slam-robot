#!/bin/bash
# Load ROS and workspace environments before handing control to the container command.
set -e

source /opt/ros/humble/setup.bash
source /opt/rover_ws/install/setup.bash

exec "$@"
