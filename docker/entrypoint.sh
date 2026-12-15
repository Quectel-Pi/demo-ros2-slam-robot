#!/bin/bash
set -e

source /opt/ros/humble/setup.bash
source /opt/rover_ws/install/setup.bash

exec "$@"
