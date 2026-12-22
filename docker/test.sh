#!/bin/bash
set -e

sudo apt-get install tree

cd /root/sas_robot_driver_ur_devel
ls .
colcon build
source install/setup.bash

PACKAGE_SHARE_PATH=$(ros2 pkg prefix sas_robot_driver_ur --share)

echo "$PACKAGE_SHARE_PATH"
tree "$PACKAGE_SHARE_PATH"
cat "$PACKAGE_SHARE_PATH"/robots/ur3e.json

# These tests use a robot that only exists in the container
colcon test
colcon test-result --verbose
