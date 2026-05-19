#!/bin/bash

cd ~/f2_ros2
source install/setup.bash

export ROS_DOMAIN_ID=1

ros2 launch lslidar_driver lslidar_x10_launch.py
