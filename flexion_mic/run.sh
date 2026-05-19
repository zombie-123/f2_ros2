#!/bin/bash

cd ~/f2_ros2/flexion_mic/
# setup env
source install/setup.bash

export ROS_DOMAIN_ID=1

ros2 launch flexion_mic_ros2 all_run.launch.py
