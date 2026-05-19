#!/bin/bash

cd ~/f1_ros2
cd ~/f2_ros2
# setup env
source install/setup.bash

export ROS_DOMAIN_ID=1

ros2 run flexion_ppt_speaker node_ppt_speaker
