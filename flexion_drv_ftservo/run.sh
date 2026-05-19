#!/bin/bash

cd ~/f1_ros2/flexion_msgs
source install/setup.bash

cd ~//f1_ros2
# setup env
source install/setup.bash

export ROS_DOMAIN_ID=1

ros2 run flexion_drv_ftservo ftservo_interface --ros-args -p config_file:="config/ftservo_config.yaml"
