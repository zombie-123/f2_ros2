#!/bin/bash

sudo ip link set can2 down

cd ~/f2_ros2
source install/setup.bash

export ROS_DOMAIN_ID=1

#ros2 run flexion_drv_waist waist_interface --ros-args -p can_port:=can1 -p velocity:=30.0
ros2 run flexion_drv_waist waist_interface --ros-args -p config_file:=$(pwd)/flexion_drv_waist/config/waist_config.yaml
#ros2 run flexion_drv_waist waist_interface
