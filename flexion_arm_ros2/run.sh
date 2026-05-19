#!/bin/bash

sudo ip link set can0 down
sudo ip link set can1 down

sudo ip link set can0 type can bitrate 1000000
sudo ip link set can0 up

sudo ip link set can1 type can bitrate 1000000
sudo ip link set can1 up

cd ~/f2_ros2
# setup env
source install/setup.bash

export ROS_DOMAIN_ID=1

ros2 run flexion_arm_ros2 ros2_demo_node
