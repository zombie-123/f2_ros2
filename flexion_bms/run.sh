#!/bin/bash

# 设置CAN接口（以can5为例）
#sudo ip link set can5 type can bitrate 500000
#sudo ip link set up can5

cd ~/f2_ros2
# setup env
source install/setup.bash

#export ROS_DOMAIN_ID=1

# 使用默认配置
ros2 launch flexion_bms bms.launch.py

# 自定义配置
#ros2 launch flexion_bms bms.launch.py publish_interval:=60.0 can_interface:=can5
#ros2 run flexion_bms bms_node --ros-args --log-level debug
