#!/bin/bash

cd ~/f2_ros2
# setup env
source install/setup.bash

export ROS_DOMAIN_ID=1

#sudo ip link set can2 type can bitrate 500000
#sudo ip link set up can2

# sudo ip link set can3 type can bitrate 500000
# sudo ip link set up can3

ros2 launch flexion_bringup flexion_bringup.launch.py
#nohup ros2 launch flexion_bringup joystick.launch.py &

#nohup ros2 launch flexion_bms bms.launch.py &

#nohup ros2 run flexion_drv_ftservo ftservo_interface --ros-args -p config_file:="config/ftservo_config.yaml" &
