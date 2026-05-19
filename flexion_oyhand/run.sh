#!/bin/bash

cd /home/wheeltec/f2_ros2
# setup env
source install/setup.bash

export ROS_DOMAIN_ID=1

ros2 run flexion_oyhand rohand_node \
    --ros-args \
    --params-file $(ros2 pkg prefix flexion_oyhand)/share/flexion_oyhand/config/config.yaml
