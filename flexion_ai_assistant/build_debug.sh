#!/bin/bash


# ros2 debug编译
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Debug


# # 直接使用cmake编译
# cd src/ai_assistant
# mkdir build
# cd build
# cmake -DCMAKE_BUILD_TYPE=Debug ..
# make
