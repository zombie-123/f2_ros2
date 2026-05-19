#!/bin/bash

cd ~/f2_ros2
# rm -rf build install log
# colcon build
source install/setup.bash


# echo "编译pkg_drv_eyou..."
# cd ~/pkg_drv_eyou
# rm -rf build install log
# colcon build


# echo "复制 pkg_drv_eyou/lib/ to /usr/lib/..."
# sudo cp ./lib/*.so /usr/lib/


# echo "编译pkg_drv_ld2..."

# cd ~/pkg_drv_ld2
# rm -rf build install log
# colcon build



cd ~/f2_ros2/flexion_mic

# # echo "编译serial_ros2..."
# cd serial_ros2
# # rm -rf build install log
# colcon build

# echo "编译flexion_mic..."
# cd ..

# source ../pkg_drv_eyou/install/setup.bash
# source ../pkg_drv_ld2/install/setup.bash
source serial_ros2/install/setup.bash

# rm -rf build install log
colcon build

# echo "复制 flexion_mic_ros2/lib/arm64 to /usr/lib/..."
# sudo cp flexion_mic_ros2/lib/arm64/*.so /usr/lib/

echo "编译success!!!"

