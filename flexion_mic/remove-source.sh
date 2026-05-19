#!/bin/bash


# 删除源码


# # pkg_drv_eyou
# echo "删除pkg_drv_eyou源码"
# rm -rf ~/pkg_drv_eyou/src
# rm -rf ~/pkg_drv_eyou/example

# # pkg_drv_ld2
# echo "删除pkg_drv_ld2源码"
# rm -rf ~/pkg_drv_ld2/src

# flexion_mic
echo "删除flexion_mic源码"
rm -rf ~/flexion_mic/serial_ros2/src
rm -rf ~/flexion_mic/flexion_mic_ros2

# pkg_hand
echo "删除pkg_hand源码"
rm -rf ~/pkg_hand/src

# pkg_ehand
echo "删除pkg_ehand源码"
rm -rf ~/pkg_ehand/src

# 删除.git文件夹
echo "删除.git"
rm -rf ~/pkg_drv_eyou/.git
rm -rf ~/pkg_drv_ld2/.git
rm -rf ~/flexion_mic/.git
rm -rf ~/pkg_hand/.git
rm -rf ~/pkg_ehand/.git

# # 删除.tar.gz
# echo "删除.tar.gz"
# rm ~/flexion_mic.tar.gz
# rm ~/pkg_hand.tar.gz
# rm ~/pkg_ehand.tar.gz
# rm -f ~/pkg_drv*.tar.gz
