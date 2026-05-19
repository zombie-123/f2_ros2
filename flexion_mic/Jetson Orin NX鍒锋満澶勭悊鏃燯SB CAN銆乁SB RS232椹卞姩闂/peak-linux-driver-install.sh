#!/bin/bash

# 解压驱动
tar -zxvf peak-linux-driver-8.15.2.tar.gz
cd peak-linux-driver-8.15.2

# 安装依赖
gcc -v
sudo apt install gcc-12
sudo apt install nvidia-l4t-kernel nvidia-l4t-kernel-headers

# 先卸载内核peak_usb驱动,防止冲突
sudo modprobe -r peak_usb

sudo rmmod pcan
make clean
make NET=NETDEV_SUPPORT
sudo make install
sudo modprobe pcan

# Verify SocketCAN is active
cat /proc/pcan