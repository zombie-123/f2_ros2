#!/bin/bash

echo "Set locale..."
locale
sudo apt update && sudo apt install locales
sudo locale-gen en_US en_US.UTF-8
sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
export LANG=en_US.UTF-8
locale


echo "Setup Sources..."
sudo apt install software-properties-common
sudo add-apt-repository universe

sudo apt update && sudo apt install curl -y
export ROS_APT_SOURCE_VERSION=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F "tag_name" | awk -F\" '{print $4}')
curl -L -o /tmp/ros2-apt-source.deb "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.$(. /etc/os-release && echo ${UBUNTU_CODENAME:-${VERSION_CODENAME}})_all.deb"
sudo dpkg -i /tmp/ros2-apt-source.deb


echo "Install ROS 2 packages..."
sudo apt update


sudo apt install ros-humble-desktop-full



sudo apt install python3-colcon-common-extensions

echo "source /opt/ros/humble/setup.bash" >> ~/.bashrc
echo "source /usr/share/colcon_cd/function/colcon_cd.sh" >> ~/.bashrc
echo "export _colcon_cd_root=/opt/ros/humble/" >> ~/.bashrc

# /usr/share/colcon_argcomplete/hook/colcon-argcomplete.bash

sudo apt install ros-humble-nav2-msgs


# 安装无线网卡驱动
sudo apt install iwlwifi-modules


# 卸载brltty服务，防止识别USB转串口CP210x类型芯片设备被抢占，从而导致在/dev/tty*中找不到串口
sudo apt purge brltty

# 拔插设备，监控日志
# sudo dmesg -w