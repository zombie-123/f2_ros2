#!/bin/bash

# sleep 20

cd ~/f2_ros2
# setup env
source install/setup.bash

export ROS_DOMAIN_ID=1


echo "查看所有output设备...."
# 设置输出设备
# 1. 查看所有输出设备
pactl list short sinks
# 2. 设置USB默认输出设备
# # pactl set-default-sink alsa_output.usb-Generic_USB2.0_Device_20170726905923-01.analog-stereo
# pactl set-default-sink alsa_output.usb-C-Media_Electronics_Inc._USB_Audio_Device-00.stereo-fallback
# # pactl set-default-sink alsa_output.usb-C-Media_Electronics_Inc._USB_Audio_Device-00.analog-stereo
# # pactl set-default-sink alsa_output.usb-C-Media_Electronics_Inc._USB_Audio_Device-00.analog-stereo.2

# 列出的输出设备有时会变，不能直接写死，通过以下脚本来匹配并配置默认输出
TARGET_PATTERN="usb-C-Media_Electronics_Inc._USB_Audio_Device"
SINK=$(pactl list short sinks | awk -v pat="$TARGET_PATTERN" '$2 ~ pat {print $2; exit}')
pactl set-default-sink "$SINK"

# 3. 验证设置
echo "当前默认output设备...."
pactl info | grep "Default Sink"


echo "============================"

# 设置音量
cat /proc/asound/cards
amixer -c Device sset PCM 100%


ros2 launch flexion_joy only_joy.launch.py

