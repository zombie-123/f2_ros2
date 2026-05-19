#!/bin/bash

export ROS_DOMAIN_ID=1

source ~/f2_ros2/flexion_mic/install/setup.bash

# sleep 2

cd /home/wheeltec/f2_ros2/flexion_ai_assistant

source install/setup.bash

echo "查看所有input设备...."

# 设置输入设备
# 1. 查看所有输入设备
pactl list sources short
# 2. 设置六麦为默认输入设备
# # 206外接麦
# pactl set-default-source alsa_input.usb-iflytek_XFM-DP-V0.0.18_bc00144082110821b90-01.mono-fallback

# 206内置麦
pactl set-default-source alsa_input.usb-iflytek_XFM-DP-V0.0.18_1c001425758108a2610-01.mono-fallback
# 3. 验证设置

echo "当前默认input设备...."
pactl info | grep "Default Source"

echo "============================"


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
amixer -c Device sset PCM 60%
# amixer -c Device_1 sset PCM 100%
# amixer -c Device_1 sset PCM 100%
# 或
# amixer -c 5 sset PCM 100%

export AI_ASSISTANT_SOURCE_DIR=$HOME/f2_ros2/flexion_ai_assistant/install/ai_assistant/share/ai_assistant

ros2 run ai_assistant ai_node

