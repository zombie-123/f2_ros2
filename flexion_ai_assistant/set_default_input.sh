#!/bin/bash

# 1. 查看所有输入设备
pactl list sources short
# 2. 设置六麦为默认输入设备
pactl set-default-source alsa_input.usb-iflytek_XFM-DP-V0.0.18_bc00144082110821b90-01.mono-fallback
# 3. 验证设置
pactl info | grep "Default Source"
