# Voice
包含语音交互(调用deepseek)、语音指令控制机器人前进等动作、文本转语音文件tts_make、文本转语音实时spinx
打招呼互动：机器人识别出唤醒词的方位，扭腰别朝向打招呼方，举起手臂打招呼。


colcon build --packages-select flexion_mic --cmake-args -DCMAKE_BUILD_TYPE=Debug

ros2 topic publish flexion_msgs::msg::PositionCmd{canid:1,q:100000}

ros2 service call /get_offline_result_srv flexion_mic_msg/srv/GetOfflineResult "{input_data: 'some_string', enable_processing: true}"


# 设置唤醒词, awake_word中的数值代表音调
ros2 service call /set_awake_word flexion_mic_msg/srv/SetAwakeWord "{awake_word: 'xiao3 yue4 xiao3 yue4', threshold: '500'}"



ip link show

sudo ip link set can1 down