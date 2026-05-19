#!/bin/bash


# # 定义两个方法
close_hand() {
    local hand_side=$1
    local topic_name="/f2/hand/${hand_side}/target_joint_states"
    # local frame_id="rohand_${hand_side == 'left' ? '21' : '22'}"
    
    # 根据左右手设置不同的 frame_id
    if [ "$hand_side" = "left" ]; then
        frame_id="rohand_21"
    else
        frame_id="rohand_22"
    fi
    
    ros2 topic pub --once $topic_name sensor_msgs/msg/JointState "
    {
    header: {
        stamp: {
        sec: 0,
        nanosec: 0
        },
        frame_id: \"$frame_id\"
    },
    position: [20000, 65535, 65535, 65535, 65535, 10000],
    velocity: [15000, 25000, 35000, 45000, 55000, 15000]
    }"
    return 0
}

open_hand() {
    local hand_side=$1
    local topic_name="/f2/hand/${hand_side}/target_joint_states"
    # local frame_id="rohand_${hand_side == 'left' ? '21' : '22'}"
    
    # 根据左右手设置不同的 frame_id
    if [ "$hand_side" = "left" ]; then
        frame_id="rohand_21"
    else
        frame_id="rohand_22"
    fi
    
    ros2 topic pub --once $topic_name sensor_msgs/msg/JointState "
    {
    header: {
        stamp: {
        sec: 0,
        nanosec: 0
        },
        frame_id: \"$frame_id\"
    },
    position: [0, 0, 0, 0, 0, 0],
    velocity: [15000, 25000, 35000, 45000, 55000, 15000]
    }"
    return 0
}

# 便捷方法：单独控制左手
close_left() {
    close_hand "left"
}

open_left() {
    open_hand "left"
}

# 便捷方法：单独控制右手
close_right() {
    close_hand "right"
}

open_right() {
    open_hand "right"
}

# 便捷方法：同时控制双手
close_both() {
    close_hand "left"
    close_hand "right"
}

open_both() {
    open_hand "left"
    open_hand "right"
}


# 无限循环，按Ctrl+C停止
while true; do
    # open
    # sleep 2  # 延迟3秒
    # close
    # sleep 2  # 延迟3秒

    echo "right====="

    open_right
    sleep 1  # 延迟3秒
    close_right
    sleep 1  # 延迟3秒

    echo "left======"

    open_left
    sleep 1  # 延迟3秒
    close_left
    sleep 1  # 延迟3秒
done


# open
# sleep 3  # 延迟3秒
# close
# sleep 3  # 延迟3秒
