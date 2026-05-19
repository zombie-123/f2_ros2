from launch import LaunchDescription
from launch_ros.actions import Node

from launch.actions import RegisterEventHandler, TimerAction, LogInfo
from launch.event_handlers import OnProcessStart

def generate_launch_description():

    node_mic = Node(
        package="flexion_mic_ros2",
        executable="node_mic",
        output='screen',
        parameters=[{"usart_port_name": "/dev/f1_mic",
                    "serial_baud_rate": 115200}]
    )

    voice_control = Node(
        package="flexion_mic_ros2",
        executable="voice_control",
        output='screen',
        parameters=[{"appid": "2265f1dd"}]
    )

    # ld = LaunchDescription()

    # ld.add_action(node_mic)
    # ld.add_action(voice_control)
    
    # return ld


    # 创建延迟启动事件
    delayed_launch = RegisterEventHandler(
        event_handler=OnProcessStart(
            target_action=node_mic,
            on_start=[
                TimerAction(
                    period=3.0,
                    actions=[
                        LogInfo(msg='延迟3秒后,现在启动voice_control...'),
                        voice_control
                    ]
                )
            ]
        )
    )

    return LaunchDescription([
        node_mic,

        delayed_launch,
    ])