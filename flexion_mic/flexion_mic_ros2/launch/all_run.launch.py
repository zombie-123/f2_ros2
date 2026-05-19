from launch import LaunchDescription
from launch_ros.actions import Node

from launch.actions import RegisterEventHandler, TimerAction, LogInfo, ExecuteProcess
from launch.event_handlers import OnProcessStart

# from launch.actions import (
#     ExecuteProcess, 
#     TimerAction, 
#     RegisterEventHandler,
#     LogInfo,
#     Shutdown,
#     OpaqueFunction,
#     DeclareLaunchArgument,
#     EmitEvent,
# )

def generate_launch_description():
    base_launch = ExecuteProcess(
        cmd=['ros2', 'launch', 'flexion_mic_ros2', 'base.launch.py'],
        name='flexion_mic_base_launch',
        output='screen'
    )

    # mic_launch = ExecuteProcess(
    #     cmd=['ros2', 'launch', 'flexion_mic_ros2', 'mic_init.launch.py'],
    #     name='flexion_mic_init_launch',
    #     output='screen'
    # )

    return LaunchDescription([
        base_launch,

        RegisterEventHandler(
            OnProcessStart(
                target_action=base_launch,
                on_start=[
                    LogInfo(msg="Starting flexion_mic_ros2 base..."),
                    TimerAction(
                        period=12.0,
                        actions=[
                            LogInfo(msg="Starting flexion_mic_ros2 mic_init..."),
                            # mic_launch,
                        ]
                    )
                ]
            )
        ),
    ])