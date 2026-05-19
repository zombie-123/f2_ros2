from launch import LaunchDescription
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration
from launch.actions import DeclareLaunchArgument
import os
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    # 参数声明
    publish_interval_arg = DeclareLaunchArgument(
        'publish_interval',
        default_value='180.0',
        description='Battery data publish interval in seconds'
    )
    
    can_interface_arg = DeclareLaunchArgument(
        'can_interface',
        default_value='can3',
        description='CAN interface name'
    )
    
    config_file_arg = DeclareLaunchArgument(
        'config_file',
        default_value=os.path.join(
            get_package_share_directory('flexion_bms'),
            'config',
            'bms_config.yaml'
        ),
        description='Path to configuration file'
    )
    
    # 电池管理节点
    battery_manager_node = Node(
        package='flexion_bms',
        executable='bms_node',
        name='battery_manager',
        output='screen',
        parameters=[
            LaunchConfiguration('config_file'),
            {
                'publish_interval': LaunchConfiguration('publish_interval'),
                'can_interface': LaunchConfiguration('can_interface'),
            }
        ],
        remappings=[
            ('/can/received_messages', '/can_bus/can5/received_messages'),
            ('/can/sent_messages', '/can_bus/can5/sent_messages'),
        ]
    )
    
    # CAN到ROS桥接节点（如果需要）
    # socketcan_bridge_node = Node(
    #     package='socketcan_bridge',
    #     executable='socketcan_bridge_node',
    #     name='socketcan_bridge',
    #     output='screen',
    #     parameters=[{
    #         'interface': LaunchConfiguration('can_interface'),
    #         'enable_can_fd': False,
    #     }],
    #     remappings=[
    #         ('can_rx', '/can_bus/can5/received_messages'),
    #         ('can_tx', '/can_bus/can5/sent_messages'),
    #     ]
    # )
    
    return LaunchDescription([
        publish_interval_arg,
        can_interface_arg,
        config_file_arg,
        # socketcan_bridge_node,
        battery_manager_node,
    ])