import os 
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction,IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration,PathJoinSubstitution
from launch.conditions import IfCondition,UnlessCondition
from launch_ros.actions import Node
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory


#def launch(launch_descriptor, argv):
def generate_launch_description():
    # Declare the launch arguments
    use_imu_declare = DeclareLaunchArgument(
        'use_imu',
        default_value='false',  
        description='If true, use imu'
    )
    declare_use_imu = LaunchConfiguration('use_imu')

    

    # Extract common parameters
    common_params = {
        'usart_port_name': '/dev/f2_agv',
        'serial_baud_rate': 115200,
        'robot_frame_id': 'base_footprint',
        'odom_frame_id': 'odom_combined',
        'cmd_vel': 'cmd_vel',
        'akm_cmd_vel': 'none',
        'product_number': 0,
        'odom_x_scale': 1.0,
        'odom_y_scale': 1.0,
        'odom_z_scale_positive': 1.0,
        'odom_z_scale_negative': 1.0
    }
    
    remappings=[('imu/data_raw', 'imu/data_board')]

    use_imu = Node(
        condition=UnlessCondition(declare_use_imu),
        package='flexion_bringup', 
        executable='flexion_bringup_node', 
        output='screen',
        parameters=[common_params],
    )

    bringup_robot = GroupAction(
        condition=IfCondition(declare_use_imu),
        actions=[
            Node(
                package='flexion_bringup', 
                executable='flexion_bringup_node', 
                output='screen',
                parameters=[common_params],
                remappings=remappings,),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(get_package_share_directory('yesense_std_ros2'), 
                                'launch', 'yesense_node.launch.py'))),
        ]
    )


    ld = LaunchDescription()
    ld.add_action(use_imu_declare)  # 添加声明到ld
    ld.add_action(use_imu)
    ld.add_action(bringup_robot)

    return ld
