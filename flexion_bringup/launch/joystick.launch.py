import os
from pathlib import Path
from launch import LaunchDescription
import launch_ros.actions
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory
def generate_launch_description():

    axis_linear = LaunchConfiguration('axis_linear', default='1')
    axis_angular = LaunchConfiguration('axis_angular', default='0')  
    v_linear = LaunchConfiguration('v_linear', default='0.3')
    v_angular = LaunchConfiguration('v_angular', default='0.5')  
    
    bringup_dir = get_package_share_directory('flexion_bringup')
    launch_dir = os.path.join(bringup_dir, 'launch')
    flexion_robot = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(launch_dir, 'flexion_bringup.launch.py')),
    )
  
    return LaunchDescription([
        DeclareLaunchArgument(
            'log_level',
            default_value='info',
            description='Log level (debug, info, warn, error)'
        ),
        #flexion_robot,
        launch_ros.actions.Node(
            package='joy', 
            executable='joy_node',
            name='joy_node', 
            output="screen",),

        launch_ros.actions.Node(
            package='flexion_bringup', 
            executable='flexion_bringup_node',
            name='flexion_bringup_node',  
            parameters=[{'axis_linear': axis_linear, 
                         'axis_angular': axis_angular, 
                         'v_linear': v_linear,
                         'v_angular': v_angular}],
            output="screen",
            arguments=['--ros-args', '--log-level', LaunchConfiguration('log_level')]
            )

  ])
