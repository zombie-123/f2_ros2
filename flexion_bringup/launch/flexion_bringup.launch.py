import os
from pathlib import Path
import launch
from launch.actions import SetEnvironmentVariable
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction,
                            IncludeLaunchDescription, SetEnvironmentVariable)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import PushRosNamespace
import launch_ros.actions
from launch.conditions import IfCondition
from launch.conditions import UnlessCondition

def generate_launch_description():
    # Get the launch directory
    bringup_dir = get_package_share_directory('flexion_bringup')
    launch_dir = os.path.join(bringup_dir, 'launch')
        
    ekf_config = Path(get_package_share_directory('flexion_bringup'), 'config', 'ekf.yaml')
    ekf_carto_config = Path(get_package_share_directory('flexion_bringup'), 'config', 'ekf_carto.yaml')
    imu_config = Path(get_package_share_directory('flexion_bringup'), 'config', 'imu.yaml')

    
    ftservo_pkg_dir = get_package_share_directory('flexion_drv_ftservo')
    bms_pkg_dir = get_package_share_directory('flexion_bms')

    ftservo_config = os.path.join(ftservo_pkg_dir, 'config', 'ftservo_config.yaml')
    bms_config = os.path.join(bms_pkg_dir, 'config', 'bms_config.yaml')

    carto_slam = LaunchConfiguration('carto_slam', default='false')
    
    # Joystick related launch arguments
    enable_joystick = LaunchConfiguration('enable_joystick', default='true')
    axis_linear = LaunchConfiguration('axis_linear', default='1')
    axis_angular = LaunchConfiguration('axis_angular', default='0')  
    v_linear = LaunchConfiguration('v_linear', default='0.3')
    v_angular = LaunchConfiguration('v_angular', default='0.5')
    log_level = LaunchConfiguration('log_level', default='info')
    
    carto_slam_dec = DeclareLaunchArgument('carto_slam', default_value='false')
    
    # Joystick related launch arguments declaration
    enable_joystick_dec = DeclareLaunchArgument('enable_joystick', default_value='true',
                                                description='Enable joystick control')
    axis_linear_dec = DeclareLaunchArgument('axis_linear', default_value='1',
                                            description='Linear axis for joystick')
    axis_angular_dec = DeclareLaunchArgument('axis_angular', default_value='0',
                                             description='Angular axis for joystick')
    v_linear_dec = DeclareLaunchArgument('v_linear', default_value='0.3',
                                         description='Maximum linear velocity')
    v_angular_dec = DeclareLaunchArgument('v_angular', default_value='0.5',
                                          description='Maximum angular velocity')
    log_level_dec = DeclareLaunchArgument('log_level', default_value='info',
                                          description='Log level (debug, info, warn, error)')
            
    flexion_robot = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(launch_dir, 'base_serial.launch.py')),
    )
     
    robot_ekf = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(launch_dir, 'ekf.launch.py')),
            launch_arguments={'carto_slam':carto_slam}.items(),            
    )
    
    #Modify the z-axis transformation parameters of the base_to_link node according to the vehicle model:
    #(V550_mec,0.02027), (V550_4wd,0.01463), (V550_akm,0.02027),
    #(mini_akm,0.0216), (mini_diff,0.01563),(mini_tank,0.03715), (mini_mec,0.07258), (mini_omni,0.06542), (mini_4wd,0.0682),
    #(brushless_senior_diff,0.07348), (A1_diff,0.0277), 
    #(senior_akm,0.03826), (senior_mec_bs,0.02391), (senior_4wd_bs,0.04994), (senior_omni,0.09016),
    #(senior_mec_dl,0.05882), (senior_4wd_dl,0.05823),(senior_diff,0.0374),  
    #(top_akm_bs,0.049), (top_mec_bs,0.05274), (top_4wd_bs,0.08786), (top_omni,0.0192), (top_akm_dl,0.11744), 
    #(top_mec_dl,0.03802), (top_4wd_dl,0.07454), (top_mec_EightDrive,0.03553),
    #(flagship_mec_bs,0.11274), (four_wheel_diff_bs,0.14153),(four_wheel_diff_dl,0.06887), 
    #(flagship_4wd_bs,0.14917), (flagship_mec_dl,0.03816), (flagship_4wd_dl_robot,0.07384)  
    #e.g. 'minibot_type:mini_akm'
    #arguments=['0', '0', '0.0216','0', '0','0','base_footprint','base_link'] 
    base_to_link = launch_ros.actions.Node(
            package='tf2_ros', 
            executable='static_transform_publisher', 
            name='base_to_link',
            arguments=['0', '0', '0','0', '0','0','base_footprint','base_link'],
    )
    base_to_gyro = launch_ros.actions.Node(
            package='tf2_ros', 
            executable='static_transform_publisher', 
            name='base_to_gyro',
            arguments=['0', '0', '0','0', '0','0','base_footprint','gyro_link'],
    )
    
    imu_filter_node =  launch_ros.actions.Node(
        package='imu_filter_madgwick',
        executable='imu_filter_madgwick_node',
        parameters=[imu_config]
    )
    
                           
    joint_state_publisher_node = launch_ros.actions.Node(
            package='joint_state_publisher', 
            executable='joint_state_publisher', 
            name='joint_state_publisher',
    )
    
    #robot_mode_description.launch.py contains flagship products, usually larger chassis robots
    #launch_arguments choices:
    #diff_robot
    #senior_akm/top_akm_bs/top_akm_dl
    #senior_mec_bs/senior_mec_dl/top_mec_bs/top_mec_dl/ mec_EightDrive_robot/flagship_mec_bs_robot/flagship_mec_dl_robot??
    #senior_omni/top_omni
    #senior_4wd_bs_robot/senior_4wd_dl_robot/flagship_4wd_bs_robot/flagship_4wd_dl_robot/top_4wd_bs_robot/top_4wd_dl_robot
    #senior_diff_robot/four_wheel_diff_bs/four_wheel_diff_dl/flagship_four_wheel_diff_bs_robot/flagship_four_wheel_diff_dl_robot
    #!!!At the same time, you need to modify ld.add_action(flagship_type) and #ld.add_action(minibot_type)
    
#     flagship_type = IncludeLaunchDescription(
#             PythonLaunchDescriptionSource(os.path.join(launch_dir, 'robot_mode_description.launch.py')),
#             launch_arguments={'diff_robot': 'true'}.items(),
#     )

    # 手柄
    # Joystick related nodes (conditionally enabled)
    joy_node = launch_ros.actions.Node(
        package='joy', 
        executable='joy_node',
        name='joy_node', 
        output="screen",
        condition=IfCondition(enable_joystick)
    )

    flexion_bringup_node = launch_ros.actions.Node(
        package='flexion_bringup', 
        executable='flexion_bringup_node',
        name='flexion_bringup_node',  
        parameters=[{'axis_linear': axis_linear, 
                     'axis_angular': axis_angular, 
                     'v_linear': v_linear,
                     'v_angular': v_angular}],
        output="screen",
        arguments=['--ros-args', '--log-level', log_level],
        condition=IfCondition(enable_joystick)
    )

    # 创建节点
    # 舵机
    ftservo_node = launch_ros.actions.Node(
        package='flexion_drv_ftservo',
        executable='ftservo_interface',
        name='ftservo_interface',
        parameters=[{'config_file': ftservo_config}],
        output='screen'
    )
    
    # 电池
    bms_node = launch_ros.actions.Node(
        package='flexion_bms',
        executable='bms_node',
        name='bms_node',
        parameters=[{'config_file': bms_config}],
        output='screen'
    )
    
    
    ld = LaunchDescription()


    #ld.add_action(flagship_type)
    ld.add_action(carto_slam_dec)
    
    # Add joystick related launch arguments
    ld.add_action(enable_joystick_dec)
    ld.add_action(axis_linear_dec)
    ld.add_action(axis_angular_dec)
    ld.add_action(v_linear_dec)
    ld.add_action(v_angular_dec)
    ld.add_action(log_level_dec)
    
    ld.add_action(flexion_robot)
    ld.add_action(base_to_link)
    ld.add_action(base_to_gyro)
    ld.add_action(joint_state_publisher_node)
    ld.add_action(imu_filter_node)    
    ld.add_action(robot_ekf)
    ld.add_action(ftservo_node)    
    ld.add_action(bms_node)
    
    # Add joystick nodes (conditionally enabled)
    ld.add_action(joy_node)
    ld.add_action(flexion_bringup_node)

    return ld