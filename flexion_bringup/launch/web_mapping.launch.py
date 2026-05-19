from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource, AnyLaunchDescriptionSource
from launch_ros.actions import Node
import os
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    # 1. 获取各个功能包的路径
    wheeltec_dir = get_package_share_directory('turn_on_wheeltec_robot')
    lidar_dir = get_package_share_directory('lslidar_driver')
    slam_dir = get_package_share_directory('slam_toolbox')
    rosbridge_dir = get_package_share_directory('rosbridge_server')

    # 2. 启动底盘驱动 (带 IMU 参数)
    chassis_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(wheeltec_dir, 'launch', 'base_serial.launch.py')),
        launch_arguments={'use_imu': 'true'}.items()
    )

    # 3. 启动雷达驱动 (Lslidar N10)
    lidar_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(lidar_dir, 'launch', 'lsn10_uart_launch.py'))
    )

    # 4. 发布静态 TF (根据你提供的精确数值)
    static_tf_node = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='base_to_laser_tf',
        arguments=['0.13999', '-0.000027993', '0.17985', '0', '0', '0', 'base_footprint', 'laser_link']
    )

    # 5. 启动 SLAM 建图 (Slam Toolbox)
    # 注意：如果你的雷达话题带命名空间（如 /x10/scan），这里需要重映射
    slam_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(slam_dir, 'launch', 'online_async_launch.py')),
        # 如果需要重映射话题，可以在这里添加 remappings
    )

    # 6. 启动网页桥接器 (Rosbridge Server)
    # 默认端口 9090
    rosbridge_launch = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(os.path.join(rosbridge_dir, 'launch', 'rosbridge_websocket_launch.xml'))
    )

    return LaunchDescription([
        chassis_launch,
        lidar_launch,
        static_tf_node,
        slam_launch,
        rosbridge_launch
    ])
