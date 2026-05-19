from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    arg_specs = [
        ("input_topic", "cmd_vel_raw"),
        ("output_topic", "cmd_vel"),
        ("rate", "50.0"),
        ("timeout", "0.5"),
        ("max_accel_linear", "0.08"),
        ("max_decel_linear", "0.12"),
        ("max_accel_angular", "0.4"),
        ("max_decel_angular", "0.6"),
    ]
    cfg = {name: LaunchConfiguration(name, default=value) for name, value in arg_specs}

    return LaunchDescription(
        [
            *[DeclareLaunchArgument(name, default_value=value) for name, value in arg_specs],
            Node(
                package="flexion_cmd_vel_smoother",
                executable="cmd_vel_smoother",
                name="cmd_vel_smoother",
                output="screen",
                parameters=[{name: cfg[name] for name, _ in arg_specs}],
            ),
        ]
    )

