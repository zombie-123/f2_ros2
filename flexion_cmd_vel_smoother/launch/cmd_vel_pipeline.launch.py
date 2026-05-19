from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    mux_arg_specs = [
        ("topics", "['/cmd_vel_joy','/cmd_vel_nav']"),
        ("timeouts", "[0.3,0.5]"),
        ("priorities", "[100,50]"),
        ("output_topic", "/cmd_vel_raw"),
        ("rate", "50.0"),
    ]
    smoother_arg_specs = [
        ("smoother_input_topic", "/cmd_vel_raw"),
        ("smoother_output_topic", "/cmd_vel"),
        ("smoother_rate", "50.0"),
        ("timeout", "0.5"),
        ("max_accel_linear", "0.08"),
        ("max_decel_linear", "0.12"),
        ("max_accel_angular", "0.4"),
        ("max_decel_angular", "0.6"),
    ]

    mux_cfg = {name: LaunchConfiguration(name, default=value) for name, value in mux_arg_specs}
    smoother_cfg = {name: LaunchConfiguration(name, default=value) for name, value in smoother_arg_specs}

    return LaunchDescription(
        [
            *[DeclareLaunchArgument(name, default_value=value) for name, value in mux_arg_specs],
            *[DeclareLaunchArgument(name, default_value=value) for name, value in smoother_arg_specs],
            Node(
                package="flexion_cmd_vel_smoother",
                executable="cmd_vel_mux",
                name="cmd_vel_mux",
                output="screen",
                parameters=[
                    {
                        "topics": mux_cfg["topics"],
                        "timeouts": mux_cfg["timeouts"],
                        "priorities": mux_cfg["priorities"],
                        "output_topic": mux_cfg["output_topic"],
                        "rate": mux_cfg["rate"],
                    }
                ],
            ),
            Node(
                package="flexion_cmd_vel_smoother",
                executable="cmd_vel_smoother",
                name="cmd_vel_smoother",
                output="screen",
                parameters=[
                    {
                        "input_topic": smoother_cfg["smoother_input_topic"],
                        "output_topic": smoother_cfg["smoother_output_topic"],
                        "rate": smoother_cfg["smoother_rate"],
                        "timeout": smoother_cfg["timeout"],
                        "max_accel_linear": smoother_cfg["max_accel_linear"],
                        "max_decel_linear": smoother_cfg["max_decel_linear"],
                        "max_accel_angular": smoother_cfg["max_accel_angular"],
                        "max_decel_angular": smoother_cfg["max_decel_angular"],
                    }
                ],
            ),
        ]
    )

