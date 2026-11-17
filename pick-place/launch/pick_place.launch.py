from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    config = LaunchConfiguration("config")
    execute = ParameterValue(LaunchConfiguration("execute"), value_type=bool)
    return LaunchDescription([
        DeclareLaunchArgument("config", description="Absolute path to measured robot JSON configuration"),
        DeclareLaunchArgument("execute", default_value="false", description="False is read-only plan preview"),
        Node(package="rpai_pick_place", executable="vision_node", output="screen", parameters=[{"config": config}]),
        Node(package="rpai_pick_place", executable="task_node", output="screen", parameters=[{"config": config, "execute": execute}]),
    ])
