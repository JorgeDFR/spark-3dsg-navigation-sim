from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("scenario", default_value="scenarios/validation/corridor_checkpoints.yaml"),
        Node(
            package="spark_navigation_sim",
            executable="executor",
            arguments=[LaunchConfiguration("scenario")],
            output="screen",
        ),
    ])
