import os
import launch
from ament_index_python.packages import get_package_share_directory
import launch_ros.actions


def generate_launch_description():
    # Nodes
    service_node = launch_ros.actions.Node(
        package='robot_patrol',
        executable='direction_s_server_executable',
        arguments=[],
        output='screen',
    )

    patrol_node = launch_ros.actions.Node(
        package='robot_patrol',
        executable='patrol_w_s_executable',
        arguments=[],
        output='screen',
    )

    return launch.LaunchDescription([
        service_node,
        patrol_node
    ])