import os
import launch
from ament_index_python.packages import get_package_share_directory
import launch_ros.actions


def generate_launch_description():
    # Nodes
    test_service_node = launch_ros.actions.Node(
        package='robot_patrol',
        executable='test_service_executable',
        arguments=[],
        output='screen',
    )

    return launch.LaunchDescription([
        test_service_node,
    ])