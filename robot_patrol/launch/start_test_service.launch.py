import launch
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