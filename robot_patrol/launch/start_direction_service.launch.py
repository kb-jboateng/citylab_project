import launch
import launch_ros.actions


def generate_launch_description():
    # Nodes
    service_node = launch_ros.actions.Node(
        package='robot_patrol',
        executable='direction_s_server_executable',
        arguments=[],
        output='screen',
    )

    return launch.LaunchDescription([
        service_node,
    ])