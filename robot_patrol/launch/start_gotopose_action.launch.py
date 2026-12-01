import launch
import launch_ros.actions


def generate_launch_description():
    # Nodes
    go_to_pose_node = launch_ros.actions.Node(
        package='robot_patrol',
        executable='go_to_pose_action_executable',
        arguments=[],
        output='screen',
    )

    return launch.LaunchDescription([
        go_to_pose_node,
    ])
