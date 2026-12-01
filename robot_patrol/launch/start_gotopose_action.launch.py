import os
import launch
from ament_index_python.packages import get_package_share_directory
import launch_ros.actions


def generate_launch_description():
    rviz_config = os.path.join(
        get_package_share_directory('robot_patrol'),
        'robot_patrol.rviz'
    )

    # Nodes
    go_to_pose_node = launch_ros.actions.Node(
        package='robot_patrol',
        executable='go_to_pose_action_executable',
        output='screen',
        remappings=[
            ('/odom', '/fastbot_1/odom'),
            ('/cmd_vel', '/fastbot_1/cmd_vel'),
        ],
    )

    rviz_node = launch_ros.actions.Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config],
        output='screen',
    )

    return launch.LaunchDescription([
        rviz_node,
        go_to_pose_node,
    ])
