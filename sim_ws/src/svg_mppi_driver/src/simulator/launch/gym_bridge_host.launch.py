from launch import LaunchDescription
from launch.actions import Node
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # Launch RViz
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz_sim',
        arguments=['-d', PathJoinSubstitution([
            FindPackageShare('f1tenth_gym_ros'),
            'launch',
            'gym_bridge.rviz'
        ])],
        output='screen'
    )

    return LaunchDescription([
        rviz_node,
    ])
