from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # Launch simulator on ROS 2 native
    gym_bridge_host_launch = IncludeLaunchDescription(
        PathJoinSubstitution([
            FindPackageShare('f1tenth_gym_ros'),
            'launch',
            'gym_bridge_host.launch.py'
        ])
    )

    # Add dummy input to the ego car (commented out)
    # dummy_agent_node = Node(
    #     package='f1tenth_gym_ros',
    #     executable='dummy_agent_node.py',
    #     name='dummy_agent',
    #     output='screen'
    # )

    return LaunchDescription([
        gym_bridge_host_launch,
        # dummy_agent_node,
    ])
