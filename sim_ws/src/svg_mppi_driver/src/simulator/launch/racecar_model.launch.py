from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
import os


def generate_launch_description():
    # Declare launch arguments
    ego_racecar_xacro_arg = DeclareLaunchArgument(
        'ego_racecar_xacro',
        default_value=PathJoinSubstitution([
            FindPackageShare('f1tenth_gym_ros'),
            'ego_racecar.xacro'
        ]),
        description='Path to ego racecar xacro file'
    )

    opp_racecar_xacro_arg = DeclareLaunchArgument(
        'opp_racecar_xacro',
        default_value=PathJoinSubstitution([
            FindPackageShare('f1tenth_gym_ros'),
            'opp_racecar.xacro'
        ]),
        description='Path to opponent racecar xacro file'
    )

    # Group for ego racecar
    # Note: xacro processing - using Command to process xacro files
    ego_racecar_group = GroupAction([
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            namespace='ego_racecar',
            parameters=[{
                'robot_description': ParameterValue(
                    Command(['xacro ', LaunchConfiguration('ego_racecar_xacro')]),
                    value_type=str
                ),
                'frame_prefix': 'ego_racecar/'
            }],
            output='screen'
        )
    ])

    # Group for opponent racecar
    opp_racecar_group = GroupAction([
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            namespace='opp_racecar',
            parameters=[{
                'robot_description': ParameterValue(
                    Command(['xacro ', LaunchConfiguration('opp_racecar_xacro')]),
                    value_type=str
                ),
                'frame_prefix': 'opp_racecar/'
            }],
            output='screen'
        )
    ])

    return LaunchDescription([
        ego_racecar_xacro_arg,
        opp_racecar_xacro_arg,
        ego_racecar_group,
        opp_racecar_group,
    ])
