from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # Declare launch arguments
    trial_num_arg = DeclareLaunchArgument(
        'trial_num',
        default_value='100',
        description='Number of trials'
    )

    log_dir_arg = DeclareLaunchArgument(
        'log_dir',
        default_value=PathJoinSubstitution([
            FindPackageShare('eval_local_planner'),
            'log'
        ]),
        description='Directory to save evaluation logs'
    )

    eval_name_arg = DeclareLaunchArgument(
        'eval_name',
        default_value='unknown',
        description='Evaluation name'
    )

    # Eval node
    eval_node = Node(
        package='eval_local_planner',
        executable='eval.py',
        name='eval',
        output='screen',
        parameters=[{
            'eval.trial_num': LaunchConfiguration('trial_num'),
            'eval.log_dir': LaunchConfiguration('log_dir'),
            'eval.eval_name': LaunchConfiguration('eval_name'),
        }]
    )

    return LaunchDescription([
        trial_num_arg,
        log_dir_arg,
        eval_name_arg,
        eval_node,
    ])
