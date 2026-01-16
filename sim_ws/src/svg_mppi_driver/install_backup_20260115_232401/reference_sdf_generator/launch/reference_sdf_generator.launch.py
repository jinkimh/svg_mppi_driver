from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import os

def generate_launch_description():
    param_path_arg = DeclareLaunchArgument(
        'param_path',
        default_value=os.path.join(os.path.dirname(__file__), '..', 'config', 'reference_sdf_generator.yaml'),
        description='Path to reference SDF generator parameter file'
    )
    
    reference_sdf_generator_node = Node(
        package='reference_sdf_generator',
        executable='reference_sdf_generator_node',
        name='reference_sdf_generator',
        output='screen',
        parameters=[LaunchConfiguration('param_path')]
    )
    
    return LaunchDescription([
        param_path_arg,
        reference_sdf_generator_node,
    ])
