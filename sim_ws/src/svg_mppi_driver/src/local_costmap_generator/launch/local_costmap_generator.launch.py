from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import os

def generate_launch_description():
    param_path_arg = DeclareLaunchArgument(
        'param_path',
        default_value=os.path.join(os.path.dirname(__file__), '..', 'config', 'local_costmap_generator.yaml'),
        description='Path to local costmap generator parameter file'
    )
    
    local_costmap_generator_node = Node(
        package='local_costmap_generator',
        executable='local_costmap_generator_node',
        name='local_costmap_generator',
        output='screen',
        parameters=[LaunchConfiguration('param_path')]
    )
    
    return LaunchDescription([
        param_path_arg,
        local_costmap_generator_node,
    ])
