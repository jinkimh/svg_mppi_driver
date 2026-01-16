from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
import os

def generate_launch_description():
    # Declare launch arguments
    from launch_ros.substitutions import FindPackageShare
    mppi_param_path_arg = DeclareLaunchArgument(
        'mppi_param_path',
        default_value=PathJoinSubstitution([
            FindPackageShare('mppi_controller'),
            'config', 'mppi_controller.yaml'
        ]),
        description='Path to MPPI controller parameter file'
    )
    
    is_simulation_arg = DeclareLaunchArgument(
        'is_simulation',
        default_value='false',
        description='Whether running in simulation mode'
    )
    
    is_localize_less_mode_arg = DeclareLaunchArgument(
        'is_localize_less_mode',
        default_value='false',
        description='Whether running in localize-less mode'
    )
    
    # Create node
    # Use ExecuteProcess with direct path to avoid libexec directory error
    from launch.actions import ExecuteProcess
    from ament_index_python.packages import get_package_prefix
    import os
    
    mppi_pkg_prefix = get_package_prefix('mppi_controller')
    mppi_executable_path = os.path.join(mppi_pkg_prefix, 'bin', 'mppi_controller_node')
    mppi_param_file = PathJoinSubstitution([
        FindPackageShare('mppi_controller'),
        'config', 'mppi_controller.yaml'
    ])
    
    # Convert LaunchConfiguration to string for ExecuteProcess
    # We'll use a Python function to get the actual parameter values
    def get_param_path(context):
        param_path = context.launch_configurations.get('mppi_param_path', None)
        if param_path is None:
            from ament_index_python.packages import get_package_share_directory
            param_path = os.path.join(get_package_share_directory('mppi_controller'), 'config', 'mppi_controller.yaml')
        return param_path
    
    # Load parameters from YAML file and merge with node parameters
    # ROS 2 requires parameters to be passed as a dictionary
    # We'll load the YAML file and merge it with the node-specific parameters
    from rclpy.parameter import Parameter
    import yaml
    
    def load_yaml_params(context):
        """Load parameters from YAML file"""
        param_file = context.launch_configurations.get('mppi_param_path', None)
        if param_file is None:
            from ament_index_python.packages import get_package_share_directory
            param_file = os.path.join(get_package_share_directory('mppi_controller'), 'config', 'mppi_controller.yaml')
        
        params = {}
        try:
            with open(param_file, 'r') as f:
                yaml_content = yaml.safe_load(f)
                # Handle ROS 2 format (/**/ros__parameters) or ROS 1 format
                if yaml_content and '/**' in yaml_content and 'ros__parameters' in yaml_content['/**']:
                    params = yaml_content['/**']['ros__parameters']
                elif yaml_content:
                    params = yaml_content
        except Exception as e:
            print(f"Warning: Could not load YAML file {param_file}: {e}")
        
        # Add node-specific parameters
        params['is_simulation'] = context.launch_configurations.get('is_simulation', 'false') == 'true'
        params['is_localize_less_mode'] = context.launch_configurations.get('is_localize_less_mode', 'false') == 'true'
        
        return params
    
    # For now, use the YAML file path directly and let the node load it
    # The node should handle ROS 1 format YAML files
    mppi_controller_node = Node(
        package='mppi_controller',
        executable='mppi_controller_node',
        name='mppi_controller',
        output='screen',
        parameters=[
            LaunchConfiguration('mppi_param_path'),
            {
                'is_simulation': LaunchConfiguration('is_simulation'),
                'is_localize_less_mode': LaunchConfiguration('is_localize_less_mode'),
            }
        ]
    )
    
    return LaunchDescription([
        mppi_param_path_arg,
        is_simulation_arg,
        is_localize_less_mode_arg,
        mppi_controller_node,
    ])
