from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    reference_waypoint_loader_node = Node(
        package='reference_waypoint_loader',
        executable='reference_waypoint_loader_node',
        name='reference_waypoint_loader',
        output='screen',
        parameters=[{
            'reference_waypoint_topic': '/reference_waypoint',
            'reference_path_topic': '/reference_path',
            'reference_rviz_marker_topic': '/rviz_reference_marker',
            'reference_waypoint_frame_id': 'map',
            'reference_waypoint_x_column_label': 'opt_x',
            'reference_waypoint_y_column_label': 'opt_y',
            'reference_waypoint_v_column_label': 'ref_v',
            'reference_velocity_scale': 1.0,
            'reference_velocity_min': 0.8,
            'reference_velocity_max': 10.0,
        }]
    )
    
    return LaunchDescription([
        reference_waypoint_loader_node,
    ])
