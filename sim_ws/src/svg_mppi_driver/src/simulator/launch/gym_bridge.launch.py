from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch_ros.parameter_descriptions import ParameterValue
from launch.substitutions import Command
import os

# Helper function to get CSV path at launch file load time
def get_ego_ref_waypoint_csv_path():
    """Get absolute path to ego_ref_waypoint.csv"""
    try:
        from ament_index_python.packages import get_package_share_directory
        f1tenth_gym_ros_share = get_package_share_directory('f1tenth_gym_ros')
    except:
        # Fallback: use workspace-relative path
        workspace_root = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(__file__))))
        f1tenth_gym_ros_share = os.path.join(workspace_root, 'install', 'f1tenth_gym_ros', 'share', 'f1tenth_gym_ros')
    return os.path.join(f1tenth_gym_ros_share, 'maps', 'ego_ref_waypoint.csv')


def generate_launch_description():
    # Declare launch arguments
    map_arg = DeclareLaunchArgument(
        'map',
        default_value=PathJoinSubstitution([
            FindPackageShare('f1tenth_gym_ros'),
            'maps',
            'map.yaml'
        ]),
        description='Path to map file'
    )

    num_static_obstacles_arg = DeclareLaunchArgument(
        'num_static_obstacles',
        default_value='5',
        description='Number of static obstacles'
    )

    use_rviz_arg = DeclareLaunchArgument(
        'use_rviz',
        default_value='true',
        description='Whether to launch RViz2'
    )

    # Load parameters from yaml file
    params_file = PathJoinSubstitution([
        FindPackageShare('f1tenth_gym_ros'),
        'params.yaml'
    ])

    # Map server node (맵 토픽 발행)
    # nav2_map_server lifecycle 노드 - 자동으로 활성화
    from launch_ros.actions import LifecycleNode
    map_server_node = LifecycleNode(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        namespace='',
        output='screen',
        parameters=[{
            'yaml_filename': LaunchConfiguration('map'),
            'use_sim_time': False
        }]
    )
    
    # Map server lifecycle 활성화
    # nav2_map_server는 lifecycle 노드이므로 자동으로 활성화되지 않음
    # LifecycleNode를 사용하되, 자동 활성화를 위해 lifecycle_manager를 사용하거나
    # 수동으로 configure/activate 명령을 실행해야 함
    from launch.actions import ExecuteProcess, TimerAction
    from launch.conditions import IfCondition
    
    # 맵 서버 configure (맵 서버가 시작된 후)
    map_server_configure = ExecuteProcess(
        cmd=['ros2', 'lifecycle', 'set', '/map_server', 'configure'],
        output='screen',
        shell=True
    )
    
    # 맵 서버 activate (configure 후)
    map_server_activate = ExecuteProcess(
        cmd=['ros2', 'lifecycle', 'set', '/map_server', 'activate'],
        output='screen',
        shell=True
    )
    
    # 맵 서버 활성화를 지연 실행 (맵 서버가 시작된 후)
    map_server_configure_delayed = TimerAction(
        period=2.0,
        actions=[map_server_configure]
    )
    map_server_activate_delayed = TimerAction(
        period=3.0,
        actions=[map_server_activate]
    )

    # Launch robot model
    racecar_model_launch = IncludeLaunchDescription(
        PathJoinSubstitution([
            FindPackageShare('f1tenth_gym_ros'),
            'launch',
            'racecar_model.launch.py'
        ])
    )

    # Gym bridge node
    gym_bridge_node = Node(
        package='f1tenth_gym_ros',
        executable='gym_bridge.py',
        name='gym_bridge',
        output='screen',
        parameters=[
            params_file,
            {
                'map_path': LaunchConfiguration('map'),
                'num_static_obstacles': LaunchConfiguration('num_static_obstacles'),
                'seed': 42,
                'ego_initial_x': 0.0,
                'ego_initial_y': 0.0,
                'ego_initial_theta': 0.0,
                'opp_initial_x': -2.0,
                'opp_initial_y': -1.0,
                'opp_initial_theta': 0.0,
            }
        ]
    )

    # RViz2 node (설정 파일 없이 실행 - 사용자가 직접 설정)
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        # 설정 파일은 호환성 문제로 제거 - 사용자가 직접 설정하도록 함
        condition=IfCondition(LaunchConfiguration('use_rviz'))
    )

    # MPPI controller and related nodes
    # Local costmap generator
    local_costmap_generator_launch = IncludeLaunchDescription(
        PathJoinSubstitution([
            FindPackageShare('local_costmap_generator'),
            'launch', 'local_costmap_generator.launch.py'
        ])
    )

    # Reference waypoint loader
    # Get absolute path to CSV file using helper function
    ego_ref_waypoint_csv_path = get_ego_ref_waypoint_csv_path()
    
    reference_waypoint_loader_node = Node(
        package='reference_waypoint_loader',
        executable='reference_waypoint_loader_node',
        name='reference_waypoint_loader',
        output='screen',
        parameters=[{
            'reference_waypoint_csv': ego_ref_waypoint_csv_path,
            'reference_waypoint_topic': '/reference_waypoint',
            'reference_path_topic': '/reference_path',
            'reference_waypoint_frame_id': 'map',
            'reference_waypoint_x_column_label': 'opt_x',
            'reference_waypoint_y_column_label': 'opt_y',
            'reference_waypoint_v_column_label': 'ref_v',
        }]
    )

    # Reference SDF generator
    reference_sdf_generator_launch = IncludeLaunchDescription(
        PathJoinSubstitution([
            FindPackageShare('reference_sdf_generator'),
            'launch', 'reference_sdf_generator.launch.py'
        ])
    )

    # MPPI controller
    mppi_controller_launch = IncludeLaunchDescription(
        PathJoinSubstitution([
            FindPackageShare('mppi_controller'),
            'launch', 'mppi_controller.launch.py'
        ]),
        launch_arguments={
            'is_simulation': 'true',
            'is_localize_less_mode': 'false',
        }.items()
    )

    return LaunchDescription([
        map_arg,
        num_static_obstacles_arg,
        use_rviz_arg,
        map_server_node,
        map_server_configure_delayed,
        map_server_activate_delayed,
        racecar_model_launch,
        gym_bridge_node,
        rviz_node,
        # MPPI related nodes (delayed start to ensure simulator is ready)
        TimerAction(
            period=5.0,
            actions=[local_costmap_generator_launch]
        ),
        TimerAction(
            period=7.0,
            actions=[reference_waypoint_loader_node]
        ),
        TimerAction(
            period=9.0,
            actions=[reference_sdf_generator_launch]
        ),
        TimerAction(
            period=12.0,
            actions=[mppi_controller_launch]
        ),
    ])
