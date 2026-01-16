 #!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
SVG MPPI Driver + F1TENTH Gym Simulation Launch File (Budapest Map)

This launch file integrates the MPPI controller with f1tenth_gym_ros,
using gym_bridge for simulation, similar to pure_pursuit_driver.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, Command
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory
import os
import yaml


def generate_launch_description():
    ld = LaunchDescription()
    
    # 패키지 경로 가져오기
    svg_mppi_share = get_package_share_directory('svg_mppi_driver')
    gym_ros_share = get_package_share_directory('f1tenth_gym_ros')
    mppi_controller_share = get_package_share_directory('mppi_controller')
    local_costmap_share = get_package_share_directory('local_costmap_generator')
    reference_sdf_share = get_package_share_directory('reference_sdf_generator')
    reference_waypoint_share = get_package_share_directory('reference_waypoint_loader')
    
    # Launch arguments
    use_rviz_arg = DeclareLaunchArgument(
        'use_rviz',
        default_value='true',
        description='Whether to launch RViz2'
    )
    
    # Reference waypoint CSV 파일 경로
    default_waypoint_csv = os.path.join(svg_mppi_share, 'racelines', 'Budapest_raceline_vehicleaware.csv')
    if not os.path.exists(default_waypoint_csv):
        default_waypoint_csv = ''
    
    reference_waypoint_csv_arg = DeclareLaunchArgument(
        'reference_waypoint_csv',
        default_value=default_waypoint_csv,
        description='Path to reference waypoint CSV file'
    )
    
    # F1TENTH Gym 시뮬레이션 설정 (Budapest 맵)
    sim_config = os.path.join(gym_ros_share, 'config', 'sim_budapest.yaml')
    
    # 설정 파일에서 맵 경로 읽기
    with open(sim_config, 'r') as f:
        config_dict = yaml.safe_load(f)
        map_path = config_dict['bridge']['ros__parameters']['map_path']
        gym_bridge_params = config_dict['bridge']['ros__parameters']
    
    rviz_config = os.path.join(gym_ros_share, 'launch', 'gym_bridge.rviz')
    
    # ============================================
    # 1. Gym Bridge 노드 (f1tenth_gym_ros)
    # ============================================
    gym_bridge_node = Node(
        package='f1tenth_gym_ros',
        executable='gym_bridge',
        name='gym_bridge',
        parameters=[gym_bridge_params],
        output='screen'
    )
    
    # ============================================
    # 2. Map Server 노드 (nav2_map_server)
    # ============================================
    # pure_pursuit_budapest_launch.py와 동일한 구조로 수정
    map_server_node = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',  # 노드 이름 명시 (lifecycle_manager가 찾을 수 있도록)
        parameters=[{
            'yaml_filename': map_path + '.yaml',
            'topic': 'map',
            'frame_id': 'map',
            'use_sim_time': True  # F1TENTH Gym 시뮬레이션은 시뮬레이션 시간 사용
        }],
        output='screen'
    )
    
    # ============================================
    # 3. Nav2 Lifecycle Manager
    # ============================================
    # pure_pursuit_budapest_launch.py와 동일한 구조로 수정
    nav_lifecycle_node = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_localization',  # pure_pursuit_budapest_launch.py와 동일
        output='screen',
        parameters=[{
            'use_sim_time': True,  # F1TENTH Gym 시뮬레이션은 시뮬레이션 시간 사용
            'autostart': True,
            'node_names': ['map_server']
        }]
    )
    
    # ============================================
    # 4. Robot State Publisher (Ego)
    # ============================================
    # pure_pursuit_budapest_launch.py와 동일한 구조로 수정
    ego_robot_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='ego_robot_state_publisher',
        parameters=[{
            'robot_description': Command([
                'xacro ', os.path.join(gym_ros_share, 'launch', 'ego_racecar.xacro')
            ])
        }],
        remappings=[('/robot_description', 'ego_robot_description')],
        output='screen'
    )
    
    # ============================================
    # 5. RViz2 노드
    # ============================================
    # pure_pursuit_budapest_launch.py와 동일한 구조로 수정
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz',  # pure_pursuit_budapest_launch.py와 동일
        arguments=['-d', rviz_config],
        output='screen',
        condition=IfCondition(LaunchConfiguration('use_rviz'))
    )
    
    # ============================================
    # 6. Local Costmap Generator
    # ============================================
    local_costmap_param_path = PathJoinSubstitution([
        FindPackageShare('local_costmap_generator'),
        'config', 'local_costmap_generator_simulation.yaml'
    ])
    
    local_costmap_node = Node(
        package='local_costmap_generator',
        executable='local_costmap_generator_node',
        name='local_costmap_generator',
        parameters=[local_costmap_param_path],
        output='screen'
    )
    
    # ============================================
    # 7. Reference Waypoint Loader
    # ============================================
    reference_waypoint_node = Node(
        package='reference_waypoint_loader',
        executable='reference_waypoint_loader_node',
        name='reference_waypoint_loader',
        output='screen',
        parameters=[{
            'reference_waypoint_csv': LaunchConfiguration('reference_waypoint_csv'),
            'reference_waypoint_topic': '/reference_waypoint',
            'reference_path_topic': '/reference_path',
            'reference_rviz_marker_topic': '/rviz_reference_marker',
            'reference_waypoint_frame_id': 'map',
            'reference_waypoint_x_column_label': 'x_m',
            'reference_waypoint_y_column_label': 'y_m',
            'reference_waypoint_v_column_label': 'v_mps',
            'reference_velocity_scale': 1.0,  # 속도 2배 증가 (0.5 → 1.0, 100% 스케일)
            'scaled_velocity_min': 2.0,  # 최소 속도 2배 증가 (1.0 → 2.0 m/s)
            'scaled_velocity_max': 6.0,  # 최대 속도 2배 증가 (3.0 → 6.0 m/s, reference_waypoint_loader에서 사용)
        }]
    )
    
    # ============================================
    # 8. Reference SDF Generator
    # ============================================
    reference_sdf_param_path = PathJoinSubstitution([
        FindPackageShare('reference_sdf_generator'),
        'config', 'reference_sdf_generator.yaml'
    ])
    
    reference_sdf_node = Node(
        package='reference_sdf_generator',
        executable='reference_sdf_generator_node',
        name='reference_sdf_generator',
        parameters=[reference_sdf_param_path],
        output='screen'
    )
    
    # ============================================
    # 9. MPPI Controller
    # ============================================
    mppi_controller_param_path = PathJoinSubstitution([
        FindPackageShare('mppi_controller'),
        'config', 'mppi_controller.yaml'
    ])
    
    mppi_controller_node = Node(
        package='mppi_controller',
        executable='mppi_controller_node',
        name='mppi_controller',
        remappings=[
            ('/odom', '/ego_racecar/odom'),
        ],
        parameters=[
            mppi_controller_param_path,
            {
                'is_simulation': True,
                'is_localize_less_mode': False,
            }
        ],
        output='screen'
    )
    
    # ============================================
    # 노드 추가 (순서 중요)
    # ============================================
    # pure_pursuit_budapest_launch.py와 동일한 순서로 수정
    # 1. map_server가 lifecycle_manager보다 먼저 시작되어야 함
    # 2. RViz2는 map_server가 활성화된 후 실행되어야 TRANSIENT_LOCAL 메시지를 받을 수 있음
    ld.add_action(use_rviz_arg)
    ld.add_action(reference_waypoint_csv_arg)
    
    # 기본 인프라 (pure_pursuit_budapest_launch.py와 동일한 순서)
    ld.add_action(gym_bridge_node)
    ld.add_action(map_server_node)  # map_server를 먼저 추가
    ld.add_action(nav_lifecycle_node)  # map_server를 활성화
    ld.add_action(ego_robot_publisher)
    # RViz2는 map_server가 활성화된 후 실행 (TRANSIENT_LOCAL 메시지를 받기 위해)
    rviz_timer = TimerAction(
        period=5.0,  # map_server 활성화 대기
        actions=[rviz_node]
    )
    ld.add_action(rviz_timer)
    
    # MPPI 관련 노드들 (시뮬레이터가 준비된 후 시작)
    ld.add_action(TimerAction(
        period=3.0,
        actions=[local_costmap_node]
    ))
    
    ld.add_action(TimerAction(
        period=5.0,
        actions=[reference_waypoint_node]
    ))
    
    ld.add_action(TimerAction(
        period=7.0,
        actions=[reference_sdf_node]
    ))
    
    ld.add_action(TimerAction(
        period=9.0,
        actions=[mppi_controller_node]
    ))
    
    return ld
