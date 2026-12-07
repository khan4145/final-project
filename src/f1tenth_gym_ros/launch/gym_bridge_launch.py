# MIT License
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory
import os
import yaml


def generate_launch_description():
    share = get_package_share_directory('f1tenth_gym_ros')
    controllers_share = get_package_share_directory('controllers')
    config = os.path.join(share, 'config', 'sim.yaml')
    with open(config, 'r') as f:
        cfg = yaml.safe_load(f)['bridge']['ros__parameters']

    speedup_arg = DeclareLaunchArgument('sim_speedup', default_value='1.0')
    speedup = LaunchConfiguration('sim_speedup')
    bridge = Node(
        package='f1tenth_gym_ros', executable='gym_bridge', name='bridge', output='screen',
        parameters=[config, {'sim_speedup': ParameterValue(speedup, value_type=float)}])

    rviz = Node(package='rviz2', executable='rviz2', name='rviz',
        arguments=['-d', os.path.join(share, 'launch', 'gym_bridge.rviz')])
    map_server = Node(package='nav2_map_server', executable='map_server', name='map_server',
        parameters=[{'yaml_filename': cfg['map_path'] + '.yaml', 'topic': 'map',
                     'frame_id': 'map', 'use_sim_time': True}], output='screen')
    lifecycle = Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
        name='lifecycle_manager_localization', output='screen',
        parameters=[{'use_sim_time': True, 'autostart': True, 'node_names': ['map_server']}])

    names = ['ego_racecar', 'opp_racecar', 'car3_racecar', 'car4_racecar']
    xacros = ['ego_racecar.xacro', 'opp_racecar.xacro', 'car3_racecar.xacro', 'car4_racecar.xacro']
    robot_nodes = []
    for name, xacro in zip(names, xacros):
        robot_nodes.append(Node(package='robot_state_publisher', executable='robot_state_publisher',
            name=f'{name}_state_publisher', output='screen',
            parameters=[{'robot_description': Command(['xacro ', os.path.join(share, 'launch', xacro)])}],
            remappings=[('/robot_description', f'/{name}/robot_description')]))

    primary = Node(package='controllers', executable='ego_fast_gap_node', name='primary_fast_controller',
        output='screen', parameters=[{'max_speed': 4.5, 'min_speed': 1.2}])

    normal_nodes = []
    for name, scan, drive in [
        ('opp_racecar', '/opp_scan', '/opp_drive'),
        ('car3_racecar', '/car3_scan', '/car3_drive'),
        ('car4_racecar', '/car4_scan', '/car4_drive')]:
        normal_nodes.append(Node(package='controllers', executable='multi_agent_normal_driver_node',
            name=f'{name}_normal_controller', output='screen', parameters=[{
                'odom_topic': f'/{name}/odom', 'scan_topic': scan, 'drive_topic': drive,
                'frame_id': f'{name}/base_link', 'straight_speed': 2.2,
                'corner_speed': 1.8, 'lookahead': 1.5,
            }]))

    lap_timer = Node(package='controllers', executable='lap_timer_node', name='primary_lap_timer',
        output='screen', parameters=[{'target_laps': 10, 'finish_radius': 2.5,
            'minimum_lap_distance': 300.0, 'max_lap_time': 240.0,
            'results_file': '/home/khan/F1Tenth-Repository/final_exam/lap_results_4cars.txt'}])

    return LaunchDescription([speedup_arg, rviz, bridge, map_server, lifecycle] + robot_nodes +
                             [primary] + normal_nodes + [lap_timer])
