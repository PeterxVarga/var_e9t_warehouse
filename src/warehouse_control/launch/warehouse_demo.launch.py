"""Launch the existing warehouse simulation, IMU feedback, and mission in one session.

Uses an ideal simulated IMU; LiDAR-driven closures are opt-in.
"""

import json

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def _included_launch(package, filename, arguments):
    source = PythonLaunchDescriptionSource(PathJoinSubstitution([
        FindPackageShare(package), 'launch', filename,
    ]))
    return IncludeLaunchDescription(source, launch_arguments=arguments.items())


def _mission_node(context):
    raw = LaunchConfiguration('pickup_nodes').perform(context)
    try:
        pickups = json.loads(raw)
    except json.JSONDecodeError as exc:
        raise ValueError('pickup_nodes must be a JSON string array') from exc
    if not isinstance(pickups, list) or any(type(node) is not str for node in pickups):
        raise ValueError('pickup_nodes must be a JSON string array')
    strategy = LaunchConfiguration('strategy').perform(context)
    if strategy not in ('fifo', 'nn', 'nn-2opt'):
        raise ValueError('strategy must be fifo, nn, or nn-2opt')
    return [Node(
        package='warehouse_control',
        executable='mission_controller',
        name='mission_controller',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'pickup_nodes': pickups,
            'strategy': strategy,
            'autonomous_obstacles': IfCondition(LaunchConfiguration('lidar')).evaluate(context),
        }],
        remappings=[('/warehouse/odom', '/warehouse/imu_odom')],
    )]


def _rviz_node(context):
    if not IfCondition(LaunchConfiguration('rviz')).evaluate(context):
        return []
    config = ('mission_plans_lidar.rviz'
              if IfCondition(LaunchConfiguration('lidar')).evaluate(context)
              else 'mission_plans.rviz')
    return [Node(package='rviz2', executable='rviz2', output='screen',
                 arguments=['-d', PathJoinSubstitution([
                     FindPackageShare('warehouse_control'), 'rviz', config])])]


def generate_launch_description():
    """Compose simulation, IMU feedback, mission control and optional RViz from launch arguments."""
    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='true',
                              description='Run Gazebo without its GUI.'),
        DeclareLaunchArgument('rviz', default_value='false',
                              description='Show the existing RViz mission-plan view.'),
        DeclareLaunchArgument('startup_timeout', default_value='30.0',
                              description='Estimator startup deadline in wall seconds.'),
        DeclareLaunchArgument('strategy', default_value='fifo',
                              description='Mission pickup order: fifo, nn, nn-2opt.'),
        DeclareLaunchArgument('pickup_nodes',
                              default_value='["r1c0","r1c0","r0c0"]',
                              description='JSON string array of original pickup requests.'),
        DeclareLaunchArgument('lidar', default_value='false'),
        DeclareLaunchArgument('obstacle_case', default_value='none'),
        OpaqueFunction(function=_mission_node),
        _included_launch('warehouse_sim', 'simulation.launch.py', {
            'headless': LaunchConfiguration('headless'),
            'lidar': LaunchConfiguration('lidar'),
            'obstacle_case': LaunchConfiguration('obstacle_case'),
        }),
        _included_launch('warehouse_control', 'heading_odometry.launch.py', {
            'startup_timeout': LaunchConfiguration('startup_timeout'),
        }),
        OpaqueFunction(function=_rviz_node),
    ])
