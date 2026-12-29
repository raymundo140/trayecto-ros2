# Copyright (c) 2026 Roberto Raymundo Gomez Vargas. MIT License.
"""Launch the Trayecto filter.

Arguments:
    params_file: Parameter file (default: the package's config/trayecto.yaml).
    use_sim_time: 'true' in simulation, so the node follows /clock.
    namespace: Namespace of the node and its topics, for several robots.
    rviz: 'true' to open RViz with the outputs of the filter.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    """Return the launch description with its arguments and the node."""
    share = get_package_share_directory('trayecto')
    use_sim_time = ParameterValue(
        LaunchConfiguration('use_sim_time'), value_type=bool)

    return LaunchDescription([
        DeclareLaunchArgument(
            'params_file',
            default_value=os.path.join(share, 'config', 'trayecto.yaml'),
            description='Trayecto parameter file'),
        DeclareLaunchArgument(
            'use_sim_time', default_value='false',
            description='Use the /clock topic (simulation)'),
        DeclareLaunchArgument(
            'namespace', default_value='',
            description='Namespace of the node and its topics'),
        DeclareLaunchArgument(
            'rviz', default_value='false', description='Open RViz'),
        Node(
            package='trayecto',
            executable='trayecto_node',
            name='trayecto',
            namespace=LaunchConfiguration('namespace'),
            output='screen',
            parameters=[LaunchConfiguration('params_file'),
                        {'use_sim_time': use_sim_time}],
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', os.path.join(share, 'rviz', 'trayecto.rviz')],
            parameters=[{'use_sim_time': use_sim_time}],
            condition=IfCondition(LaunchConfiguration('rviz')),
        ),
    ])
