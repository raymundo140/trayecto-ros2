# Copyright (c) 2026 Roberto Raymundo Gomez Vargas. MIT License.
"""Try the framework without a robot: simulated people, LiDAR and odometry.

Arguments:
    scenario: Scenario of the benchmark, for example groups, tour, cart,
        together:0.5, crowd:10 or jump:0.5 (see docs/EXPERIMENTS.md).
    rays: Rays per scan of the simulated LiDAR.
    rviz: 'false' to run without RViz.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    """Return the simulator and the filter."""
    filter_launch = os.path.join(
        get_package_share_directory('trayecto'), 'launch', 'trayecto.launch.py')

    return LaunchDescription([
        DeclareLaunchArgument(
            'scenario', default_value='groups',
            description='Scenario of the benchmark'),
        DeclareLaunchArgument(
            'rays', default_value='1440', description='Rays per scan'),
        DeclareLaunchArgument(
            'rviz', default_value='true', description='Open RViz'),
        Node(
            package='trayecto_benchmark',
            executable='sim_node',
            name='trayecto_sim',
            output='screen',
            parameters=[{
                'scenario': ParameterValue(
                    LaunchConfiguration('scenario'), value_type=str),
                'rays': ParameterValue(
                    LaunchConfiguration('rays'), value_type=int),
            }],
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(filter_launch),
            launch_arguments={'rviz': LaunchConfiguration('rviz')}.items(),
        ),
    ])
