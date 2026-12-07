"""Mapeamento do galpao com slam_toolbox + Nav2 (pratica de SLAM).

1. Em challenge.yaml use simulation.mapping_mode: true e rode o arena.
2. ros2 launch warehouse_robot mapping.launch.py
3. ros2 run warehouse_robot explore        (ou dirija com teleop)
4. ros2 run nav2_map_server map_saver_cli -f ~/robotica_ws/src/warehouse_robot/maps/warehouse
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    pkg = get_package_share_directory('warehouse_robot')
    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('noise', default_value='true'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(pkg, 'launch', 'robot.launch.py')),
            launch_arguments={'noise': LaunchConfiguration('noise')}.items()),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(pkg, 'launch', 'navigation.launch.py')),
            launch_arguments={'slam': 'true', 'rviz': LaunchConfiguration('rviz')}.items()),
    ])
