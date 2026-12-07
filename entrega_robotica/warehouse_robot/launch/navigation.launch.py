"""Nav2 para o warehouse_bot.

Modos:
  slam:=false (padrao) -> map_server + AMCL com o mapa salvo em maps/warehouse.yaml
  slam:=true           -> slam_toolbox + Nav2 (usado na exploracao/mapeamento)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('warehouse_robot')
    nav2_bringup = get_package_share_directory('nav2_bringup')
    slam = LaunchConfiguration('slam')
    return LaunchDescription([
        DeclareLaunchArgument('slam', default_value='false'),
        DeclareLaunchArgument('map', default_value=os.path.join(pkg, 'maps', 'warehouse.yaml')),
        DeclareLaunchArgument('params_file', default_value=os.path.join(pkg, 'config', 'nav2_params.yaml')),
        DeclareLaunchArgument('rviz', default_value='true'),

        # Localizacao (map_server + AMCL) quando ja existe mapa
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(nav2_bringup, 'launch', 'localization_launch.py')),
            launch_arguments={'map': LaunchConfiguration('map'), 'use_sim_time': 'true',
                              'params_file': LaunchConfiguration('params_file')}.items(),
            condition=UnlessCondition(slam)),
        # SLAM online (mapeamento)
        Node(package='slam_toolbox', executable='async_slam_toolbox_node', name='slam_toolbox',
             output='screen', condition=IfCondition(slam),
             parameters=[os.path.join(pkg, 'config', 'slam_toolbox.yaml'), {'use_sim_time': True}]),
        # Planejador, controlador, BT navigator, recoveries...
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(nav2_bringup, 'launch', 'navigation_launch.py')),
            launch_arguments={'use_sim_time': 'true',
                              'params_file': LaunchConfiguration('params_file')}.items()),
        Node(package='rviz2', executable='rviz2', output='screen',
             arguments=['-d', os.path.join(pkg, 'rviz', 'warehouse_bot.rviz')],
             parameters=[{'use_sim_time': True}],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
