"""Bringup completo da equipe (rodar depois do arena.launch.py do professor):

  robo (spawn + ruido) -> Nav2 com AMCL no mapa salvo -> arvore da missao.

  ros2 launch warehouse_mission mission.launch.py
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    robot_pkg = get_package_share_directory('warehouse_robot')
    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('noise', default_value='true'),
        DeclareLaunchArgument('mission_delay', default_value='12.0',
                              description='Segundos ate iniciar a arvore (Nav2 subindo)'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(robot_pkg, 'launch', 'robot.launch.py')),
            launch_arguments={'noise': LaunchConfiguration('noise')}.items()),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(robot_pkg, 'launch', 'navigation.launch.py')),
            launch_arguments={'slam': 'false', 'rviz': LaunchConfiguration('rviz')}.items()),
        TimerAction(period=LaunchConfiguration('mission_delay'), actions=[
            Node(package='warehouse_mission', executable='mission_bt', output='screen',
                 parameters=[{'use_sim_time': True}]),
        ]),
    ])
