"""Spawna o warehouse_bot no Gazebo ja aberto pelo arena.launch.py.

Sobe: robot_state_publisher, spawn_entity, odom_noise e cmd_vel_noise.
O nome do modelo no Gazebo e lido de warehouse_task_challenge/config/challenge.yaml
(challenge.robot_name), para que o avaliador encontre o robo sem configuracao dupla.
"""
import os

import xacro
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _challenge_robot_name():
    try:
        share = get_package_share_directory('warehouse_task_challenge')
        with open(os.path.join(share, 'config', 'challenge.yaml'), encoding='utf-8') as f:
            return str(yaml.safe_load(f)['challenge']['robot_name'])
    except Exception:
        return 'warehouse_bot'


def _setup(context):
    pkg = get_package_share_directory('warehouse_robot')
    robot_description = xacro.process_file(
        os.path.join(pkg, 'urdf', 'warehouse_bot.urdf.xacro')).toxml()
    noise = LaunchConfiguration('noise').perform(context).lower() in ('1', 'true', 'yes')
    name = LaunchConfiguration('robot_name').perform(context) or _challenge_robot_name()
    x = LaunchConfiguration('x').perform(context)
    y = LaunchConfiguration('y').perform(context)
    yaw = LaunchConfiguration('yaw').perform(context)

    return [
        Node(package='robot_state_publisher', executable='robot_state_publisher', output='screen',
             parameters=[{'robot_description': robot_description, 'use_sim_time': True}]),
        Node(package='gazebo_ros', executable='spawn_entity.py', output='screen',
             arguments=['-entity', name, '-topic', 'robot_description',
                        '-x', x, '-y', y, '-z', '0.02', '-Y', yaw]),
        Node(package='warehouse_robot', executable='odom_noise', output='screen',
             parameters=[{'use_sim_time': True, 'enabled': noise}]),
        Node(package='warehouse_robot', executable='cmd_vel_noise', output='screen',
             parameters=[{'use_sim_time': True, 'enabled': noise}]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robot_name', default_value='',
                              description='Nome do modelo no Gazebo (vazio = challenge.yaml)'),
        DeclareLaunchArgument('noise', default_value='true',
                              description='Ruido na odometria e na atuacao'),
        # Spawn em HOME (0,0) com yaw 0: o frame map coincide com o frame world
        DeclareLaunchArgument('x', default_value='0.0'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        OpaqueFunction(function=_setup),
    ])
