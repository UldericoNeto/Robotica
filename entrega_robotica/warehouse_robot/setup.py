from glob import glob
from setuptools import setup

package_name = 'warehouse_robot'

setup(
    name=package_name,
    version='1.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/' + package_name + '/urdf', glob('urdf/*')),
        ('share/' + package_name + '/config', glob('config/*')),
        ('share/' + package_name + '/maps', glob('maps/*')),
        ('share/' + package_name + '/rviz', glob('rviz/*')),
        ('share/' + package_name + '/worlds', glob('worlds/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='grupo',
    maintainer_email='grupo@example.com',
    description='Robo diferencial com ruido, SLAM e Nav2 para o desafio do galpao',
    license='MIT',
    entry_points={
        'console_scripts': [
            'odom_noise = warehouse_robot.odom_noise:main',
            'cmd_vel_noise = warehouse_robot.cmd_vel_noise:main',
            'explore = warehouse_robot.explore:main',
            'reactive_mapper = warehouse_robot.reactive_mapper:main',
        ],
    },
)
