from glob import glob
from setuptools import find_packages, setup

package_name = 'ball_dribble'
setup(
    name=package_name, version='0.1.0', packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/paths', glob('paths/*')),
        ('share/' + package_name + '/maps', glob('maps/*')),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'], zip_safe=True,
    entry_points={'console_scripts': [
        'ball_push_node = ball_dribble.ball_push_node:main',
        'ball_detector_node = ball_dribble.ball_detector_node:main',
        'ball_sim_node = ball_dribble.ball_sim_node:main',
        'ball_viz_node = ball_dribble.ball_viz_node:main',
        'lidar_obstacle_node = ball_dribble.lidar_obstacle_node:main',
    ]},
)
