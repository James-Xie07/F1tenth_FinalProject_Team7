"""Real car: detector + controller (two nodes).  Start the RealSense (align_depth.enable:=true), the LiDAR, the map
server, the particle filter and the VESC / teleop stack first.

    ros2 launch ball_dribble car.launch.py                                     # original controller (no obstacles)
    ros2 launch ball_dribble car.launch.py obstacles:=true obstacle_file:=/abs/path/obstacles.yaml   # obstacles you placed
    ros2 launch ball_dribble car.launch.py obstacles:=true lidar_obstacles:=true                   # found by the LiDAR
    ros2 launch ball_dribble car.launch.py obstacles:=true lidar_obstacles:=true params:=car_fast.yaml   # > 0.5 m/s
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch_ros.actions import Node


def _nodes(context):
    share = get_package_share_directory('ball_dribble')
    cfg = os.path.join(share, 'config', 'ball.yaml')
    push_params = [cfg]
    nodes = [Node(package='ball_dribble', executable='ball_detector_node', output='screen', parameters=[cfg])]
    if context.launch_configurations['obstacles'].lower() in ('true', '1', 'yes'):
        push_params.append(os.path.join(share, 'config', 'car_obstacles.yaml'))
        f = context.launch_configurations['obstacle_file']
        if f:
            push_params.append({'obstacle_file': f})
        if context.launch_configurations['lidar_obstacles'].lower() in ('true', '1', 'yes'):
            push_params.append({'obstacle_topic': '/lidar_obstacles'})
            nodes.append(Node(package='ball_dribble', executable='lidar_obstacle_node', output='screen', parameters=[cfg]))
    extra = context.launch_configurations.get('params', '')
    if extra:                                                   # e.g. config/car_fast.yaml (overrides, loaded last)
        push_params.append(extra if os.path.isabs(extra) else os.path.join(share, 'config', extra))
    nodes.append(Node(package='ball_dribble', executable='ball_push_node', output='screen', parameters=push_params))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('obstacles', default_value='false', description='obstacle-aware dribbling (car_obstacles.yaml)'),
        DeclareLaunchArgument('lidar_obstacles', default_value='false',
                              description='detect obstacles with the LiDAR (lidar_obstacle_node -> /lidar_obstacles)'),
        DeclareLaunchArgument('params', default_value='',
                              description='extra ball_push_node parameter file loaded last, e.g. car_fast.yaml'),
        DeclareLaunchArgument('obstacle_file', default_value='',
                              description='YAML/JSON list of obstacles in the map frame (see ros_obstacles.load_obstacles)'),
        OpaqueFunction(function=_nodes),
    ])
