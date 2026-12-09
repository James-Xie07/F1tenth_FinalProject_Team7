"""Real car: detector + controller (two nodes).  Start the RealSense (align_depth.enable:=true), the LiDAR, the map
server, the particle filter and the VESC / teleop stack first.

    ros2 launch ball_dribble car.launch.py                                     # original controller (no obstacles)
    ros2 launch ball_dribble car.launch.py obstacles:=true obstacle_file:=/abs/path/obstacles.yaml   # obstacles you placed
    ros2 launch ball_dribble car.launch.py obstacles:=true lidar_obstacles:=true                   # found by the LiDAR
    ros2 launch ball_dribble car.launch.py obstacles:=true lidar_obstacles:=true params:=car_fast.yaml   # > 0.5 m/s

camera_tf:=true (default) also publishes the static transform base_link -> camera_link from the detector's mount values
(cam_x/y/z/pitch/roll in config/ball.yaml), so Foxglove / RViz can place the camera topics (camera_*_optical_frame) on the
map.  base_link = the rear axle (f1tenth_stack; the LiDAR is at +0.275 m).  The RealSense driver publishes camera_link ->
camera_color_frame itself; on a D435 the colour lens sits ~1.5 cm to the RIGHT of camera_link (`color_offset_y`), so
camera_link = RGB lens + 0.015 m to the left.  Set camera_tf:=false if your stack already publishes this transform.
"""
import math
import os

import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch_ros.actions import Node


def _nodes(context):
    share = get_package_share_directory('ball_dribble')
    cfg = os.path.join(share, 'config', 'ball.yaml')
    push_params = [cfg]
    nodes = [Node(package='ball_dribble', executable='ball_detector_node', output='screen', parameters=[cfg])]
    lc = context.launch_configurations
    if lc['camera_tf'].lower() in ('true', '1', 'yes'):
        m = yaml.safe_load(open(cfg))['ball_detector_node']['ros__parameters']
        pitch = math.radians(float(m.get('cam_pitch_deg', 19.0)))
        roll = math.radians(float(m.get('cam_roll_deg', 0.0)))     # positive: the camera's left side up
        dy = float(lc['color_offset_y'])                       # camera_link is this far LEFT of the RGB lens
        # tilt: a positive rotation about +y turns +x (forward) down; the lens -> camera_link shift is sideways (y) only
        nodes.append(Node(package='tf2_ros', executable='static_transform_publisher', name='camera_mount_tf', arguments=[
            '--x', str(float(m['cam_x'])), '--y', str(float(m['cam_y']) + dy), '--z', str(float(m['cam_z'])),
            '--yaw', '0', '--pitch', str(pitch), '--roll', str(roll),
            '--frame-id', lc['base_frame'], '--child-frame-id', lc['camera_frame']]))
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
        DeclareLaunchArgument('camera_tf', default_value='true',
                              description='publish base_link -> camera_link from cam_x/y/z/pitch/roll (config/ball.yaml)'),
        DeclareLaunchArgument('base_frame', default_value='base_link', description='car frame at the rear axle'),
        DeclareLaunchArgument('camera_frame', default_value='camera_link', description='RealSense root frame'),
        DeclareLaunchArgument('color_offset_y', default_value='0.015',
                              description='camera_link is this far left of the RGB lens [m] (D435 ~0.015)'),
        OpaqueFunction(function=_nodes),
    ])
