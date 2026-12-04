"""Obstacle-aware dribbling in the ROS simulator: f1tenth_gym_ros + ball_sim_node (ball, camera, obstacles) + ball_push_node.

    ros2 launch ball_dribble sim_obstacles.launch.py scenario:=/abs/path/levine2nd_level2_s0.json
    ros2 launch /path/to/ball_dribble/launch/sim_obstacles.launch.py scenario:=...     (from the source tree, no rebuild)

The scenario is a JSON written by ball_dribble/scenarios.py (e.g. results/<run>/scenarios/*.json, or
`python3 -c "from ball_dribble.scenarios import generate; generate(2, 0).save('s.json')"`).  It gives the car's start pose
(passed to the gym), the ball position, the target and the obstacles.  The gym itself does not know the obstacles: the
ball_sim_node models them (ball contact, camera occlusion, ~/car_collision) and publishes them as markers, which
ball_push_node uses through obstacle_topic.

Interpreter: the Python nodes need NumPy 2 / CVXPY / Clarabel / f1tenth_gym, which live in the workspace venv.  If the
workspace was built outside the venv, its entry points start /usr/bin/python3 and fail to import them (and putting the
venv on PYTHONPATH breaks SciPy's compiled extensions).  python:=<venv python> (default: $VIRTUAL_ENV/bin/python3) runs
every Python node under that interpreter; the gym bridge, map server and lifecycle manager are then started here
(headless, no Foxglove) instead of through gym_bridge_launch.py.  python:='' includes gym_bridge_launch.py as is.
"""
import json
import os
import tempfile

import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def package_dir():
    """The source tree when launched from it, else the installed share directory."""
    here = os.path.dirname(os.path.dirname(os.path.realpath(__file__)))
    if os.path.isdir(os.path.join(here, 'config')) and os.path.isdir(os.path.join(here, 'maps')):
        return here
    from ament_index_python.packages import get_package_share_directory
    return get_package_share_directory('ball_dribble')


def setup(context):
    pkg = package_dir()
    from ament_index_python.packages import get_package_share_directory
    gym = get_package_share_directory('f1tenth_gym_ros')
    scenario = LaunchConfiguration('scenario').perform(context)
    with open(scenario) as f:
        scn = json.load(f)
    import sys
    sys.path.insert(0, pkg)
    from ball_dribble.scenarios import start_pose                 # ball in the (real) scoop at the start
    x, y, yaw = start_pose(scn['car_pose'], scn['ball_xy'])
    tmp = tempfile.mkdtemp(prefix='ball_obstacles_', dir=os.environ.get('TMPDIR'))
    # the scenario's own map (levine2nd / levineclosed): map_server publishes it CLEAN as /map; the gym ray-casts its
    # LiDAR against a copy with the static obstacles drawn in (gym_obstacles:=true), so /scan sees them
    map_yaml = os.path.join(pkg, 'maps', {'levineclosed': 'levine_2nd_closed.yaml'}.get(scn.get('map'), 'levine_2nd.yaml'))
    gym_map_yaml = map_yaml
    if LaunchConfiguration('gym_obstacles').perform(context) == 'true' and scn.get('obstacles'):
        import sys
        sys.path.insert(0, os.path.join(pkg, 'scripts'))
        from map_with_obstacles import write_map_with_obstacles
        gym_map_yaml = write_map_with_obstacles(map_yaml, scn['obstacles'], tmp)
    gym_map = os.path.splitext(gym_map_yaml)[0]
    gym_cfg = yaml.safe_load(open(os.path.join(pkg, 'config', 'gym_levine2nd.yaml')))
    gym_cfg['bridge']['ros__parameters'].update(sx=float(x), sy=float(y), stheta=float(yaw), num_agents=1,
                                                map_path=gym_map,
                                                kb_teleop=LaunchConfiguration('kb_teleop').perform(context) == 'true')
    gym_file = os.path.join(tmp, 'gym.yaml')
    with open(gym_file, 'w') as f:
        yaml.safe_dump(gym_cfg, f, sort_keys=False)
    sim_cfg = os.path.join(pkg, 'config', 'sim_obstacles_levine2nd.yaml')
    max_speed = LaunchConfiguration('max_speed').perform(context).strip()       # '' = from the parameter files
    py = LaunchConfiguration('python').perform(context).strip()
    prefix = {'prefix': py} if py else {}
    if py:
        sim = [
            Node(package='f1tenth_gym_ros', executable='gym_bridge', name='bridge', output='screen', **prefix,
                 parameters=[gym_file, {'num_agents': 1, 'map_path': gym_map,
                                        'use_sim_time': False, 'use_sim_time_bridge': False}],
                 on_exit=[Shutdown(reason='gym bridge exited')]),
            Node(package='nav2_map_server', executable='map_server',
                 parameters=[{'yaml_filename': map_yaml}, {'topic': 'map'}, {'frame_id': 'map'}]),
            Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager_localization',
                 parameters=[{'autostart': True}, {'node_names': ['map_server']}]),
        ]
    else:
        sim = [IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(gym, 'launch', 'gym_bridge_launch.py')),
            launch_arguments={'config': gym_file, 'map_path': gym_map,
                              'open_foxglove': LaunchConfiguration('open_foxglove')}.items())]
    lidar = LaunchConfiguration('lidar_obstacles').perform(context) == 'true'
    lid_file = LaunchConfiguration('lidar_params').perform(context).strip()
    extra = []
    push_over = {}
    if lidar:
        # LiDAR in the loop: obstacles detected in the gym scan (which contains them, gym_obstacles) against the clean /map
        lid_par = {'scan_topic': '/scan', 'odom_topic': '/ego_racecar/odom', 'odom_is_laser_pose': False,
                   'lidar_offset_x': 0.275, 'max_scan_rate': 20.0}
        if py:      # run the module from this tree (works without a rebuild that installs the lidar_obstacle_node entry point)
            from launch.actions import ExecuteProcess
            args = [py, '-m', 'ball_dribble.lidar_obstacle_node', '--ros-args', '-r', '__node:=lidar_obstacle_node']
            if lid_file:
                args += ['--params-file', lid_file]
            for k, v in lid_par.items():
                args += ['-p', '%s:=%s' % (k, str(v).lower() if isinstance(v, bool) else v)]
            extra.append(ExecuteProcess(cmd=args, cwd=pkg, output='screen'))
        else:
            extra.append(Node(package='ball_dribble', executable='lidar_obstacle_node', name='lidar_obstacle_node',
                              output='screen', parameters=([lid_file] if lid_file else []) + [lid_par]))
        # the LiDAR circles are already inflated: the smaller margins (EXPERIMENT_LOG E16)
        push_over = {'obstacle_topic': '/lidar_obstacles', 'avoid_margin': 0.02, 'mpc_obs_margin': 0.01}
    return sim + extra + [
        Node(package='ball_dribble', executable='ball_sim_node', name='ball_sim_node', output='screen', **prefix,
             parameters=[sim_cfg, {'obstacle_file': scenario, 'ball_x': float(scn['ball_xy'][0]),
                                   'ball_y': float(scn['ball_xy'][1])}]),
        Node(package='ball_dribble', executable='ball_push_node', name='ball_push_node', output='screen', **prefix,
             parameters=[sim_cfg, {'target_x': float(scn['target_xy'][0]), 'target_y': float(scn['target_xy'][1]),
                                   'target_radius': float(scn['target_radius']),
                                   **({'max_speed': float(max_speed)} if max_speed else {}),
                                   'obstacle_mode': LaunchConfiguration('obstacle_mode').perform(context) == 'true',
                                   **push_over}]
             + ([LaunchConfiguration('params').perform(context)] if LaunchConfiguration('params').perform(context) else [])),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('scenario', description='scenario JSON (ball_dribble/scenarios.py)'),
        DeclareLaunchArgument('open_foxglove', default_value='false'),
        DeclareLaunchArgument('kb_teleop', default_value='false', description='keyboard teleop node (needs a terminal)'),
        DeclareLaunchArgument('python', default_value=(os.path.join(os.environ['VIRTUAL_ENV'], 'bin', 'python3')
                                                       if os.environ.get('VIRTUAL_ENV') else ''),
                              description="interpreter for the Python nodes ('' = the entry points' own)"),
        DeclareLaunchArgument('max_speed', default_value='',
                              description="speed cap; '' = from the config (0.5 in sim_obstacles_levine2nd.yaml) or params:="),
        DeclareLaunchArgument('obstacle_mode', default_value='true', description='false = the original controller'),
        DeclareLaunchArgument('gym_obstacles', default_value='true',
                              description="draw the scenario's static obstacles into the gym's map (its LiDAR sees them)"),
        DeclareLaunchArgument('lidar_obstacles', default_value='false',
                              description='obstacles for ball_push_node from lidar_obstacle_node (/scan vs the clean /map) '
                                          "instead of ball_sim_node's ground truth"),
        DeclareLaunchArgument('params', default_value='', description='extra ball_push_node parameter file (overrides)'),
        DeclareLaunchArgument('lidar_params', default_value='',
                              description='parameter file for lidar_obstacle_node, e.g. config/ball.yaml = the real-car '
                                          'detector settings (topics / pose source are set for the gym)'),
        OpaqueFunction(function=setup),
    ])
