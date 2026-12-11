"""Localization for the path-tracking tests, everything on the robot computer (no control data over Wi-Fi).

Runs next to the robot's own bringup (which must NOT publish odom -> base_footprint, see README):
  scan_self_filter      /scan -> /scan_filtered   (drops LiDAR points that hit the robot itself)
  imu_odom              odom -> base_footprint TF: distance from the wheels, rotation from the gyro (A-1),
                        optional yaw_compensation (psi = psi_imu + delta, delta from the LiDAR wall direction)
  map_server + AMCL     map -> odom
  collision_monitor     /cmd_vel_smoothed -> /cmd_vel, slows down before a contact and stops when something is
                        within a few cm on the side it moves to (zones from the footprint, see set_zone_points)
  scan_throttle         only with amcl_hz:=N (AMCL on a clock: /scan_filtered -> /scan_amcl at N Hz)
The three helpers run as C++ nodes from the logicat_localization package (impl:=cpp, default: about 1/4 of the CPU of
the Python ones, 2026-12-11) or as the original Python scripts in tools/ (impl:=python). Same results: fed the same
messages, both give the same poses.

  ros2 launch launch/localization.launch.py map:=/path/to/map.yaml yawcomp:=lidar amcl_hz:=4
run.sh starts it with the values in config/robot.env.
"""
import os
import tempfile
from pathlib import Path

import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

KIT = Path(__file__).resolve().parents[1]
TOOLS = KIT / 'tools'
# The helpers run at a lower priority than ros2_control_node, which then keeps its loop: on a Pi 4 the
# controller loop overran up to 116 ms and /cmd_vel arrived 1.6-1.9 s late while they competed (2026-12-04)
NICE = ['nice', '-n', '10']
# scan_self_filter.py drops every point inside the footprint grown by this much: a collision_monitor zone that does
# not reach past it never holds a point (2026-12-10: a stop zone set to the footprint itself never stopped)
SELF_FILTER_MARGIN = 0.02


def footprint_points(fp, grow=(0.0, 0.0, 0.0)):
    """Polygon string of the footprint box (x_min x_max y_min y_max) grown by [front, rear, side] m."""
    front, rear, side = (float(g) for g in grow)
    x0, x1, y0, y1 = fp[0] - rear, fp[1] + front, fp[2] - side, fp[3] + side
    return f'[[{x0}, {y0}], [{x1}, {y0}], [{x1}, {y1}], [{x0}, {y1}]]'


def set_zone_points(cm, fp):
    """collision_monitor zones are drawn from the robot's footprint (robot.env FOOTPRINT), not written in the yaml.

    A zone, or a sub-zone of a velocity_polygon, without `points` gets the footprint grown by its
    `footprint_grow: [front, rear, side]` (default none); an explicit `points` is kept. Returns warnings."""
    warn = []

    def one(name, z, action):
        grow = z.pop('footprint_grow', [0.0, 0.0, 0.0])
        if len(grow) != 3:
            raise RuntimeError(f'collision_monitor {name}.footprint_grow must be [front, rear, side], got {grow}')
        if 'points' not in z:
            z['points'] = footprint_points(fp, grow)
        if action == 'stop' and grow and max(grow) <= SELF_FILTER_MARGIN:
            warn.append(f'collision_monitor {name}: stop zone grows the footprint by at most {max(grow)} m, '
                        f'inside the {SELF_FILTER_MARGIN} m that scan_self_filter drops: it can never stop')

    for poly in cm.get('polygons', []):
        z = cm[poly]
        if z.get('type') == 'velocity_polygon':
            for sub in z.get('velocity_polygons', []):
                one(f'{poly}.{sub}', z[sub], z.get('action_type'))
        else:
            one(poly, z, z.get('action_type'))
    return warn


def start(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context).strip()

    p = yaml.safe_load((KIT / 'config/localization.yaml').read_text())
    amcl = p['amcl']['ros__parameters']
    fp = [float(v) for v in arg('footprint').split()]          # x_min x_max y_min y_max
    if len(fp) != 4:
        raise RuntimeError(f'footprint must be 4 numbers (x_min x_max y_min y_max), got "{arg("footprint")}"')
    zone_warnings = set_zone_points(p['collision_monitor']['ros__parameters'], fp)
    sx, sy, syaw = (float(arg(k)) for k in ('start_x', 'start_y', 'start_yaw'))
    amcl['set_initial_pose'] = True
    amcl['initial_pose'] = {'x': sx, 'y': sy, 'z': 0.0, 'yaw': syaw * 3.141592653589793 / 180.0}
    actions = [LogInfo(msg=f'WARNING kit localization: {w}') for w in zone_warnings]
    hz = arg('amcl_hz')
    if hz in ('0', 'motion', 'off'):          # AMCL on motion (an empty launch argument is not allowed)
        hz = ''
    cpp = arg('impl') == 'cpp'
    if hz:
        amcl['update_min_d'] = 0.0
        amcl['update_min_a'] = 0.0
        amcl['scan_topic'] = 'scan_amcl'
        if cpp:
            actions.append(Node(package='logicat_localization', executable='scan_throttle', name='scan_throttle',
                                output='screen', prefix=' '.join(NICE), parameters=[{'hz': float(hz)}]))
        else:
            actions.append(ExecuteProcess(cmd=NICE + ['python3', str(TOOLS / 'scan_throttle.py'), '--hz', hz],
                                          output='screen'))
    out = tempfile.NamedTemporaryFile('w', prefix='kit_localization_', suffix='.yaml', delete=False)
    yaml.safe_dump(p, out, sort_keys=False)
    out.close()

    if cpp:
        actions.append(Node(package='logicat_localization', executable='scan_self_filter', name='scan_self_filter',
                            output='screen', prefix=' '.join(NICE),
                            parameters=[{'src': arg('scan_topic'), 'footprint': fp,
                                         'margin': SELF_FILTER_MARGIN}]))
        actions.append(Node(package='logicat_localization', executable='imu_odom', name='imu_odom', output='screen',
                            prefix=' '.join(NICE),
                            parameters=[{'imu_topic': arg('imu_topic'), 'gyro_axis': arg('gyro_axis'),
                                         'yawcomp': arg('yawcomp'), 'yc_deskew': float(arg('yc_deskew'))}]))
    else:
        actions.append(ExecuteProcess(cmd=NICE + ['python3', str(TOOLS / 'scan_self_filter.py'), '--src',
                                                  arg('scan_topic'), '--footprint', *[str(v) for v in fp], '--margin',
                                                  str(SELF_FILTER_MARGIN)],
                                      output='screen'))
        odom = NICE + ['python3', str(TOOLS / 'imu_odom.py'), '--imu-topic', arg('imu_topic'), '--gyro-axis',
                       arg('gyro_axis')]
        if arg('yawcomp') != 'off':
            odom += ['--yawcomp', arg('yawcomp'), '--yc-deskew', arg('yc_deskew')]
        actions.append(ExecuteProcess(cmd=odom, output='screen'))
    # map_server + AMCL started directly, as nav2_bringup's localization_launch.py does without composition:
    # nav2_bringup pulls the whole Nav2 stack, Gazebo and RViz onto the Pi (561 apt packages, 2026-12-10)
    actions.append(Node(package='nav2_map_server', executable='map_server', name='map_server', output='screen',
                        parameters=[out.name, {'yaml_filename': arg('map')}]))
    actions.append(Node(package='nav2_amcl', executable='amcl', name='amcl', output='screen', parameters=[out.name]))
    actions.append(Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                        name='lifecycle_manager_localization', output='screen',
                        parameters=[{'autostart': True, 'node_names': ['map_server', 'amcl']}]))
    actions.append(Node(package='nav2_collision_monitor', executable='collision_monitor', name='collision_monitor',
                        output='screen', parameters=[out.name]))
    actions.append(Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                        name='lifecycle_manager_collision', output='screen',
                        parameters=[{'autostart': True, 'node_names': ['collision_monitor']}]))
    actions.append(LogInfo(msg=f'kit localization ({"C++" if cpp else "Python"} helpers): gyro {arg("imu_topic")} ({arg("gyro_axis")}), yaw_compensation '
                               f'{arg("yawcomp")} (deskew {arg("yc_deskew")}), AMCL '
                               f'{hz + " Hz" if hz else "on motion"}, start ({sx}, {sy}, {syaw} deg)'))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('map', description='Absolute path to the map YAML'),
        DeclareLaunchArgument('imu_topic', default_value='/imu',
                              description='/imu (stock firmware) or /imu_raw (patched firmware, no deadband)'),
        DeclareLaunchArgument('gyro_axis', default_value='z'),
        DeclareLaunchArgument('yawcomp', default_value='lidar', choices=['off', 'lidar', 'amcl'],
                              description='yaw_compensation reference: lidar (walls), amcl, or off (A-1 only)'),
        DeclareLaunchArgument('yc_deskew', default_value='0', description='scan bend correction while turning: -1 LDS-03, 0 off'),
        DeclareLaunchArgument('amcl_hz', default_value='4',
                              description='a number: AMCL on a clock at that rate; 0 / motion: AMCL on motion'),
        DeclareLaunchArgument('impl', default_value='cpp', choices=['cpp', 'python'],
                              description='helpers: C++ nodes of logicat_localization (build it) or tools/*.py'),
        DeclareLaunchArgument('scan_topic', default_value='/scan', description='raw LiDAR topic of the robot'),
        DeclareLaunchArgument('footprint', default_value='-0.205 0.125 -0.16 0.16',
                              description='robot box in base_footprint: x_min x_max y_min y_max [m]'),
        DeclareLaunchArgument('start_x', default_value='0.0'),
        DeclareLaunchArgument('start_y', default_value='0.0'),
        DeclareLaunchArgument('start_yaw', default_value='0.0', description='deg'),
        OpaqueFunction(function=start),
    ])
