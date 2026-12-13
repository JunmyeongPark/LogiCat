"""Localization for the path-tracking tests, everything on the robot computer (no control data over Wi-Fi).

Runs next to the robot's own bringup (which must NOT publish odom -> base_footprint, see README):
  scan_self_filter      /scan -> /scan_filtered   (drops LiDAR points that hit the robot itself)
  imu_odom              odom -> base_footprint TF: distance from the wheels, rotation from the gyro (A-1),
                        optional yaw_compensation (psi = psi_imu + delta, delta from the LiDAR wall direction)
  map_server + AMCL     map -> odom
  collision_monitor     /cmd_vel_smoothed -> /cmd_vel, slows down before a contact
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


def start(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context).strip()

    p = yaml.safe_load((KIT / 'config/localization.yaml').read_text())
    amcl = p['amcl']['ros__parameters']
    fp = [float(v) for v in arg('footprint').split()]          # x_min x_max y_min y_max
    if len(fp) != 4:
        raise RuntimeError(f'footprint must be 4 numbers (x_min x_max y_min y_max), got "{arg("footprint")}"')
    pts = f'[[{fp[0]}, {fp[2]}], [{fp[1]}, {fp[2]}], [{fp[1]}, {fp[3]}], [{fp[0]}, {fp[3]}]]'
    cm = p['collision_monitor']['ros__parameters']
    for poly in cm.get('polygons', []):
        cm[poly]['points'] = pts
    # amcl_alpha: motion noise alpha1..5 (empty = config/localization.yaml). Small = the particles stay near the
    # imu_odom prediction, the scan only corrects within it (pa10 2026-12-13: AMCL jumped and came back).
    if arg('amcl_alpha') not in ('', 'yaml'):
        for k in ('alpha1', 'alpha2', 'alpha3', 'alpha4', 'alpha5'):
            amcl[k] = float(arg('amcl_alpha'))
    sx, sy, syaw = (float(arg(k)) for k in ('start_x', 'start_y', 'start_yaw'))
    amcl['set_initial_pose'] = True
    amcl['initial_pose'] = {'x': sx, 'y': sy, 'z': 0.0, 'yaw': syaw * 3.141592653589793 / 180.0}
    actions = []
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
                            parameters=[{'src': arg('scan_topic'), 'footprint': fp}]))
        actions.append(Node(package='logicat_localization', executable='imu_odom', name='imu_odom', output='screen',
                            prefix=' '.join(NICE),
                            parameters=[{'imu_topic': arg('imu_topic'), 'gyro_axis': arg('gyro_axis'),
                                         'yawcomp': arg('yawcomp'), 'yc_deskew': float(arg('yc_deskew'))}]))
    else:
        actions.append(ExecuteProcess(cmd=NICE + ['python3', str(TOOLS / 'scan_self_filter.py'), '--src',
                                                  arg('scan_topic'), '--footprint', *[str(v) for v in fp]],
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
    # flip_guard (C++ only): AMCL is put back to the odometry prediction when it jumps far (half-turn mirror pose)
    if cpp and arg('flip_guard') in ('true', '1'):
        actions.append(Node(package='logicat_localization', executable='flip_guard', name='flip_guard',
                            output='screen', parameters=[{
                                'max_xy': float(arg('flip_max_xy')), 'max_yaw_deg': float(arg('flip_max_yaw_deg')),
                                'confirm': int(arg('flip_confirm'))}]))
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
        DeclareLaunchArgument('flip_guard', default_value='false', choices=['true', 'false', '1', '0'],
                              description='put AMCL back when it jumps far from the odometry prediction (impl:=cpp)'),
        DeclareLaunchArgument('amcl_alpha', default_value='yaml', description='AMCL alpha1..5, yaml = config/localization.yaml'),
        DeclareLaunchArgument('flip_max_xy', default_value='0.25', description='flip_guard: jump [m]'),
        DeclareLaunchArgument('flip_max_yaw_deg', default_value='25.0', description='flip_guard: jump [deg]'),
        DeclareLaunchArgument('flip_confirm', default_value='2', description='flip_guard: jumps in a row'),
        OpaqueFunction(function=start),
    ])
