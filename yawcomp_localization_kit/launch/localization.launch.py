"""Localization for the path-tracking tests, everything on the robot computer (no control data over Wi-Fi).

Runs next to the robot's own bringup (which must NOT publish odom -> base_footprint, see README):
  (scan_self_filter and scan_throttle use the C++ ports in logicat_pi_tools when that package is built, else the .py)
  scan_self_filter.py   /scan -> /scan_filtered   (drops LiDAR points that hit the robot itself)
  imu_odom.py           odom -> base_footprint TF + /odom_imu: distance from the wheels, rotation from the gyro (A-1),
                        optional yaw_compensation (psi = psi_imu + delta, delta from the LiDAR wall direction)
  map_server + AMCL     map -> odom
  collision_monitor     /cmd_vel_smoothed -> /cmd_vel, slows down before a contact
  scan_throttle.py      only with amcl_hz:=N (AMCL on a clock: /scan_filtered -> /scan_amcl at N Hz)

  ros2 launch launch/localization.launch.py map:=/path/to/map.yaml yawcomp:=lidar amcl_hz:=4
run.sh starts it with the values in config/robot.env.
"""
import os
import tempfile
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

KIT = Path(__file__).resolve().parents[1]
TOOLS = KIT / 'tools'
# Python helpers run at a lower priority than ros2_control_node, which then keeps its loop: on a Pi 4 the
# controller loop overran up to 116 ms and /cmd_vel arrived 1.6-1.9 s late while they competed (2026-12-04)
NICE = ['nice', '-n', '10']


def cpp_tool(name):
    """The C++ port in logicat_pi_tools (less CPU) if that package is built in the sourced workspace, else None."""
    try:
        exe = Path(share('logicat_pi_tools')).parents[2] / 'lib/logicat_pi_tools' / name
    except Exception:  # noqa: BLE001 - package not installed
        return None
    return str(exe) if exe.is_file() else None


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
    sx, sy, syaw = (float(arg(k)) for k in ('start_x', 'start_y', 'start_yaw'))
    amcl['set_initial_pose'] = True
    amcl['initial_pose'] = {'x': sx, 'y': sy, 'z': 0.0, 'yaw': syaw * 3.141592653589793 / 180.0}
    actions = []
    hz = arg('amcl_hz')
    if hz:
        amcl['update_min_d'] = 0.0
        amcl['update_min_a'] = 0.0
        amcl['scan_topic'] = 'scan_amcl'
        exe = cpp_tool('scan_throttle')
        cmd = [exe, '--ros-args', '-p', f'hz:={float(hz)}'] if exe else ['python3', str(TOOLS / 'scan_throttle.py'), '--hz', hz]
        actions.append(ExecuteProcess(cmd=NICE + cmd, output='screen'))
    out = tempfile.NamedTemporaryFile('w', prefix='kit_localization_', suffix='.yaml', delete=False)
    yaml.safe_dump(p, out, sort_keys=False)
    out.close()

    exe = cpp_tool('scan_self_filter')
    if exe:
        cmd = [exe, '--ros-args', '-p', f"src:={arg('scan_topic')}", '-p', f'footprint:={[float(v) for v in fp]}']
    else:
        cmd = ['python3', str(TOOLS / 'scan_self_filter.py'), '--src', arg('scan_topic'), '--footprint', *[str(v) for v in fp]]
    actions.append(LogInfo(msg=f"[localization] scan helpers: {'C++ logicat_pi_tools' if exe else 'Python (logicat_pi_tools not built)'}"))
    actions.append(ExecuteProcess(cmd=NICE + cmd, output='screen'))
    odom = NICE + ['python3', str(TOOLS / 'imu_odom.py'), '--imu-topic', arg('imu_topic'), '--gyro-axis',
                   arg('gyro_axis')]
    if arg('yawcomp') != 'off':
        odom += ['--yawcomp', arg('yawcomp'), '--yc-deskew', arg('yc_deskew')]
    actions.append(ExecuteProcess(cmd=odom, output='screen'))
    actions.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(
        str(Path(share('nav2_bringup')) / 'launch/localization_launch.py')), launch_arguments={
            'map': LaunchConfiguration('map'), 'params_file': out.name, 'use_composition': 'False',
            'use_sim_time': 'false'}.items()))
    # Lyrical's localization_launch.py has no lifecycle manager of its own (bringup_launch.py owns it)
    actions.append(Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                        name='lifecycle_manager_localization', output='screen',
                        parameters=[{'autostart': True, 'node_names': ['map_server', 'amcl']}]))
    actions.append(Node(package='nav2_collision_monitor', executable='collision_monitor', name='collision_monitor',
                        output='screen', parameters=[out.name]))
    actions.append(Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                        name='lifecycle_manager_collision', output='screen',
                        parameters=[{'autostart': True, 'node_names': ['collision_monitor']}]))
    actions.append(LogInfo(msg=f'kit localization: gyro {arg("imu_topic")} ({arg("gyro_axis")}), yaw_compensation '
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
        DeclareLaunchArgument('amcl_hz', default_value='4', description='empty: AMCL on motion; a number: on a clock'),
        DeclareLaunchArgument('scan_topic', default_value='/scan', description='raw LiDAR topic of the robot'),
        DeclareLaunchArgument('footprint', default_value='-0.205 0.125 -0.16 0.16',
                              description='robot box in base_footprint: x_min x_max y_min y_max [m]'),
        DeclareLaunchArgument('start_x', default_value='0.0'),
        DeclareLaunchArgument('start_y', default_value='0.0'),
        DeclareLaunchArgument('start_yaw', default_value='0.0', description='deg'),
        OpaqueFunction(function=start),
    ])
