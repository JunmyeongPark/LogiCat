"""Kit simulation: our localization and control_master on a fake robot, shown in RViz (no robot, no Isaac).

  robot_sim.py         fake OpenCR + LiDAR on the map: /odom, /imu, /scan from /cmd_vel (the robot is in the map
                       frame, the truth is on /sim/truth_pose and /sim/truth_path)
  robot_state_publisher  the real URDF (robot:=team|mine), for base_scan and the model in RViz
  ../launch/localization.launch.py   unchanged: scan_self_filter, imu_odom + yaw_compensation, scan_throttle, AMCL,
                       map_server, collision_monitor (/cmd_vel_smoothed -> /cmd_vel)
  control_master       logicat_control with its config/control.yaml (Pure Pursuit, L_d 0.12)
  click_planner.py     RViz "2D Goal Pose" -> A* path -> /track/goal
  rviz2                sim.rviz

  ros2 launch sim/sim.launch.py            (sim.sh sets the ROS domain and the workspace)
"""
import xml.etree.ElementTree as ET
from pathlib import Path

import xacro
from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

SIM = Path(__file__).resolve().parent
KIT = SIM.parent


def start(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context).strip()

    desc = Path(share('turtlebot3_manipulation_description'))
    urdf = xacro.process_file(str(desc / 'urdf/turtlebot3_manipulation.urdf.xacro'), mappings={
        'use_sim': 'false', 'use_fake_hardware': 'true', 'robot': arg('robot')}).toxml()
    joints = [j.get('name') for j in ET.fromstring(urdf).iter('joint')
              if j.get('type') not in ('fixed', None) and j.find('mimic') is None]
    sx, sy, syaw = arg('start_x'), arg('start_y'), arg('start_yaw')
    true_x = float(sx) + float(arg('start_error_x'))
    true_yaw = float(syaw) + float(arg('start_error_yaw'))
    sim_args = ['--map', arg('map'), '--x', str(true_x), '--y', sy, '--yaw', str(true_yaw),
                '--gyro-bias', arg('gyro_bias'), '--wheel-yaw-error', arg('wheel_yaw_error'),
                '--joints', ','.join(joints)]
    if arg('ideal') == 'true':
        sim_args.append('--ideal')
    control_params = [str(Path(share('logicat_control')) / 'config/control.yaml')]
    if arg('v_normal'):
        control_params.append({'longitudinal.v_normal': float(arg('v_normal'))})
    actions = [
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': ParameterValue(urdf, value_type=str)}]),
        Node(executable=str(SIM / 'robot_sim.py'), name='robot_sim', output='screen', arguments=sim_args),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(KIT / 'launch/localization.launch.py')),
                                 launch_arguments={
                                     'map': arg('map'), 'yawcomp': arg('yawcomp'), 'amcl_hz': arg('amcl_hz'),
                                     'impl': arg('impl'), 'yc_deskew': '0',
                                     'start_x': sx, 'start_y': sy, 'start_yaw': syaw}.items()),
        Node(package='logicat_control', executable='control_master', name='control_master', output='screen',
             parameters=control_params),
        Node(executable=str(SIM / 'click_planner.py'), name='click_planner', output='screen',
             arguments=(['--reverse'] if arg('reverse') == 'true' else []) +
                       (['--loose'] if arg('precise') == 'false' else [])),
    ]
    if arg('rviz') == 'true':
        actions.append(Node(package='rviz2', executable='rviz2', arguments=['-d', str(SIM / 'sim.rviz')],
                            output='log'))
    return actions


def generate_launch_description():
    maps = KIT.parent / 'maps'
    return LaunchDescription([
        DeclareLaunchArgument('map', default_value=str(maps / 'arena_p3.yaml')),
        DeclareLaunchArgument('start_x', default_value='0.55', description='AMCL start pose (map)'),
        DeclareLaunchArgument('start_y', default_value='0.55'),
        DeclareLaunchArgument('start_yaw', default_value='0', description='deg'),
        DeclareLaunchArgument('start_error_x', default_value='0.0',
                              description='m: the fake robot really stands this far from start_x (AMCL must find it)'),
        DeclareLaunchArgument('start_error_yaw', default_value='0.0', description='deg, same for the heading'),
        DeclareLaunchArgument('robot', default_value='mine', choices=['team', 'mine']),
        DeclareLaunchArgument('yawcomp', default_value='lidar', choices=['off', 'lidar', 'amcl']),
        DeclareLaunchArgument('amcl_hz', default_value='4'),
        DeclareLaunchArgument('impl', default_value='cpp', choices=['cpp', 'python']),
        DeclareLaunchArgument('gyro_bias', default_value='0.003', description='rad/s'),
        DeclareLaunchArgument('wheel_yaw_error', default_value='0.03', description='wheel heading scale error'),
        DeclareLaunchArgument('ideal', default_value='false', description='true: wheels without delay and lag'),
        DeclareLaunchArgument('v_normal', default_value='', description='control_master NORMAL speed [m/s]'),
        DeclareLaunchArgument('reverse', default_value='false', description='true: clicked goals are REVERSE'),
        DeclareLaunchArgument('precise', default_value='true',
                              description='true: precise_end (0.02 m, clicked heading); false: NORMAL 0.25 m'),
        DeclareLaunchArgument('rviz', default_value='true'),
        OpaqueFunction(function=start),
    ])
