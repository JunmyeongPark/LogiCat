"""Explore and map an unknown area: Cartographer and Nav2 (slam_navigation.launch.py) plus explore_lite.

explore_lite picks the next frontier on /global_costmap/static_layer and sends it to Nav2 as a NavigateToPose
goal (config/explore.yaml). Start the robot first: robot.launch.py on the real robot, or the Isaac setup with
use_sim_time:=true. Save the map with map_saver_cli when explore/status reports completion.

explore_lite starts explore_delay seconds (wall clock) after the rest. It plans on the first costmap it
receives, and this version stops for good when that map holds no frontier: started together with
Cartographer, it saw a costmap that did not yet contain the robot ("Robot out of costmap bounds"), reported
exploration_complete at once and never moved (Isaac, Project 3 map, 2026-12-01). A stopped run can be
restarted by publishing true on explore/resume.
"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    bringup = Path(share('turtlebot3_manipulation_bringup'))
    use_sim_time = LaunchConfiguration('use_sim_time')
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('start_rviz', default_value='false', description='Open the Cartographer RViz view'),
        DeclareLaunchArgument('start_cartographer', default_value='true',
                              description='Start Cartographer on this host'),
        DeclareLaunchArgument('start_nav2', default_value='true',
                              description='Start Nav2 on this host'),
        DeclareLaunchArgument('start_explore', default_value='true',
                              description='Start explore_lite on this host'),
        DeclareLaunchArgument('max_speed', default_value='0.26'),
        DeclareLaunchArgument('max_turn', default_value='1.82'),
        DeclareLaunchArgument('reverse', default_value='true'),
        DeclareLaunchArgument('backup', default_value='true'),
        DeclareLaunchArgument('stop_distance', default_value='0.0'),
        DeclareLaunchArgument('inflation_radius', default_value='', description='m; empty keeps nav2.yaml (0.35)'),
        DeclareLaunchArgument('cost_scaling', default_value='', description='empty keeps nav2.yaml (5.0)'),
        DeclareLaunchArgument('lethal_cost_threshold', default_value='65'),
        # NavFn here (verified for Auto SLAM on the real robot, 2026-12-02). explore_lite goals carry yaw 0
        # (orientation w = 1); the Smac State Lattice planner (slam_navigation's default since 2026-12-03) plans every
        # path to arrive facing +x (goal_heading_mode DEFAULT), which adds a turn to each frontier path, while NavFn
        # plans the position only. Auto SLAM with the lattice is untested.
        DeclareLaunchArgument('planner', default_value='navfn', choices=['lattice', 'navfn'],
                              description='GridBased planner passed to slam_navigation.launch.py'),
        DeclareLaunchArgument('explore_params', default_value=str(bringup / 'config/explore.yaml'),
                              description='explore_lite parameter file'),
        DeclareLaunchArgument('explore_delay', default_value='15.0',
                              description='Seconds (wall clock) to wait before starting explore_lite'),
        # lethal_cost_threshold (default 65) is declared there and can be passed on this command line too.
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(bringup / 'launch/slam_navigation.launch.py')),
            launch_arguments={'use_sim_time': use_sim_time,
                              'start_rviz': LaunchConfiguration('start_rviz'),
                              'start_cartographer': LaunchConfiguration('start_cartographer'),
                              'start_nav2': LaunchConfiguration('start_nav2'),
                              'max_speed': LaunchConfiguration('max_speed'),
                              'max_turn': LaunchConfiguration('max_turn'),
                              'reverse': LaunchConfiguration('reverse'),
                              'backup': LaunchConfiguration('backup'),
                              'stop_distance': LaunchConfiguration('stop_distance'),
                              'inflation_radius': LaunchConfiguration('inflation_radius'),
                              'cost_scaling': LaunchConfiguration('cost_scaling'),
                              'lethal_cost_threshold': LaunchConfiguration('lethal_cost_threshold'),
                              'planner': LaunchConfiguration('planner')}.items()),
        TimerAction(period=LaunchConfiguration('explore_delay'),
                    condition=IfCondition(LaunchConfiguration('start_explore')), actions=[
            Node(package='explore_lite', executable='explore', name='explore_node', output='screen',
                 parameters=[LaunchConfiguration('explore_params'), {'use_sim_time': use_sim_time}]),
        ]),
    ])
