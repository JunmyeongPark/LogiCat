"""Real robot, PC side: mission_node + /detect server + pick / place executor (docs/real-robot-bringup.md).

    ros2 launch logicat_mission real.launch.py                          # full mission
    ros2 launch logicat_mission real.launch.py hardware_only:=true      # H1-H7 check, nothing moves
    ros2 launch logicat_mission real.launch.py maze:=/path/maze.yaml    # maze values (viewpoints, bin_poses)

Runs on the PC in ROS domain 31 with the Pi's bringup and Nav2 and the PC's Cartographer already up.
The /detect server (package logicat_perception, executable detect_server) and the IK executor (logicat_executor,
ik_executor: /execute_pick, /execute_place) are started when installed; a missing package is skipped with a
warning, so the mission still starts (its SEARCH / PICK / PLACE then fail with an Error, F90).
"""
from pathlib import Path

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def installed(package):
    try:
        get_package_share_directory(package)
        return True
    except PackageNotFoundError:
        return False


def files(value):
    """Space-separated parameter files, empty for none."""
    return [f for f in value.split() if f]


def start(context):
    arg = lambda name: LaunchConfiguration(name).perform(context)  # noqa: E731
    on = lambda name: arg(name).lower() == 'true'  # noqa: E731
    share = Path(get_package_share_directory('logicat_mission'))
    sim_time = {'use_sim_time': on('use_sim_time')}
    actions = []

    # Mission: config/mission.yaml, then the maze file (viewpoints, bin_poses, home_pose) overrides it.
    params = [str(share / 'config/mission.yaml')] + files(arg('maze')) + [sim_time]
    actions.append(Node(package='logicat_mission', executable='mission_node', output='screen',
                        arguments=['--hardware-only'] if on('hardware_only') else [], parameters=params))
    if on('hardware_only'):
        return actions

    # Defaults kept in step with config/mission.yaml; the *_params files override them.
    # grip_open: open command 0.0215 lies above grip.open_threshold 0.020 (the executor's own default 0.019 does not,
    # so the mission would take an opened gripper for a held object).
    for flag, package, executable, params_arg, defaults in (
            ('start_detect', 'logicat_perception', 'detect_server', 'detect_params', {}),
            ('start_executor', 'logicat_executor', 'ik_executor', 'executor_params',
             {'grip_open': 0.0215, 'grip_closed': -0.003, 'empty_margin': 0.002})):
        if not on(flag):
            continue
        if not installed(package):
            actions.append(LogInfo(msg=f'[real.launch] {package} is not installed: {executable} not started'))
            continue
        actions.append(Node(package=package, executable=executable, output='screen',
                            parameters=([defaults] if defaults else []) + files(arg(params_arg)) + [sim_time]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('hardware_only', default_value='false',
                              description='Hardware state machine only (H1-H7): no planning_master, no servers'),
        DeclareLaunchArgument('maze', default_value='',
                              description='Parameter file(s) with the maze values, see config/maze.example.yaml'),
        DeclareLaunchArgument('start_detect', default_value='true',
                              description='Start logicat_perception detect_server (/detect)'),
        DeclareLaunchArgument('detect_params', default_value='', description='Parameter file(s) for detect_server'),
        DeclareLaunchArgument('start_executor', default_value='true',
                              description='Start logicat_executor ik_executor (/execute_pick, /execute_place)'),
        DeclareLaunchArgument('executor_params', default_value='', description='Parameter file(s) for ik_executor'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        OpaqueFunction(function=start),
    ])
