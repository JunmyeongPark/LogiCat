"""Start mission_node (hardware state machine + planning_master).

    ros2 launch logicat_mission mission.launch.py            # real robot, config/mission.yaml
    ros2 launch logicat_mission mission.launch.py mock:=true # against robot.launch.py mode:=mock
    ros2 launch logicat_mission mission.launch.py hardware_only:=true   # hardware SM alone (H1-H7 check)
"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def start(context):
    share = Path(get_package_share_directory('logicat_mission'))
    mock = LaunchConfiguration('mock').perform(context).lower() == 'true'
    params = share / ('test/mission_mock.yaml' if mock else 'config/mission.yaml')
    hardware_only = LaunchConfiguration('hardware_only').perform(context).lower() == 'true'
    return [Node(package='logicat_mission', executable='mission_node', output='screen',
                 arguments=['--hardware-only'] if hardware_only else [],
                 parameters=[str(params), {'use_sim_time': LaunchConfiguration('use_sim_time')}])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mock', default_value='false', description='Use test/mission_mock.yaml'),
        DeclareLaunchArgument('hardware_only', default_value='false',
                              description='Hardware state machine only: no planning_master, RUN moves nothing'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        OpaqueFunction(function=start),
    ])
