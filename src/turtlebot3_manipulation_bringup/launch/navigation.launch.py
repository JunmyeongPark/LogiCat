from pathlib import Path
from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    params = str(Path(share('turtlebot3_manipulation_bringup'))/'config/nav2.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('map', description='Absolute path to the saved map YAML'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            str(Path(share('nav2_bringup')) / 'launch/bringup_launch.py')), launch_arguments={
                'map': LaunchConfiguration('map'), 'use_sim_time': LaunchConfiguration('use_sim_time'),
                'params_file': params,
                'use_keepout_zones': 'false', 'use_speed_zones': 'false',
            }.items()),
    ])
