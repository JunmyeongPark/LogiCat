"""control_master with config/control.yaml.

  ros2 launch logicat_control control.launch.py
  ros2 launch logicat_control control.launch.py params_file:=/path/to.yaml use_sim_time:=true
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    default = os.path.join(get_package_share_directory('logicat_control'), 'config', 'control.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=default),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        Node(package='logicat_control', executable='control_master', name='control_master', output='screen',
             parameters=[LaunchConfiguration('params_file'),
                         {'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)}]),
    ])
