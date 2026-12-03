#!/usr/bin/env python3
#
# Copyright 2022 ROBOTIS CO., LTD.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
#
# Author: Darby Lim

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch.substitutions import PathJoinSubstitution

from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    start_rviz = LaunchConfiguration('start_rviz')
    use_sim = LaunchConfiguration('use_sim_time')

    cartographer_config_dir = PathJoinSubstitution(
        [
            FindPackageShare('turtlebot3_manipulation_cartographer'),
            'config',
        ]
    )
    configuration_basename = LaunchConfiguration('configuration_basename')

    resolution = LaunchConfiguration('resolution')

    rviz_config_file = PathJoinSubstitution(
        [
            FindPackageShare('turtlebot3_manipulation_cartographer'),
            'rviz',
            'cartographer.rviz'
        ]
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'start_rviz',
            default_value='false',
            description='Whether execute rviz2'),

        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use simulator clock'),

        DeclareLaunchArgument(
            'cartographer_config_dir',
            default_value=cartographer_config_dir,
            description='Full direction of config file'),

        DeclareLaunchArgument(
            'configuration_basename',
            default_value='turtlebot3_2d.lua',
            description='Name of lua file for cartographer'),

        DeclareLaunchArgument(
            'resolution',
            default_value='0.03',
            description='Resolution of a grid cell of occupancy grid (match the lua submap resolution)'),

        Node(
            package='turtlebot3_manipulation_cartographer',
            executable='online_node',
            output='screen',
            parameters=[{'use_sim_time': use_sim, 'configuration_directory': LaunchConfiguration('cartographer_config_dir'),
                         'configuration_basename': configuration_basename}]),

        Node(
            package='cartographer_ros',
            executable='cartographer_occupancy_grid_node',
            output='screen',
            parameters=[{'use_sim_time': use_sim}],
            arguments=['-resolution', resolution]),

        Node(
            package='rviz2',
            executable='rviz2',
            parameters=[{'use_sim_time': use_sim}],
            arguments=['-d', rviz_config_file],
            output='screen',
            condition=IfCondition(start_rviz)),
    ])
